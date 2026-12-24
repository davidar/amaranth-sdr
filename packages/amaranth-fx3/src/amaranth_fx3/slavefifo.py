# SPDX-License-Identifier: MIT
"""FX3 synchronous slave FIFO, FPGA side: the bus master for a Cypress (Infineon) EZ-USB FX3 running the GPIF II
synchronous slave-FIFO descriptor, with four DMA threads selected by a 2-bit address and a 32-bit data bus.

Four threads, served round robin in the address order 0, 2, 1, 3 (the address advances by one with its two bits
swapped): by default two FX3 -> FPGA threads (host OUT: "data" at 0, "control" at 2) and two FPGA -> FX3 threads
(host IN: "data" at 1, "response" at 3); the map is a constructor argument.

  FX3 -> FPGA, per thread: bus capture -> local buffer (bus clock, one FX3 DMA buffer deep: a read starts only when
    it is empty, so a whole buffer always fits; a nearly-full guard ends a burst anyway) -> AsyncFIFO -> framing
    (by a length field in each packet's first word, or one packet per FX3 buffer) -> optional 32 -> 64 packer ->
    whole-packet store (a packet is offered only once all of it is stored, so the output never waits on the bus).
  FPGA -> FX3, per thread: optional 64 -> 32 unpacker -> AsyncFIFO -> whole-packet store (bus clock) -> bus writes,
    PKTEND with the packet's last word, and one pad word when that last word would end the buffer's committed
    length on a multiple of the USB packet size below a full buffer (the FX3 would otherwise hold the buffer).

Layers, from the bottom: `BusMaster` (the bus state machine alone, one clock, plain signals: the unit the formal
proof covers), `OutPath` / `InPath` (buffering, clock crossing, framing), `FlatSlaveFifo32` (everything with flat
Verilog-style ports and the data bus as an `IOPort`), and `SlaveFifo` (an `amaranth.lib.wiring.Component` with
`amaranth.lib.stream` interfaces, the bus as plain signals for the platform's own I/O buffers).

Protocol facts this block relies on, the measured figures behind them and the verification method: docs/PROTOCOL.md
and docs/VERIFICATION.md.
"""
from amaranth import *
from amaranth.hdl import IOPort
from amaranth.hdl._ir import PortDirection
from amaranth.lib import io
from amaranth.lib.cdc import FFSynchronizer
from amaranth.lib.fifo import AsyncFIFO, SyncFIFOBuffered
from amaranth.lib import wiring, stream, data
from amaranth.lib.wiring import In, Out

MAX_WORDS = 4096          # default FX3 DMA buffer size in 32-bit words (16 KiB); `buffer_words` overrides it
SETTLE_CLKS = 8           # clocks an address is held before the flags are trusted
DRAIN_CLKS = 3            # clocks after slrd rises before sloe rises (read pipeline)
POST_WR_CLKS = 3          # idle clocks after a write burst before the address may change (3 covers PKTEND)
GUARD_WORDS = 8           # nearly-full guard on the local read buffer: in flight (3) + held word + margin
LOCAL_DEPTH = MAX_WORDS   # local read buffer per FX3 -> FPGA path

USB_PACKET_WORDS = 256    # SuperSpeed bulk max packet (1024 bytes) in 32-bit words: the pad rule's granule


def _log2(n, what):
    k = n.bit_length() - 1
    if n <= 0 or (1 << k) != n:
        raise ValueError(f"{what} must be a power of two, not {n}")
    return k


def next_addr(a):
    """Round-robin successor in the order 0, 2, 1, 3: swap the bits, add one, swap back."""
    s = Cat(a[1], a[0])
    t = (s + 1)[:2]
    return Cat(t[1], t[0])


def next_addr_py(a):
    s = ((a & 1) << 1) | (a >> 1)
    t = (s + 1) & 3
    return ((t & 1) << 1) | (t >> 1)


def length_words(field):
    """Word count from a header length field in bytes: bytes rounded up to a multiple of 4, divided by 4.

    The result has len(field) + 1 bits (a 16-bit field gives 17 bits, so 65535 bytes -> 16384 words fits)."""
    return (field + 3)[2:len(field) + 2]


chdr_words = length_words     # the default length field (word 0 bits [15:0], bytes) is the CHDR convention


class FrameChecker(Elaboratable):
    """Frames the FX3 -> FPGA word stream by a length field in each packet's first word (default bits [15:0], in
    bytes: the CHDR convention; `length_field=(lsb, width)` moves it).

    Input: words with the bus-level tlast (end of an FX3 buffer). Output: words with tlast on each packet's last
    word as the header says, wherever the bus-level tlast fell (packets may be concatenated in one buffer or straddle
    two). A header giving 0 words or more than MAX_WORDS is a framing error: `error` pulses once and the words up to
    and including the next bus-level tlast are dropped. A bus-level tlast inside a packet is not an error (a host
    transfer larger than 16 KiB is split into buffers by the FX3); a wrong but plausible length is caught when the
    misplaced "header" that follows it is bad, and the drop to the next tlast resynchronises."""

    def __init__(self, max_words=MAX_WORDS, length_field=(0, 16)):
        self.max_words = max_words
        self.length_field = tuple(length_field)
        self.i_data = Signal(32); self.i_last = Signal(); self.i_valid = Signal(); self.i_ready = Signal()
        self.o_data = Signal(32); self.o_last = Signal(); self.o_valid = Signal(); self.o_ready = Signal()
        self.error = Signal()
        self.in_packet = Signal()       # status: inside a packet (for debug)
        self.dropping = Signal()

    def elaborate(self, platform):
        m = Module()
        rem = Signal(range(self.max_words + 1))
        lsb, width = self.length_field
        n = Signal(width + 1)
        m.d.comb += n.eq(length_words(self.i_data[lsb:lsb + width]))
        bad = Signal()
        m.d.comb += bad.eq((n == 0) | (n > self.max_words))
        m.d.comb += self.o_data.eq(self.i_data)
        m.d.sync += self.error.eq(0)
        with m.FSM():
            with m.State("HDR"):
                with m.If(bad):
                    m.d.comb += self.i_ready.eq(1)
                    with m.If(self.i_valid):
                        m.d.sync += self.error.eq(1)
                        with m.If(~self.i_last):
                            m.next = "DROP"
                with m.Else():
                    m.d.comb += [self.o_valid.eq(self.i_valid), self.o_last.eq(n == 1),
                                 self.i_ready.eq(self.o_ready)]
                    with m.If(self.i_valid & self.o_ready & (n != 1)):
                        m.d.sync += rem.eq(n - 1)
                        m.next = "BODY"
            with m.State("BODY"):
                m.d.comb += [self.in_packet.eq(1), self.o_valid.eq(self.i_valid), self.o_last.eq(rem == 1),
                             self.i_ready.eq(self.o_ready)]
                with m.If(self.i_valid & self.o_ready):
                    m.d.sync += rem.eq(rem - 1)
                    with m.If(rem == 1):
                        m.next = "HDR"
            with m.State("DROP"):
                m.d.comb += [self.dropping.eq(1), self.i_ready.eq(1)]
                with m.If(self.i_valid & self.i_last):
                    m.next = "HDR"
        return m


class Packer(Elaboratable):
    """32 -> 64: the first word of each pair in [63:32]; a packet of an odd word count ends in a beat whose low half
    is 0. One beat per two words."""

    def __init__(self):
        self.i_data = Signal(32); self.i_last = Signal(); self.i_valid = Signal(); self.i_ready = Signal()
        self.o_data = Signal(64); self.o_last = Signal(); self.o_valid = Signal(); self.o_ready = Signal()

    def elaborate(self, platform):
        m = Module()
        hi = Signal(32); hv = Signal()
        with m.If(~hv):
            with m.If(self.i_last):
                m.d.comb += [self.o_data.eq(Cat(C(0, 32), self.i_data)), self.o_last.eq(1),
                             self.o_valid.eq(self.i_valid), self.i_ready.eq(self.o_ready)]
            with m.Else():
                m.d.comb += self.i_ready.eq(1)
                with m.If(self.i_valid):
                    m.d.sync += [hi.eq(self.i_data), hv.eq(1)]
        with m.Else():
            m.d.comb += [self.o_data.eq(Cat(self.i_data, hi)), self.o_last.eq(self.i_last),
                         self.o_valid.eq(self.i_valid), self.i_ready.eq(self.o_ready)]
            with m.If(self.i_valid & self.o_ready):
                m.d.sync += hv.eq(0)
        return m


class Unpacker(Elaboratable):
    """64 -> 32: the high half first. The low half of a packet's last beat is dropped when the packet's word count
    (the length field of the first word, bytes rounded up to 4) is already reached by the high half. If tlast comes
    before the count, the packet ends at tlast (both halves of the last beat sent)."""

    def __init__(self, length_field=(0, 16)):
        self.length_field = tuple(length_field)
        self.i_data = Signal(64); self.i_last = Signal(); self.i_valid = Signal(); self.i_ready = Signal()
        self.o_data = Signal(32); self.o_last = Signal(); self.o_valid = Signal(); self.o_ready = Signal()

    def elaborate(self, platform):
        m = Module()
        first = Signal(init=1)
        k = Signal(17)              # words of this packet already emitted
        n = Signal(17)              # packet word count from its header
        lo = Signal()               # phase: low half of the current beat next
        nn = Signal(17); kk = Signal(17); hi_last = Signal()
        lsb, width = self.length_field
        m.d.comb += [nn.eq(Mux(first, length_words(self.i_data[32 + lsb:32 + lsb + width]), n)), kk.eq(k + 1),
                     hi_last.eq(self.i_last & (kk >= nn))]
        with m.If(~lo):
            m.d.comb += [self.o_data.eq(self.i_data[32:64]), self.o_last.eq(hi_last), self.o_valid.eq(self.i_valid)]
            with m.If(self.i_valid & self.o_ready):
                with m.If(hi_last):
                    m.d.comb += self.i_ready.eq(1)
                    m.d.sync += [k.eq(0), first.eq(1)]
                with m.Else():
                    m.d.sync += [lo.eq(1), k.eq(kk), n.eq(nn), first.eq(0)]
        with m.Else():
            m.d.comb += [self.o_data.eq(self.i_data[:32]), self.o_last.eq(self.i_last), self.o_valid.eq(self.i_valid)]
            with m.If(self.i_valid & self.o_ready):
                m.d.comb += self.i_ready.eq(1)
                m.d.sync += lo.eq(0)
                with m.If(self.i_last):
                    m.d.sync += [k.eq(0), first.eq(1)]
                with m.Else():
                    m.d.sync += k.eq(k + 1)
        return m


class PacketStore(Elaboratable):
    """Whole-packet gate: a FIFO of `depth` entries of `width` bits plus last; the read side sees an entry only while
    at least one complete packet (last written) is inside. With `release_when_full`, a full store with no complete
    packet opens too (a packet larger than the store then goes out in pieces instead of deadlocking)."""

    def __init__(self, width, depth, release_when_full=False):
        self.width, self.depth, self.release = width, depth, release_when_full
        self.w_data = Signal(width); self.w_last = Signal(); self.w_en = Signal(); self.w_rdy = Signal()
        self.r_data = Signal(width); self.r_last = Signal(); self.r_valid = Signal(); self.r_en = Signal()
        self.packets = Signal(range(depth + 1))
        self.level = Signal(range(depth + 1))

    def elaborate(self, platform):
        m = Module()
        m.submodules.fifo = f = SyncFIFOBuffered(width=self.width + 1, depth=self.depth)
        m.d.comb += [f.w_data.eq(Cat(self.w_data, self.w_last)), f.w_en.eq(self.w_en), self.w_rdy.eq(f.w_rdy),
                     self.r_data.eq(f.r_data[:self.width]), self.r_last.eq(f.r_data[self.width]),
                     self.level.eq(f.level)]
        opened = self.packets != 0
        if self.release:
            opened = opened | (f.level == self.depth)
        m.d.comb += [self.r_valid.eq(f.r_rdy & opened), f.r_en.eq(self.r_en & self.r_valid)]
        inc = self.w_en & f.w_rdy & self.w_last
        dec = self.r_en & self.r_valid & self.r_last
        with m.If(inc & ~dec):
            m.d.sync += self.packets.eq(self.packets + 1)
        with m.Elif(dec & ~inc):
            m.d.sync += self.packets.eq(self.packets - 1)
        return m


class OutPath(Elaboratable):
    """FX3 -> FPGA: local buffer (domain "gpif"), AsyncFIFO ("gx" -> "fifo"), checker, packer, store ("fifo").

    `width` 64 (two words per beat, first word in [63:32]) or 32 (one word per beat, no packer). `framing`
    "length" (the FrameChecker splits packets by the length field) or "buffer" (no checker: a packet is one FX3
    buffer, i.e. one host transfer or a 16 KiB piece of a longer one; `error` stays 0). `buffer_words` is the FX3
    DMA buffer size: the local buffer and the whole-packet store hold one."""

    def __init__(self, cdc_log2, width=64, framing="length", length_field=(0, 16), buffer_words=MAX_WORDS,
                 guard_words=GUARD_WORDS):
        if width not in (32, 64):
            raise ValueError("width must be 32 or 64")
        if framing not in ("length", "buffer"):
            raise ValueError("framing must be 'length' or 'buffer'")
        if framing == "buffer" and width == 64:
            raise ValueError("framing='buffer' needs width=32 (a 64-bit beat cannot say whether its low half is used)")
        self.cdc_log2, self.width, self.framing = cdc_log2, width, framing
        self.length_field, self.buffer_words, self.guard_words = tuple(length_field), buffer_words, guard_words
        # gpif side
        self.push_data = Signal(32); self.push_last = Signal(); self.push_en = Signal()
        self.local_empty = Signal(); self.guard_ok = Signal(); self.overflow = Signal()
        # fifo side
        self.tdata = Signal(width); self.tlast = Signal(); self.tvalid = Signal(); self.tready = Signal()
        self.error = Signal()

    def elaborate(self, platform):
        m = Module()
        depth = self.buffer_words
        m.submodules.local = local = DomainRenamer("gpif")(SyncFIFOBuffered(width=33, depth=depth))
        m.submodules.cdc = cdc = AsyncFIFO(width=33, depth=2 ** self.cdc_log2, w_domain="gx", r_domain="fifo")
        if self.framing == "length":
            m.submodules.chk = chk = DomainRenamer("fifo")(FrameChecker(depth, self.length_field))
        if self.width == 64:
            m.submodules.pack = pk = DomainRenamer("fifo")(Packer())
            m.submodules.store = st = DomainRenamer("fifo")(PacketStore(64, depth // 2))
        else:
            m.submodules.store = st = DomainRenamer("fifo")(PacketStore(32, depth))
        m.d.comb += [local.w_data.eq(Cat(self.push_data, self.push_last)), local.w_en.eq(self.push_en),
                     self.local_empty.eq(local.level == 0),
                     self.guard_ok.eq(local.level < depth - self.guard_words)]
        m.d.gpif += self.overflow.eq(self.overflow | (self.push_en & ~local.w_rdy))
        m.d.comb += [cdc.w_data.eq(local.r_data), cdc.w_en.eq(local.r_rdy), local.r_en.eq(cdc.w_rdy)]
        # source of framed 32-bit words: the checker, or the clock-crossing FIFO straight (bus-level tlast)
        if self.framing == "length":
            m.d.comb += [chk.i_data.eq(cdc.r_data[:32]), chk.i_last.eq(cdc.r_data[32]), chk.i_valid.eq(cdc.r_rdy),
                         cdc.r_en.eq(chk.i_ready)]
            w_data, w_last, w_valid, w_ready = chk.o_data, chk.o_last, chk.o_valid, chk.o_ready
        else:
            w_data, w_last, w_valid = cdc.r_data[:32], cdc.r_data[32], cdc.r_rdy
            w_ready = cdc.r_en
        if self.width == 64:
            m.d.comb += [pk.i_data.eq(w_data), pk.i_last.eq(w_last), pk.i_valid.eq(w_valid),
                         w_ready.eq(pk.i_ready),
                         st.w_data.eq(pk.o_data), st.w_last.eq(pk.o_last), st.w_en.eq(pk.o_valid),
                         pk.o_ready.eq(st.w_rdy)]
        else:
            m.d.comb += [st.w_data.eq(w_data), st.w_last.eq(w_last), st.w_en.eq(w_valid), w_ready.eq(st.w_rdy)]
        m.d.comb += [self.tdata.eq(st.r_data), self.tlast.eq(st.r_last), self.tvalid.eq(st.r_valid),
                     st.r_en.eq(self.tready)]
        if self.framing == "length":
            m.d.comb += self.error.eq(chk.error)
        return m


class InPath(Elaboratable):
    """FPGA -> FX3: unpacker ("fifo"), AsyncFIFO ("fx" -> "gpif"), whole-packet store ("gpif").

    `width` 64 (the Unpacker needs the length field of each packet's first word to drop the unused low half of an
    odd-length packet's last beat) or 32 (no unpacker, no header needed: tlast alone ends a packet)."""

    def __init__(self, cdc_log2, width=64, length_field=(0, 16), buffer_words=MAX_WORDS):
        if width not in (32, 64):
            raise ValueError("width must be 32 or 64")
        self.cdc_log2, self.width, self.length_field, self.buffer_words = cdc_log2, width, tuple(length_field), \
            buffer_words
        self.tdata = Signal(width); self.tlast = Signal(); self.tvalid = Signal(); self.tready = Signal()
        self.avail = Signal(); self.data = Signal(32); self.last = Signal(); self.r_en = Signal()

    def elaborate(self, platform):
        m = Module()
        if self.width == 64:
            m.submodules.unpack = up = DomainRenamer("fx")(Unpacker(self.length_field))
        m.submodules.cdc = cdc = AsyncFIFO(width=33, depth=2 ** self.cdc_log2, w_domain="fx", r_domain="gpif")
        m.submodules.store = st = DomainRenamer("gpif")(PacketStore(32, self.buffer_words, release_when_full=True))
        if self.width == 64:
            m.d.comb += [up.i_data.eq(self.tdata), up.i_last.eq(self.tlast), up.i_valid.eq(self.tvalid),
                         self.tready.eq(up.i_ready),
                         cdc.w_data.eq(Cat(up.o_data, up.o_last)), cdc.w_en.eq(up.o_valid), up.o_ready.eq(cdc.w_rdy)]
        else:
            m.d.comb += [cdc.w_data.eq(Cat(self.tdata, self.tlast)), cdc.w_en.eq(self.tvalid),
                         self.tready.eq(cdc.w_rdy)]
        m.d.comb += [st.w_data.eq(cdc.r_data[:32]), st.w_last.eq(cdc.r_data[32]), st.w_en.eq(cdc.r_rdy),
                     cdc.r_en.eq(st.w_rdy),
                     self.avail.eq(st.r_valid), self.data.eq(st.r_data), self.last.eq(st.r_last),
                     st.r_en.eq(self.r_en)]
        return m


class BusMaster(Elaboratable):
    """The GPIF bus state machine (domain "sync" here; "gpif" in the top). Pure logic: the bus is d_i / d_o / d_oe.

    rd[j] (j = 0 data, 1 control): push_data/push_last/push_en out, local_empty/guard_ok in.
    wr[j]: avail/data/last in (whole packets only), r_en out."""

    def __init__(self, addr_data_tx=0, addr_data_rx=1, addr_ctrl_tx=2, addr_ctrl_rx=3, buffer_words=MAX_WORDS,
                 usb_packet_words=USB_PACKET_WORDS, settle_clks=SETTLE_CLKS, drain_clks=DRAIN_CLKS,
                 post_wr_clks=POST_WR_CLKS, pin_regs=False):
        self.pin_regs = pin_regs
        self.buf_bits = _log2(buffer_words, "buffer_words")
        self.usb_bits = _log2(usb_packet_words, "usb_packet_words")
        if self.usb_bits > self.buf_bits:
            raise ValueError("usb_packet_words must not exceed buffer_words")
        self.settle_clks, self.drain_clks, self.post_wr_clks = settle_clks, drain_clks, post_wr_clks
        self.amap = {}      # address -> ("rd"|"wr", index)
        for a, kind in ((addr_data_tx, ("rd", 0)), (addr_ctrl_tx, ("rd", 1)),
                        (addr_data_rx, ("wr", 0)), (addr_ctrl_rx, ("wr", 1))):
            self.amap[a] = kind
        assert sorted(self.amap) == [0, 1, 2, 3], "thread addresses must be 0..3, all different"
        self.enb = Signal(); self.ctl = Signal(4)
        self.d_i = Signal(32); self.d_o = Signal(32); self.d_oe = Signal(init=1)
        self.sloe = Signal(init=1); self.slrd = Signal(init=1); self.slwr = Signal(init=1)
        self.pktend = Signal(init=1); self.fifoadr = Signal(2)
        # Pin registers (pin_regs=True): a second copy of every bus output register, assigned the same value on the
        # same clock, for the pins alone, while the logic, `probe` and `debug` read the first copy. A register that
        # also feeds logic cannot sit in the I/O tile (Vivado refuses the IOB placement), so without the copies the
        # strobes, the address, the data bits the probe reads and the bus turnaround (`sloe`, one register for 32
        # tristates) are fabric flops whose clock-to-pin time depends on where placement puts them. `pin_t` is the
        # turnaround per data bit, inverted (1 = high impedance, the I/O tile's tristate register sense), one per pad.
        # The copies carry keep/dont_touch (synthesis would merge equivalent registers) and IOB. Without pin_regs the
        # pin_* names are the outputs themselves and there is no pin_t (`d_oe` drives every pad).
        if pin_regs:
            K = {"keep": "true", "dont_touch": "true", "IOB": "TRUE"}
            self.pin_sloe = Signal(init=1, name="pin_sloe", attrs=K)
            self.pin_slrd = Signal(init=1, name="pin_slrd", attrs=K)
            self.pin_slwr = Signal(init=1, name="pin_slwr", attrs=K)
            self.pin_pktend = Signal(init=1, name="pin_pktend", attrs=K)
            self.pin_fifoadr = Signal(2, name="pin_fifoadr", attrs=K)
            self.pin_d_o = Signal(32, name="pin_d_o", attrs=K)
            self.pin_t = Signal(32, name="pin_t", attrs=K)
            # the first copies too: a synthesis tool may otherwise merge an unmarked register into its marked twin,
            # which hands the logic loads to the pad copy (Yosys opt_merge does exactly that)
            for sig in (self.sloe, self.slrd, self.slwr, self.pktend, self.fifoadr, self.d_o):
                sig.attrs.update({"keep": "true", "dont_touch": "true"})
        else:
            self.pin_sloe, self.pin_slrd, self.pin_slwr = self.sloe, self.slrd, self.slwr
            self.pin_pktend, self.pin_fifoadr, self.pin_d_o = self.pktend, self.fifoadr, self.d_o
        self.rd = [dict(push_data=Signal(32, name=f"rd{j}_push_data"), push_last=Signal(name=f"rd{j}_push_last"),
                        push_en=Signal(name=f"rd{j}_push_en"), local_empty=Signal(name=f"rd{j}_local_empty"),
                        guard_ok=Signal(name=f"rd{j}_guard_ok")) for j in range(2)]
        self.wr = [dict(avail=Signal(name=f"wr{j}_avail"), data=Signal(32, name=f"wr{j}_data"),
                        last=Signal(name=f"wr{j}_last"), r_en=Signal(name=f"wr{j}_r_en")) for j in range(2)]
        self.state = Signal(4)
        self.held_valid = Signal()
        self.collision = Signal()       # sticky: a capture and a flush in the same clock (never expected)
        # logic-analyser view, all registered signals of this clock:
        # [0] slrd [1] slwr [2] sloe [3] pktend (the pin levels this clock), [5:4] flags READY/WATERMARK after the first
        # capture flop (the pins one clock ago), [6] din_v (a read word captured), [7] w_ren (a word written this
        # clock), [8] rdy_low, [9] burst, [17:10] bus data low byte: written word (d_o) while the FPGA drives,
        # else the captured read word (din = the pins one clock ago)
        self.probe = Signal(18)

    def elaborate(self, platform):
        m = Module()
        ctl1 = Signal(4); ctl2 = Signal(4)
        m.d.sync += [ctl1.eq(self.ctl), ctl2.eq(ctl1)]
        ready, wm = ctl2[0], ctl2[1]

        p = Signal(2)                   # arbitration pointer
        adr = self.fifoadr

        def out(**kv):
            """Statements setting bus output registers (sloe, slrd, slwr, pktend, d_o, fifoadr), plus their pin copies
            with pin_regs, in that order after them (without pin_regs: exactly the outputs' own statements)."""
            st = [getattr(self, k).eq(v) for k, v in kv.items()]
            if self.pin_regs:
                for k, v in kv.items():
                    st.append(getattr(self, "pin_" + k).eq(v))
                    if k == "sloe":
                        assert isinstance(v, int), "sloe is only ever set to a constant"
                        st.append(self.pin_t.eq(0 if v else (1 << 32) - 1))
            return st
        cnt = Signal(4)                 # settle / drain / post-write counter
        burst = Signal(); first = Signal()
        wcnt = [Signal(self.buf_bits, name=f"wcnt{j}") for j in range(2)]   # words in the FX3's current buffer, per IN thread

        # per-address selections
        is_rd = Signal(); ridx = Signal(); widx = Signal()
        lready = Signal()
        with m.Switch(adr):
            for a, (kind, j) in self.amap.items():
                with m.Case(a):
                    m.d.comb += [is_rd.eq(kind == "rd"), ridx.eq(j), widx.eq(j)]
        with m.Switch(p):
            for a, (kind, j) in self.amap.items():
                with m.Case(a):
                    m.d.comb += lready.eq(self.rd[j]["local_empty"] if kind == "rd" else self.wr[j]["avail"])
        guard_ok = Mux(ridx, self.rd[1]["guard_ok"], self.rd[0]["guard_ok"])
        w_avail = Mux(widx, self.wr[1]["avail"], self.wr[0]["avail"])
        w_data = Mux(widx, self.wr[1]["data"], self.wr[0]["data"])
        w_last = Mux(widx, self.wr[1]["last"], self.wr[0]["last"])
        w_cnt = Mux(widx, wcnt[1], wcnt[0])
        w_ren = Signal()
        for j in range(2):
            m.d.comb += self.wr[j]["r_en"].eq(w_ren & (widx == j))

        def set_wcnt(v):
            with m.If(widx):
                m.d.sync += wcnt[1].eq(v)
            with m.Else():
                m.d.sync += wcnt[0].eq(v)

        # ---- read capture: slrd low sampled by the FX3 at edge k -> the word is captured at edge k+2
        rd1 = Signal(); rd2 = Signal()
        din = Signal(32); din_v = Signal()
        m.d.sync += [rd1.eq(~self.slrd), rd2.eq(rd1), din.eq(self.d_i), din_v.eq(rd2)]
        held = Signal(32); held_v = self.held_valid
        push_data = Signal(32); push_last = Signal(); push_en = Signal()
        flush = Signal(); flush_last = Signal()
        with m.If(din_v):
            m.d.sync += [held.eq(din), held_v.eq(1)]
            m.d.comb += [push_data.eq(held), push_last.eq(0), push_en.eq(held_v)]
        with m.Elif(flush):
            m.d.sync += held_v.eq(0)
            m.d.comb += [push_data.eq(held), push_last.eq(flush_last), push_en.eq(1)]
        m.d.sync += self.collision.eq(self.collision | (din_v & flush))
        for j in range(2):
            m.d.comb += [self.rd[j]["push_data"].eq(push_data), self.rd[j]["push_last"].eq(push_last),
                         self.rd[j]["push_en"].eq(push_en & (ridx == j))]

        # ---- outputs: registered; strobes idle and the bus 0 unless a state says otherwise
        m.d.sync += out(slrd=1, slwr=1, pktend=1, d_o=0)
        m.d.comb += self.d_oe.eq(self.sloe)

        # READY seen low at any clock since the last read strobe went out (sticky, runs whatever gpif_enb does). We
        # read only with READY high and only our reads can lower it on an OUT thread, so a low here means the word
        # read was the FX3 buffer's last. When the FX3 already holds the next buffer, READY dips only for the DMA's
        # buffer switch, so the decision cannot rely on READY still being low when the state machine gets to look.
        # Armed by a strobe, disarmed when a thread is selected (the flags of a new address are not yet valid).
        rdy_low = Signal(); armed = Signal(); select = Signal()
        with m.If(~self.slrd):
            m.d.sync += [rdy_low.eq(0), armed.eq(1)]
        with m.Elif(select):
            m.d.sync += [rdy_low.eq(0), armed.eq(0)]
        with m.Elif(armed & ~ready):
            m.d.sync += rdy_low.eq(1)

        with m.If(self.enb):
            with m.FSM() as fsm:
                with m.State("ARB"):
                    with m.If(lready):
                        m.d.comb += select.eq(1)
                        m.d.sync += out(fifoadr=p) + [cnt.eq(0)]
                        m.next = "SETTLE"
                    with m.Else():
                        m.d.sync += p.eq(next_addr(p))
                with m.State("SETTLE"):
                    m.d.sync += cnt.eq(cnt + 1)
                    with m.If(cnt == self.settle_clks - 1):
                        m.next = "DECIDE"
                with m.State("DECIDE"):
                    with m.If(is_rd):
                        with m.If(~ready | rdy_low | ~guard_ok):
                            # leaving: the held word was the FX3 buffer's last iff READY dropped after its strobe
                            m.d.comb += [flush.eq(held_v), flush_last.eq(~ready | rdy_low)]
                            m.next = "NEXT"
                        with m.Else():
                            m.d.sync += out(sloe=0) + [burst.eq(wm)]
                            m.next = "RD_OE"
                    with m.Else():
                        with m.If(ready & w_avail):
                            m.d.sync += first.eq(1)
                            m.next = "WR"
                        with m.Else():
                            m.next = "NEXT"
                with m.State("RD_OE"):
                    m.d.sync += out(slrd=0)
                    m.next = "RD"
                with m.State("RD"):
                    # ~rdy_low: READY was seen low since the last strobe = that word ended the FX3 buffer. With gpif_enb
                    # held 1 this changes nothing (READY low implies WATERMARK low, which already ends the burst); with
                    # gpif_enb dropped across the buffer end, WATERMARK can be high again (the next buffer) when the
                    # state machine resumes, and a further read would push the held last word without its last flag
                    # (found by the bounded model check in tests/formal, docs/VERIFICATION.md)
                    with m.If(burst & wm & guard_ok & ~rdy_low):
                        m.d.sync += out(slrd=0)
                    with m.Else():
                        m.d.sync += cnt.eq(0)
                        m.next = "DRAIN"
                with m.State("DRAIN"):
                    m.d.sync += cnt.eq(cnt + 1)
                    with m.If(cnt == self.drain_clks - 1):
                        m.d.sync += out(sloe=1) + [cnt.eq(0)]
                        m.next = "SETTLE"           # re-decide on the same thread: burst, single read or leave
                with m.State("WR"):
                    with m.If(w_avail & (first | wm)):
                        n = (w_cnt + 1)[:self.buf_bits]
                        m.d.comb += w_ren.eq(1)
                        m.d.sync += out(d_o=w_data, slwr=0) + [first.eq(0)]
                        set_wcnt(n)
                        with m.If(w_last):
                            with m.If((n[:self.usb_bits] == 0) & (n != 0)):
                                m.next = "PAD"      # would end on a USB packet multiple: PKTEND goes with a pad word
                            with m.Else():
                                with m.If(n != 0):  # n == 0: the word filled the buffer, which commits by itself
                                    m.d.sync += out(pktend=0)
                                set_wcnt(0)
                                m.d.sync += cnt.eq(0)
                                m.next = "POST"
                    with m.Else():
                        m.d.sync += cnt.eq(0)
                        m.next = "POST"
                with m.State("PAD"):
                    m.d.sync += out(d_o=0, slwr=0, pktend=0) + [cnt.eq(0)]
                    set_wcnt(0)
                    m.next = "POST"
                with m.State("POST"):
                    m.d.sync += cnt.eq(cnt + 1)
                    with m.If(cnt == self.post_wr_clks - 1):
                        m.next = "NEXT"
                with m.State("NEXT"):
                    m.d.sync += p.eq(next_addr(adr))
                    m.next = "ARB"
        m.d.comb += self.probe.eq(Cat(self.slrd, self.slwr, self.sloe, self.pktend, ctl1[0:2], din_v, w_ren, rdy_low,
                                      burst, Mux(self.sloe, self.d_o[0:8], din[0:8])))
        names = ["ARB", "SETTLE", "DECIDE", "RD_OE", "RD", "DRAIN", "WR", "PAD", "POST", "NEXT"]
        for i, s in enumerate(names):
            with m.If(fsm.ongoing(s)):
                m.d.comb += self.state.eq(i)
        return m



# ---------------------------------------------------------------------------------------------- flat-port block

FLAT_PORTS = [  # name, dir, width
    ("gpif_clk", "i", 1), ("gpif_rst", "i", 1), ("gpif_enb", "i", 1), ("gpif_d", "io", 32), ("gpif_ctl", "i", 4),
    ("sloe", "o", 1), ("slrd", "o", 1), ("slwr", "o", 1), ("slcs", "o", 1), ("pktend", "o", 1), ("fifoadr", "o", 2),
    ("fifo_clk", "i", 1), ("fifo_rst", "i", 1),
    ("tx_tdata", "o", 64), ("tx_tlast", "o", 1), ("tx_tvalid", "o", 1), ("tx_tready", "i", 1),
    ("rx_tdata", "i", 64), ("rx_tlast", "i", 1), ("rx_tvalid", "i", 1), ("rx_tready", "o", 1),
    ("ctrl_tdata", "o", 64), ("ctrl_tlast", "o", 1), ("ctrl_tvalid", "o", 1), ("ctrl_tready", "i", 1),
    ("resp_tdata", "i", 64), ("resp_tlast", "i", 1), ("resp_tvalid", "i", 1), ("resp_tready", "o", 1),
    ("debug", "o", 32), ("bus_error", "o", 2),
]


def bus_pads(m, bus, s):
    """The pad side of a BusMaster in a flat-port block: the 32 data pads (`s["gpif_d"]`, an IOPort) and the strobe /
    address outputs (`s["sloe"]` ... `s["fifoadr"]`). Without pin_regs: one 32-bit buffer enabled by `d_oe`. With
    pin_regs: one buffer per pad, each enabled by its own turnaround register, every output from a pin register."""
    if not bus.pin_regs:
        m.submodules.buf = buf = io.Buffer("io", io.SingleEndedPort(s["gpif_d"]))
        m.d.comb += [bus.d_i.eq(buf.i), buf.o.eq(bus.d_o), buf.oe.eq(bus.d_oe)]
    else:
        for k in range(32):
            m.submodules[f"buf{k}"] = buf = io.Buffer("io", io.SingleEndedPort(s["gpif_d"][k]))
            m.d.comb += [bus.d_i[k].eq(buf.i), buf.o.eq(bus.pin_d_o[k]), buf.oe.eq(~bus.pin_t[k])]
    return [s["sloe"].eq(bus.pin_sloe), s["slrd"].eq(bus.pin_slrd), s["slwr"].eq(bus.pin_slwr), s["slcs"].eq(0),
            s["pktend"].eq(bus.pin_pktend), s["fifoadr"].eq(bus.pin_fifoadr)]


class FlatSlaveFifo32(Elaboratable):
    """The whole block with flat ports (FLAT_PORTS), for Verilog flows: `ports()` gives `verilog.convert` its port
    dict. Clocks come in as ports: `gpif_clk`/`gpif_rst` (bus clock and its synchronous reset) and
    `fifo_clk`/`fifo_rst` (stream clock and reset). "tx" = FX3 -> FPGA (host transmit), "rx" = FPGA -> FX3.

    Streams are AXI-stream shaped, 64 bits, first word in [63:32], packets framed by the length field of their first
    word. `bus_error` = {ctrl, data} one-clock pulses per framing error (stream clock). `rename` maps FLAT_PORTS names
    to other Verilog port names (the generated logic is unchanged); `ADDR_*` and the `*_FIFO_SIZE` log2 depths are as
    in a Verilog parameter list. `pin_regs`: BusMaster's option (the pads get registers of their own, for the I/O
    tiles; same logic, same pin timing)."""

    def __init__(self, DATA_RX_FIFO_SIZE=12, DATA_TX_FIFO_SIZE=12, CTRL_RX_FIFO_SIZE=5, CTRL_TX_FIFO_SIZE=5,
                 ADDR_DATA_TX=0, ADDR_DATA_RX=1, ADDR_CTRL_TX=2, ADDR_CTRL_RX=3, rename=None, pin_regs=False):
        self.pin_regs = pin_regs
        self.sizes = dict(data_rx=DATA_RX_FIFO_SIZE, data_tx=DATA_TX_FIFO_SIZE, ctrl_rx=CTRL_RX_FIFO_SIZE,
                          ctrl_tx=CTRL_TX_FIFO_SIZE)
        self.addrs = dict(addr_data_tx=ADDR_DATA_TX, addr_data_rx=ADDR_DATA_RX, addr_ctrl_tx=ADDR_CTRL_TX,
                          addr_ctrl_rx=ADDR_CTRL_RX)
        self.rename = dict(rename or {})
        unknown = set(self.rename) - {n for n, _, _ in FLAT_PORTS}
        if unknown:
            raise ValueError(f"rename: no such port {sorted(unknown)}")
        nm = lambda n: self.rename.get(n, n)
        self.s = {n: (IOPort(w, name=nm(n)) if d == "io" else Signal(w, name=nm(n))) for n, d, w in FLAT_PORTS}

    def ports(self):
        D = {"i": PortDirection.Input, "o": PortDirection.Output, "io": PortDirection.Inout}
        return {self.rename.get(n, n): (self.s[n], D[d]) for n, d, w in FLAT_PORTS}

    def elaborate(self, platform):
        m = Module()
        s = self.s
        # domains: gpif / fifo as given; gx / fx = the same clocks with reset gpif_rst | fifo_rst (the CDC FIFOs)
        fifo_rst_g = Signal(); gpif_rst_f = Signal()
        for name, clk, rst in (("gpif", "gpif_clk", s["gpif_rst"]), ("fifo", "fifo_clk", s["fifo_rst"]),
                               ("gx", "gpif_clk", s["gpif_rst"] | fifo_rst_g),
                               ("fx", "fifo_clk", s["fifo_rst"] | gpif_rst_f)):
            m.domains += ClockDomain(name, local=True)
            m.d.comb += [ClockSignal(name).eq(s[clk]), ResetSignal(name).eq(rst)]
        m.submodules.rs_g = FFSynchronizer(s["fifo_rst"], fifo_rst_g, o_domain="gpif", reset_less=True)
        m.submodules.rs_f = FFSynchronizer(s["gpif_rst"], gpif_rst_f, o_domain="fifo", reset_less=True)

        m.submodules.bus = bus = DomainRenamer("gpif")(BusMaster(**self.addrs, pin_regs=self.pin_regs))
        if not self.pin_regs:
            m.submodules.buf = buf = io.Buffer("io", io.SingleEndedPort(s["gpif_d"]))
            m.d.comb += [bus.d_i.eq(buf.i), buf.o.eq(bus.d_o), buf.oe.eq(bus.d_oe),
                         bus.enb.eq(s["gpif_enb"]), bus.ctl.eq(s["gpif_ctl"]),
                         s["sloe"].eq(bus.sloe), s["slrd"].eq(bus.slrd), s["slwr"].eq(bus.slwr), s["slcs"].eq(0),
                         s["pktend"].eq(bus.pktend), s["fifoadr"].eq(bus.fifoadr)]
        else:
            m.d.comb += bus_pads(m, bus, s) + [bus.enb.eq(s["gpif_enb"]), bus.ctl.eq(s["gpif_ctl"])]

        outs = [OutPath(self.sizes["data_tx"]), OutPath(self.sizes["ctrl_tx"])]
        ins = [InPath(self.sizes["data_rx"]), InPath(self.sizes["ctrl_rx"])]
        m.submodules.tx_path, m.submodules.ctrl_path = outs
        m.submodules.rx_path, m.submodules.resp_path = ins
        for j, (op, pre) in enumerate(zip(outs, ("tx", "ctrl"))):
            r = bus.rd[j]
            m.d.comb += [op.push_data.eq(r["push_data"]), op.push_last.eq(r["push_last"]),
                         op.push_en.eq(r["push_en"]), r["local_empty"].eq(op.local_empty),
                         r["guard_ok"].eq(op.guard_ok),
                         s[pre + "_tdata"].eq(op.tdata), s[pre + "_tlast"].eq(op.tlast),
                         s[pre + "_tvalid"].eq(op.tvalid), op.tready.eq(s[pre + "_tready"])]
        for j, (ip, pre) in enumerate(zip(ins, ("rx", "resp"))):
            w = bus.wr[j]
            m.d.comb += [ip.tdata.eq(s[pre + "_tdata"]), ip.tlast.eq(s[pre + "_tlast"]),
                         ip.tvalid.eq(s[pre + "_tvalid"]), s[pre + "_tready"].eq(ip.tready),
                         w["avail"].eq(ip.avail), w["data"].eq(ip.data), w["last"].eq(ip.last),
                         ip.r_en.eq(w["r_en"])]
        m.d.comb += s["bus_error"].eq(Cat(outs[0].error, outs[1].error))
        # debug: [3:0] state, [5:4] fifoadr, [7:6] the IN packet stores' "whole packet waiting" (data, resp), [8] held
        # word, [9] collision, [11:10] local overflow (data, ctrl), [13:12] local empty, [31:14] BusMaster.probe
        # (strobes, flags after the first flop, capture/write strobes, data low byte). Everything is a register of the
        # bus clock: no pad reaches it, so sampling it adds no input-timing path.
        m.d.comb += s["debug"].eq(Cat(bus.state, bus.fifoadr, ins[0].avail, ins[1].avail, bus.held_valid,
                                      bus.collision, outs[0].overflow, outs[1].overflow, outs[0].local_empty,
                                      outs[1].local_empty, bus.probe))
        return m


# ---------------------------------------------------------------------------------------------- wiring component

class BusSignature(wiring.Signature):
    """The slave-FIFO bus as plain signals, seen from the FPGA (bus master): the platform supplies the I/O buffers
    (and, for timing, usually registers in the pads and a phase-shifted forwarded clock: docs/PROTOCOL.md).
    Strobes are active low and registered inside the block; `d_oe` is 1 while the FPGA drives `d_o` (= `sloe`)."""

    def __init__(self):
        super().__init__({
            "d_i": In(32), "d_o": Out(32), "d_oe": Out(1), "ctl": In(4),
            "sloe": Out(1, init=1), "slrd": Out(1, init=1), "slwr": Out(1, init=1), "slcs": Out(1),
            "pktend": Out(1, init=1), "fifoadr": Out(2),
        })


def packet_layout(width):
    """Stream payload: `data` (width bits; at 64 the first 32-bit word is in [63:32]) and `last` (packet end)."""
    return data.StructLayout({"data": width, "last": 1})


class SlaveFifo(wiring.Component):
    """FX3 slave-FIFO bus master with stream interfaces.

    Members: `bus` (BusSignature, bus clock); `enable` (in, bus clock: while 0 the bus state machine holds, strobes
    idle); `out_data`, `out_ctrl` (out, stream clock: FX3 -> FPGA packets); `in_data`, `in_resp` (in, stream clock:
    FPGA -> FX3 packets); `error` (out, 2 bits {ctrl, data}: one-clock pulse per framing error, stream clock;
    framing="length" only); `debug` (out, 32 bits, bus clock registers: see FlatSlaveFifo32).

    Domains: `bus_domain` (default "gpif") clocks the bus side, `stream_domain` (default "sync") the streams. The
    two may be the same clock or unrelated; each domain's reset resets its own side, and either reset clears the
    clock-crossing FIFOs (the other side's reset is synchronised). A bus-domain reset returns every strobe to idle,
    `sloe` high and `fifoadr` 0; it does not reset the FX3, so packets the FX3 holds are read after it as usual.

    Parameters: `width` 64 or 32 (stream data width); `framing` "length" (FX3 -> FPGA packets split by the length
    field `length_field=(lsb, width)` of each packet's first word, in bytes, default (0, 16); the 64-bit IN path also
    reads it to drop an odd packet's unused low half) or "buffer" (one packet per FX3 buffer, width 32 only);
    `fifo_log2` = dict of log2 depths of the four clock-crossing FIFOs (keys out_data, out_ctrl, in_data, in_resp);
    `addresses` = dict of thread addresses (same keys, default 0, 2, 1, 3); `buffer_words` = the FX3 DMA buffer size
    in 32-bit words (default 4096 = 16 KiB, as the firmware configures it); `usb_packet_words` = the USB max packet in
    32-bit words for the pad rule (256 = 1024 bytes, SuperSpeed; 128 for High Speed)."""

    def __init__(self, *, width=64, framing="length", length_field=(0, 16), fifo_log2=None, addresses=None,
                 buffer_words=MAX_WORDS, usb_packet_words=USB_PACKET_WORDS, bus_domain="gpif",
                 stream_domain="sync"):
        if framing == "buffer" and width != 32:
            raise ValueError("framing='buffer' needs width=32")
        self.width, self.framing, self.length_field = width, framing, tuple(length_field)
        self.fifo_log2 = dict(out_data=12, out_ctrl=5, in_data=12, in_resp=5, **(fifo_log2 or {}))
        self.addresses = dict(out_data=0, in_data=1, out_ctrl=2, in_resp=3, **(addresses or {}))
        self.buffer_words, self.usb_packet_words = buffer_words, usb_packet_words
        self.bus_domain, self.stream_domain = bus_domain, stream_domain
        pk = stream.Signature(packet_layout(width))
        super().__init__({
            "bus": Out(BusSignature()), "enable": In(1, init=1),
            "out_data": Out(pk), "out_ctrl": Out(pk), "in_data": In(pk), "in_resp": In(pk),
            "error": Out(2), "debug": Out(32),
        })

    def elaborate(self, platform):
        m = Module()
        a = self.addresses
        bd, sd = self.bus_domain, self.stream_domain
        ren = {"gpif": bd, "fifo": sd}
        # gx / fx: the two clocks again, each reset by either side's reset (the clock-crossing FIFOs' domains)
        rst_s_on_b = Signal(); rst_b_on_s = Signal()
        m.domains.gx = ClockDomain("gx", local=True)
        m.domains.fx = ClockDomain("fx", local=True)
        m.d.comb += [ClockSignal("gx").eq(ClockSignal(bd)), ResetSignal("gx").eq(ResetSignal(bd) | rst_s_on_b),
                     ClockSignal("fx").eq(ClockSignal(sd)), ResetSignal("fx").eq(ResetSignal(sd) | rst_b_on_s)]
        m.submodules.rs_g = FFSynchronizer(ResetSignal(sd), rst_s_on_b, o_domain=bd, reset_less=True)
        m.submodules.rs_f = FFSynchronizer(ResetSignal(bd), rst_b_on_s, o_domain=sd, reset_less=True)

        m.submodules.bus = bus = DomainRenamer(bd)(BusMaster(
            addr_data_tx=a["out_data"], addr_data_rx=a["in_data"], addr_ctrl_tx=a["out_ctrl"],
            addr_ctrl_rx=a["in_resp"], buffer_words=self.buffer_words, usb_packet_words=self.usb_packet_words))
        b = self.bus
        m.d.comb += [bus.d_i.eq(b.d_i), b.d_o.eq(bus.d_o), b.d_oe.eq(bus.d_oe), bus.ctl.eq(b.ctl),
                     bus.enb.eq(self.enable), b.sloe.eq(bus.sloe), b.slrd.eq(bus.slrd), b.slwr.eq(bus.slwr),
                     b.slcs.eq(0), b.pktend.eq(bus.pktend), b.fifoadr.eq(bus.fifoadr)]
        kw = dict(width=self.width, length_field=self.length_field, buffer_words=self.buffer_words)
        outs = [OutPath(self.fifo_log2["out_data"], framing=self.framing, **kw),
                OutPath(self.fifo_log2["out_ctrl"], framing=self.framing, **kw)]
        ins = [InPath(self.fifo_log2["in_data"], **kw), InPath(self.fifo_log2["in_resp"], **kw)]
        r_outs = [DomainRenamer(ren)(p) for p in outs]
        r_ins = [DomainRenamer(ren)(p) for p in ins]
        m.submodules.out_data_path, m.submodules.out_ctrl_path = r_outs
        m.submodules.in_data_path, m.submodules.in_resp_path = r_ins
        for j, (op, st) in enumerate(zip(outs, (self.out_data, self.out_ctrl))):
            r = bus.rd[j]
            m.d.comb += [op.push_data.eq(r["push_data"]), op.push_last.eq(r["push_last"]),
                         op.push_en.eq(r["push_en"]), r["local_empty"].eq(op.local_empty),
                         r["guard_ok"].eq(op.guard_ok),
                         st.payload.data.eq(op.tdata), st.payload.last.eq(op.tlast), st.valid.eq(op.tvalid),
                         op.tready.eq(st.ready)]
        for j, (ip, st) in enumerate(zip(ins, (self.in_data, self.in_resp))):
            w = bus.wr[j]
            m.d.comb += [ip.tdata.eq(st.payload.data), ip.tlast.eq(st.payload.last), ip.tvalid.eq(st.valid),
                         st.ready.eq(ip.tready),
                         w["avail"].eq(ip.avail), w["data"].eq(ip.data), w["last"].eq(ip.last),
                         ip.r_en.eq(w["r_en"])]
        m.d.comb += self.error.eq(Cat(outs[0].error, outs[1].error))
        m.d.comb += self.debug.eq(Cat(bus.state, bus.fifoadr, ins[0].avail, ins[1].avail, bus.held_valid,
                                      bus.collision, outs[0].overflow, outs[1].overflow, outs[0].local_empty,
                                      outs[1].local_empty, bus.probe))
        return m


FLAT_PARAMS = dict(DATA_RX_FIFO_SIZE=12, DATA_TX_FIFO_SIZE=12, CTRL_RX_FIFO_SIZE=5, CTRL_TX_FIFO_SIZE=5,
                   ADDR_DATA_TX=0, ADDR_DATA_RX=1, ADDR_CTRL_TX=2, ADDR_CTRL_RX=3)


def _wrapper(name, variants, addrs, rename):
    plist = ", ".join("%s = %d" % (k, v) for k, v in FLAT_PARAMS.items())
    ports = [rename.get(n, n) for n, _, _ in FLAT_PORTS]
    decl = []
    for (n, d, w), pn in zip(FLAT_PORTS, ports):
        kw = {"i": "input", "o": "output", "io": "inout"}[d]
        decl.append("  %s %s%s" % (kw, "" if w == 1 else "[%d:0] " % (w - 1), pn))
    conn = ", ".join(".%s(%s)" % (n, n) for n in ports)
    a = ("ADDR_DATA_TX == %(addr_data_tx)d && ADDR_DATA_RX == %(addr_data_rx)d && ADDR_CTRL_TX == %(addr_ctrl_tx)d"
         " && ADDR_CTRL_RX == %(addr_ctrl_rx)d") % addrs
    lines = ["module %s #(parameter %s) (" % (name, plist), ",\n".join(decl), ");", "  generate"]
    for i, v in enumerate(variants):
        cond = ("DATA_RX_FIFO_SIZE == %d && DATA_TX_FIFO_SIZE == %d && CTRL_RX_FIFO_SIZE == %d && "
                "CTRL_TX_FIFO_SIZE == %d && %s") % (tuple(v) + (a,))
        lines.append("    %sif (%s) begin : v%d" % ("" if i == 0 else "else ", cond, i))
        lines.append("      %s_d%d_%d_%d_%d core (%s);" % ((name,) + tuple(v) + (conn,)))
        lines.append("    end")
    lines.append("    else begin : unbuilt")
    lines.append("      %s_unbuilt_variant missing (); // generate again with this variant" % name)
    lines.append("    end")
    lines += ["  endgenerate", "endmodule", ""]
    return "\n".join(lines)


def generate(path, name="fx3_slave_fifo32", variants=((12, 12, 5, 5),), addrs=None, rename=None, pin_regs=False):
    """Write Verilog for FlatSlaveFifo32: one Amaranth-built core per FIFO-size variant (DATA_RX, DATA_TX, CTRL_RX,
    CTRL_TX log2 depths), named `<name>_d<a>_<b>_<c>_<d>`, plus a wrapper module `name` with the Verilog parameters
    of FLAT_PARAMS that picks the core by a generate-if (an instantiation with sizes that were not built fails at
    elaboration: missing module `<name>_unbuilt_variant`). No source-location attributes, so the text depends only on
    the design and the tool versions. `pin_regs`: FlatSlaveFifo32's option."""
    from amaranth.back import verilog
    addrs = dict(addr_data_tx=0, addr_data_rx=1, addr_ctrl_tx=2, addr_ctrl_rx=3, **(addrs or {}))
    rename = dict(rename or {})
    out = ["// %s: FX3 slave-FIFO bus master, generated by amaranth_fx3 (MIT). Variants: %s\n"
           % (name, ", ".join("%d/%d/%d/%d" % tuple(v) for v in variants))]
    for v in variants:
        top = FlatSlaveFifo32(DATA_RX_FIFO_SIZE=v[0], DATA_TX_FIFO_SIZE=v[1], CTRL_RX_FIFO_SIZE=v[2],
                              CTRL_TX_FIFO_SIZE=v[3], ADDR_DATA_TX=addrs["addr_data_tx"],
                              ADDR_DATA_RX=addrs["addr_data_rx"], ADDR_CTRL_TX=addrs["addr_ctrl_tx"],
                              ADDR_CTRL_RX=addrs["addr_ctrl_rx"], rename=rename, pin_regs=pin_regs)
        out.append(verilog.convert(top, name="%s_d%d_%d_%d_%d" % ((name,) + tuple(v)), ports=top.ports(),
                                   emit_src=False))
    out.append(_wrapper(name, list(variants), addrs, rename))
    with open(path, "w") as f:
        f.write("\n".join(out))
    return path


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Write the FX3 slave-FIFO bus master (flat ports) as Verilog")
    ap.add_argument("out", nargs="?", default="fx3_slave_fifo32.v")
    ap.add_argument("--name", default="fx3_slave_fifo32")
    ap.add_argument("--variant", action="append", default=[],
                    help="FIFO-size variant DATA_RX,DATA_TX,CTRL_RX,CTRL_TX (log2 words); repeatable; default 12,12,5,5")
    ap.add_argument("--pin-regs", action="store_true",
                    help="drive the pads from copies of the bus registers that can sit in the I/O tiles")
    a = ap.parse_args(argv)
    vs = [tuple(int(x) for x in v.split(",")) for v in a.variant] or [(12, 12, 5, 5)]
    generate(a.out, a.name, vs, pin_regs=a.pin_regs)


if __name__ == "__main__":
    main()
