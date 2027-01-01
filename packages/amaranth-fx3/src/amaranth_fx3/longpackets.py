"""Packets longer than one FX3 DMA buffer, FPGA -> host, at full rate: they go out as full buffers without PKTEND, and
PKTEND comes only with the packet's last word. (Made for the NTBs of a CDC-NCM function, which reach 64 KiB; nothing
here looks inside a packet.)

What `slavefifo` already does: `BusMaster` keeps a per-thread count of the words in the FX3's current buffer (`wcnt`,
mod buffer_words), asserts PKTEND only with a packet's last word (plus the pad word when that word ends on a USB-packet
multiple), and leaves a burst without PKTEND whenever `avail` drops or WATERMARK falls; a word that fills the buffer
commits it by itself. So a packet of any length is already framed right on the bus.

What it does not: `InPath`'s `PacketStore(release_when_full=True)` offers words only while a whole packet is inside or
the store is completely full, so a packet longer than the store dribbles out about one word per arbitration round
(SETTLE + DECIDE + POST + NEXT per word) once the store has filled: correct, but far too slow.

`BufferGateStore` replaces that gate: it offers words while a whole packet is inside OR while it holds at least the
words still missing from the FX3's current buffer. It tracks the bus master's `wcnt` exactly (a word read advances
it mod buffer_words, a packet's last word resets it to 0), so once it opens for a buffer it cannot run dry before that
buffer is full: the bus master writes whole buffers in one burst each (as far as WATERMARK allows). A short packet
still goes as soon as it is whole.

`LongPacketSlaveFifo` composes the unmodified `BusMaster`, `OutPath` and `InPath` with a BufferGateStore on the data IN
thread, fed in the bus clock domain directly (no clock-crossing FIFO on that thread: its source runs on the bus
clock). The other three threads are as in `SlaveFifo`.
"""
from amaranth import *
from amaranth.lib.cdc import FFSynchronizer
from amaranth.lib.fifo import SyncFIFOBuffered

from .slavefifo import BusMaster, OutPath, InPath, MAX_WORDS, USB_PACKET_WORDS


class BufferGateStore(Elaboratable):
    """FIFO of `depth` 33-bit entries (word + last), read side gated per FX3 buffer (see the module docstring).
    depth >= buffer_words is required (a buffer's worth must fit to open); 2 x buffer_words lets the next buffer fill
    while one drains. Write side: w_data, w_last, w_en, w_rdy. Read side (to BusMaster.wr[j]): r_data, r_last, r_valid
    (= avail), r_en."""

    def __init__(self, buffer_words=MAX_WORDS, depth=None):
        depth = 2 * buffer_words if depth is None else depth
        if depth < buffer_words:
            self._MustUse__silence = True
            raise ValueError("depth must be >= buffer_words")
        self.buffer_words, self.depth = buffer_words, depth
        self.w_data = Signal(32); self.w_last = Signal(); self.w_en = Signal(); self.w_rdy = Signal()
        self.r_data = Signal(32); self.r_last = Signal(); self.r_valid = Signal(); self.r_en = Signal()
        self.packets = Signal(range(depth + 1))
        self.level = Signal(range(depth + 1))
        self.pos = Signal(range(buffer_words))      # words already in the FX3's current buffer (= BusMaster wcnt)

    def elaborate(self, platform):
        m = Module()
        BW = self.buffer_words
        m.submodules.fifo = f = SyncFIFOBuffered(width=33, depth=self.depth)
        m.d.comb += [f.w_data.eq(Cat(self.w_data, self.w_last)), f.w_en.eq(self.w_en), self.w_rdy.eq(f.w_rdy),
                     self.r_data.eq(f.r_data[:32]), self.r_last.eq(f.r_data[32]), self.level.eq(f.level)]
        need = Signal(range(BW + 1))
        m.d.comb += need.eq(BW - self.pos)
        opened = (self.packets != 0) | (f.level >= need)
        m.d.comb += [self.r_valid.eq(f.r_rdy & opened), f.r_en.eq(self.r_en & self.r_valid)]
        take = self.r_en & self.r_valid
        with m.If(take):
            with m.If(self.r_last | (self.pos == BW - 1)):
                m.d.sync += self.pos.eq(0)
            with m.Else():
                m.d.sync += self.pos.eq(self.pos + 1)
        inc = self.w_en & f.w_rdy & self.w_last
        dec = take & self.r_last
        with m.If(inc & ~dec):
            m.d.sync += self.packets.eq(self.packets + 1)
        with m.Elif(dec & ~inc):
            m.d.sync += self.packets.eq(self.packets - 1)
        return m


class LongPacketSlaveFifo(Elaboratable):
    """A slave-FIFO block for long packets: data IN thread = BufferGateStore in the bus clock, the other three
    threads as SlaveFifo with width 32.

    Domains: "gpif" (bus clock: BusMaster, data IN store, and the `in_*` data stream), "sync" (stream clock of the
    out_data / out_ctrl / in_resp paths; may be the same clock as gpif).
    Bus: d_i, d_o, d_oe, ctl, sloe, slrd, slwr, slcs, pktend, fifoadr (plain signals, the members of BusSignature).
    Streams (32-bit, AXI-shaped): in_data_* (gpif domain, last = packet end), in_resp_* (sync), out_data_*,
    out_ctrl_* (sync; framing "buffer": one packet per FX3 buffer).
    `addresses` as SlaveFifo (default out_data 0, in_data 1, out_ctrl 2, in_resp 3)."""

    def __init__(self, *, buffer_words=MAX_WORDS, usb_packet_words=USB_PACKET_WORDS, store_depth=None,
                 fifo_log2=None, addresses=None, out_framing="buffer"):
        self.buffer_words, self.usb_packet_words = buffer_words, usb_packet_words
        self.store_depth = store_depth
        self.fifo_log2 = {**dict(out_data=12, out_ctrl=5, in_resp=5), **(fifo_log2 or {})}
        self.addresses = {**dict(out_data=0, in_data=1, out_ctrl=2, in_resp=3), **(addresses or {})}
        self.out_framing = out_framing
        self.enable = Signal(init=1)
        self.d_i = Signal(32); self.d_o = Signal(32); self.d_oe = Signal(); self.ctl = Signal(4)
        self.sloe = Signal(init=1); self.slrd = Signal(init=1); self.slwr = Signal(init=1); self.slcs = Signal()
        self.pktend = Signal(init=1); self.fifoadr = Signal(2)

        def st(pre):
            return dict(data=Signal(32, name=pre + "_data"), last=Signal(name=pre + "_last"),
                        valid=Signal(name=pre + "_valid"), ready=Signal(name=pre + "_ready"))
        self.in_data, self.in_resp, self.out_data, self.out_ctrl = st("in_data"), st("in_resp"), st("out_data"), \
            st("out_ctrl")
        self.debug = Signal(32)
        self.store_level = Signal(range((store_depth or 2 * buffer_words) + 1))

    def elaborate(self, platform):
        m = Module()
        a = self.addresses
        # gx / fx: each clock, reset by either side's reset (the clock-crossing FIFOs' domains), as SlaveFifo
        rst_s_on_b = Signal(); rst_b_on_s = Signal()
        m.domains.gx = ClockDomain("gx", local=True)
        m.domains.fx = ClockDomain("fx", local=True)
        m.d.comb += [ClockSignal("gx").eq(ClockSignal("gpif")), ResetSignal("gx").eq(ResetSignal("gpif") | rst_s_on_b),
                     ClockSignal("fx").eq(ClockSignal("sync")), ResetSignal("fx").eq(ResetSignal("sync") | rst_b_on_s)]
        m.submodules.rs_g = FFSynchronizer(ResetSignal("sync"), rst_s_on_b, o_domain="gpif", reset_less=True)
        m.submodules.rs_f = FFSynchronizer(ResetSignal("gpif"), rst_b_on_s, o_domain="sync", reset_less=True)

        m.submodules.bus = bus = DomainRenamer("gpif")(BusMaster(
            addr_data_tx=a["out_data"], addr_data_rx=a["in_data"], addr_ctrl_tx=a["out_ctrl"],
            addr_ctrl_rx=a["in_resp"], buffer_words=self.buffer_words, usb_packet_words=self.usb_packet_words))
        m.d.comb += [bus.d_i.eq(self.d_i), self.d_o.eq(bus.d_o), self.d_oe.eq(bus.d_oe), bus.ctl.eq(self.ctl),
                     bus.enb.eq(self.enable), self.sloe.eq(bus.sloe), self.slrd.eq(bus.slrd), self.slwr.eq(bus.slwr),
                     self.slcs.eq(0), self.pktend.eq(bus.pktend), self.fifoadr.eq(bus.fifoadr)]
        ren = {"gpif": "gpif", "fifo": "sync"}
        kw = dict(width=32, buffer_words=self.buffer_words)
        outs = [OutPath(self.fifo_log2["out_data"], framing=self.out_framing, **kw),
                OutPath(self.fifo_log2["out_ctrl"], framing=self.out_framing, **kw)]
        resp = InPath(self.fifo_log2["in_resp"], **kw)
        m.submodules.out_data_path = DomainRenamer(ren)(outs[0])
        m.submodules.out_ctrl_path = DomainRenamer(ren)(outs[1])
        m.submodules.in_resp_path = DomainRenamer(ren)(resp)
        m.submodules.in_data_store = store = DomainRenamer("gpif")(
            BufferGateStore(self.buffer_words, self.store_depth))
        for j, (op, s) in enumerate(zip(outs, (self.out_data, self.out_ctrl))):
            r = bus.rd[j]
            m.d.comb += [op.push_data.eq(r["push_data"]), op.push_last.eq(r["push_last"]),
                         op.push_en.eq(r["push_en"]), r["local_empty"].eq(op.local_empty),
                         r["guard_ok"].eq(op.guard_ok),
                         s["data"].eq(op.tdata), s["last"].eq(op.tlast), s["valid"].eq(op.tvalid),
                         op.tready.eq(s["ready"])]
        w0, w1 = bus.wr[0], bus.wr[1]
        m.d.comb += [store.w_data.eq(self.in_data["data"]), store.w_last.eq(self.in_data["last"]),
                     store.w_en.eq(self.in_data["valid"]), self.in_data["ready"].eq(store.w_rdy),
                     w0["avail"].eq(store.r_valid), w0["data"].eq(store.r_data), w0["last"].eq(store.r_last),
                     store.r_en.eq(w0["r_en"]), self.store_level.eq(store.level)]
        m.d.comb += [resp.tdata.eq(self.in_resp["data"]), resp.tlast.eq(self.in_resp["last"]),
                     resp.tvalid.eq(self.in_resp["valid"]), self.in_resp["ready"].eq(resp.tready),
                     w1["avail"].eq(resp.avail), w1["data"].eq(resp.data), w1["last"].eq(resp.last),
                     resp.r_en.eq(w1["r_en"])]
        m.d.comb += self.debug.eq(Cat(bus.state, bus.fifoadr, store.r_valid, resp.avail, bus.held_valid,
                                      bus.collision, outs[0].overflow, outs[1].overflow, outs[0].local_empty,
                                      outs[1].local_empty, bus.probe))
        return m
