"""Folding helpers: one pipelined datapath serving every bin of a channeliser bank in turn.

A `ChannelBank` delivers its m bins as one time-multiplexed bus: one bin per clock, the bin number on `bin`, each bin
every m clocks. A receiver built for one channel latches one clock in m and then idles or grinds through an
iterative datapath. A *folded* receiver turns that around: one fully pipelined datapath takes one (bin, sample) per
clock, and everything a single-channel receiver keeps in registers lives in RAM, one entry per bin.

This module holds the parts that do not depend on the modulation:

`BinState(layout, depth)`
    Per-bin registers in a simple dual-port RAM. The datapath reads bin b's entry at one pipeline stage (`rd_bin`
    in, `rd` out the next clock) and writes the updated entry at a later stage (`wr_bin`, `wr`, `wr_en`). The fields
    are an `amaranth.lib.data` layout, so the pipeline reads and writes named fields.

    The schedule rule (the one thing to get right): if the entry is read in clock c (address presented) and
    written in clock c + k, the next sample of the same bin must present its read address in clock c + k + 1 or
    later. With a bank whose bins recur every m clocks that means k < m. Then every visit sees the state its
    previous visit wrote, exactly as a register in a one-channel receiver would, and the folded datapath is that
    receiver once per bin. `check_schedule` states the rule for a given design.

`TagDecoder(slot_bins, lanes, payload)`
    A folded datapath emits at most one event record per clock and lane: a tag (the bin), some strobes (for
    example sof, stb, eof) and a shared payload (byte, flags, ...). Consumers written for one receiver per channel
    want one strobe per channel. TagDecoder turns the tags into per-slot strobes (`strobe[name][slot]`), with the
    payload on one shared bus (`payload`), valid in the clock of a strobe: the same shape as the bank's own output
    (shared bus plus one-hot strobes). Several lanes serve a block whose events come from different pipeline depths.

`SlotState(layout, depth, reads)`
    Per-slot registers of an event-rate block (one that sees a slot's events, not its samples: a byte-serial header
    parser behind a folded receiver, say) in LUT RAM with combinational read ports. Unlike BinState the state of a
    slot can be read in the same clock as its event and, through extra read ports, at any time by other logic
    (each port is its own copy of the bits it names, written in parallel). A per-slot `clear` bit stands in for a
    ResetInserter on the one-channel block: while it is high the slot's entry reads as `init` and writes to it are
    dropped, and it reads `init` until it is written again.

`amaranth_dsp.foldsim` has the matching verification harness: N one-channel reference receivers and the folded
block on the same bank bus, event streams compared channel by channel.
"""
from amaranth import *
from amaranth.lib import data, memory

__all__ = ["BinState", "SlotState", "TagDecoder", "check_schedule"]


def check_schedule(read_stage, write_stage, period):
    """Assert the read-modify-write rule for one BinState: read address at `read_stage`, write at `write_stage`
    (pipeline clock numbers), same bin again `period` clocks later (m for a bank)."""
    k = write_stage - read_stage
    assert k >= 0, "the write must come at or after the read"
    assert k < period, (f"state read at stage {read_stage}, written at {write_stage}: the same bin comes back after "
                        f"{period} clocks, so its next read would see stale state")
    return k


class BinState(Elaboratable):
    """Per-bin registers in RAM.

    layout:  `amaranth.lib.data` layout (or a dict of field name -> shape) of one bin's state.
    depth:   number of bins (entries).
    init:    initial value of every entry (an int, default 0, or a dict of field values as for a layout const).

    Ports (plain attributes):
      rd_bin   in   bin whose entry is read; `rd` holds it from the next clock on (one-clock read latency)
      rd       out  that entry, as a view of `layout`
      wr_bin   in   bin whose entry is written at the end of this clock when `wr_en` is high
      wr       in   the new entry (view of `layout`)
      wr_en    in

    A write and a read of the same bin in the same clock return the old entry (the schedule rule above keeps a
    design from ever doing that).
    """

    def __init__(self, layout, depth, init=0, name="state"):
        self.layout = data.StructLayout(layout) if isinstance(layout, dict) else layout
        self.depth = depth
        self.init = init
        self.name = name
        self.rd_bin = Signal(range(depth), name=f"{name}_rd_bin")
        self.rd = Signal(self.layout, name=f"{name}_rd")
        self.wr_bin = Signal(range(depth), name=f"{name}_wr_bin")
        self.wr = Signal(self.layout, name=f"{name}_wr")
        self.wr_en = Signal(name=f"{name}_wr_en")

    def init_value(self):
        if isinstance(self.init, int):
            return self.init
        return self.layout.const(self.init).as_value().value

    def elaborate(self, platform):
        m = Module()
        width = Shape.cast(self.layout).width
        m.submodules.mem = mem = memory.Memory(shape=width, depth=self.depth, init=[self.init_value()] * self.depth)
        rp = mem.read_port(domain="sync")
        wp = mem.write_port()
        m.d.comb += [rp.addr.eq(self.rd_bin), self.rd.as_value().eq(rp.data),
                     wp.addr.eq(self.wr_bin), wp.data.eq(self.wr.as_value()), wp.en.eq(self.wr_en)]
        return m


class SlotState(Elaboratable):
    """Per-slot state in LUT RAM, read combinationally.

    layout:  `amaranth.lib.data` layout (or dict of field name -> shape) of one slot's state.
    depth:   number of slots.
    reads:   {port name: field names, or None for every field}. Each port is a separate memory holding only its
             fields, all written together, so a port that names few fields costs few bits.
    init:    initial value of every entry (int or dict of field values); also what a cleared slot reads.
    lanes:   None, or {lane name: field names}: then `wr_en` has one bit per lane (in this order) and a write changes
             only the fields of the enabled lanes, with no read of the old entry (each lane is its own memory).
             Every field must be in exactly one lane.

    Ports (plain attributes):
      wr_slot, wr (view of `layout`), wr_en (1 bit, or one per lane)   write at the end of the clock
      clear    in  one bit per slot: high = the slot's writes are dropped and it reads `init` from the next clock on,
                   until it is written after clear falls (a ResetInserter on a one-channel block, clock for clock)
      rd_slot[p] in   (8 bits) slot read by port p; a slot number >= depth reads 0 (as an out-of-range `Array` does)
      rd[p]      out  that slot's entry in this clock (view of `layout`; fields the port does not name read 0)

    A read in the clock of a write to the same slot returns the entry before the write. A lane write to a slot that
    reads `init` because of a clear also writes `init` into the other lanes.
    """

    def __init__(self, layout, depth, reads, init=0, lanes=None, name="slot"):
        self.layout = data.StructLayout(layout) if isinstance(layout, dict) else layout
        assert 1 <= depth <= 256
        self.depth = depth
        self.name = name
        names = [n for n, _ in self.layout]
        self.reads = {p: tuple(names if f is None else f) for p, f in reads.items()}
        for p, fs in self.reads.items():
            assert set(fs) <= set(names), (p, fs)
        if lanes is None:
            self.lanes = {"all": tuple(names)}
        else:
            self.lanes = {k: tuple(v) for k, v in lanes.items()}
            flat = [f for v in self.lanes.values() for f in v]
            assert sorted(flat) == sorted(names), "every field in exactly one lane"
        self.init = init
        self.wr_slot = Signal(range(max(depth, 2)), name=f"{name}_wr_slot")
        self.wr = Signal(self.layout, name=f"{name}_wr")
        self.wr_en = Signal(len(self.lanes), name=f"{name}_wr_en")
        self.clear = Signal(depth, name=f"{name}_clear")
        self.rd_slot = {p: Signal(8, name=f"{name}_{p}_slot") for p in self.reads}
        self.rd = {p: Signal(self.layout, name=f"{name}_{p}_rd") for p in self.reads}

    def _init_value(self):
        if isinstance(self.init, int):
            return self.init
        return self.layout.const(self.init).as_value().value

    def elaborate(self, platform):
        m = Module()
        init = self._init_value()
        offs = {n: (f.offset, Shape.cast(f.shape).width) for n, f in self.layout._fields.items()}
        ival = lambda f: C((init >> offs[f][0]) & ((1 << offs[f][1]) - 1), offs[f][1])   # noqa: E731
        fld = lambda v, f: v[offs[f][0]:offs[f][0] + offs[f][1]]                          # noqa: E731
        # clr[s]: the slot reads init (cleared, not written since); a write while its clear is high is dropped
        clr = Signal(self.depth, name=f"{self.name}_clr")
        we = Signal(name=f"{self.name}_we")
        m.d.comb += we.eq(self.wr_en.any() & ~self.clear.bit_select(self.wr_slot, 1))
        for s in range(self.depth):
            m.d.sync += clr[s].eq(self.clear[s] | (clr[s] & ~(we & (self.wr_slot == s))))
        wr_clr = clr.bit_select(self.wr_slot, 1)
        wr_raw = self.wr.as_value()
        for p, fs in self.reads.items():
            ok = Signal(name=f"{self.name}_{p}_ok")
            pc = Signal(name=f"{self.name}_{p}_clr")
            m.d.comb += [ok.eq(self.rd_slot[p] < self.depth), pc.eq(clr.bit_select(self.rd_slot[p][:8], 1))]
            for k, (ln, lfs) in enumerate(self.lanes.items()):
                sub = [f for f in fs if f in lfs]
                if not sub:
                    continue
                width = sum(offs[f][1] for f in sub)
                iv, pos = 0, 0
                for f in sub:
                    iv |= ival(f).value << pos; pos += offs[f][1]
                mem = memory.Memory(shape=width, depth=self.depth, init=[iv] * self.depth)
                m.submodules[f"{self.name}_{p}_{ln}"] = mem
                wp = mem.write_port()
                lane_on = self.wr_en[k]
                m.d.comb += [wp.addr.eq(self.wr_slot), wp.en.eq(we & (lane_on | wr_clr)),
                             wp.data.eq(Mux(lane_on, Cat(*(fld(wr_raw, f) for f in sub)), Cat(*(ival(f) for f in sub))))]
                rp = mem.read_port(domain="comb")
                m.d.comb += rp.addr.eq(self.rd_slot[p])
                pos = 0
                for f in sub:
                    w = offs[f][1]
                    m.d.comb += fld(self.rd[p].as_value(), f).eq(Mux(ok, Mux(pc, ival(f), rp.data[pos:pos + w]), 0))
                    pos += w
        return m


class TagDecoder(Elaboratable):
    """Tagged event records -> per-slot strobes plus a shared payload bus.

    slot_bins: slot_bins[n] = the tag (bin) that slot n listens to. Tags not listed produce no strobe.
    lanes:     {lane name: strobe names}. A lane is one record stream with its own tag: a folded block that reports
               different kinds of event at different pipeline depths (so two bins can have an event in the same
               clock) gives each depth its own lane. A strobe name may appear in several lanes; its per-slot output
               is the OR of them. A plain list of strobe names means one lane called "main".
    payload:   layout (or dict of name -> shape) of the shared fields. The integrator makes sure no two lanes need
               a field in the same clock (or patches it per slot from the lane strobes, which are outputs too).
    registered: True = one register stage (strobes and payload), False = combinational decode.

    Inputs:  tag[lane], ins[(lane, strobe)] (high = that lane carries this strobe for its tag), payload_in.
    Outputs: strobe[name][n] for every slot n, lane_strobe[(lane, name)][n], payload.
    """

    def __init__(self, slot_bins, lanes, payload, registered=True):
        self.slot_bins = list(slot_bins)
        self.lanes = {"main": tuple(lanes)} if isinstance(lanes, (list, tuple)) else {k: tuple(v) for k, v in lanes.items()}
        self.payload_layout = data.StructLayout(payload) if isinstance(payload, dict) else payload
        self.registered = registered
        ntag = max(max(self.slot_bins) + 1 if self.slot_bins else 1, 2)
        self.tag = {ln: Signal(range(ntag), name=f"{ln}_tag") for ln in self.lanes}
        self.ins = {(ln, s): Signal(name=f"{ln}_{s}_in") for ln, ss in self.lanes.items() for s in ss}
        self.payload_in = Signal(self.payload_layout)
        names = []
        for ss in self.lanes.values():
            names += [s for s in ss if s not in names]
        n = len(self.slot_bins)
        self.lane_strobe = {(ln, s): [Signal(name=f"{ln}_{s}{k}") for k in range(n)] for ln, s in self.ins}
        self.strobe = {s: [Signal(name=f"{s}{k}") for k in range(n)] for s in names}
        self.payload = Signal(self.payload_layout)

    def elaborate(self, platform):
        m = Module()
        dom = m.d.sync if self.registered else m.d.comb
        dom += self.payload.eq(self.payload_in)
        for (ln, s), outs in self.lane_strobe.items():
            for k, b in enumerate(self.slot_bins):
                dom += outs[k].eq(self.ins[(ln, s)] & (self.tag[ln] == b))
        for s, outs in self.strobe.items():
            for k in range(len(self.slot_bins)):
                m.d.comb += outs[k].eq(Cat(*(self.lane_strobe[(ln, s)][k] for ln, ss in self.lanes.items() if s in ss)).any())
        return m
