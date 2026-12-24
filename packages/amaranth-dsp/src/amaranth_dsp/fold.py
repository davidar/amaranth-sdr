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

`amaranth_dsp.foldsim` has the matching verification harness: N one-channel reference receivers and the folded
block on the same bank bus, event streams compared channel by channel.
"""
from amaranth import *
from amaranth.lib import data, memory

__all__ = ["BinState", "TagDecoder", "check_schedule"]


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
