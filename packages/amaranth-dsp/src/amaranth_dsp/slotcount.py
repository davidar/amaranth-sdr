"""Per-slot event counters: how often each of n slots (receivers, channels, bins) saw each kind of event.

`SlotCounters(n, kinds=("acq", "good"), width=16)`
    One counter per slot and kind, all in one LUT RAM word per slot, for the cost of two flops per slot and kind
    plus one adder per kind (not n adders): a typical use counts, per receiver of a bank, the acquisitions (sync
    hits) and the frames that ended with a good CRC, so that the host can compute a false-acquisition rate per slot.

Events come in two forms, which may be mixed:

- per-slot vectors: `ev[kind]` (also the attribute `<kind>`), n bits, bit s a one-clock pulse for slot s; any
  number of slots may pulse in the same clock.
- tagged: `t_slot` and a one-clock strobe `t_ev[kind]` (attribute `t_<kind>`), at most one slot per clock for each
  kind, as a folded receiver bank reports its events. A tagged and a vector event of one kind for the same slot in
  the same clock count once: a design drives one interface or the other per slot.

How it counts: each event toggles a per-slot, per-kind flop. A scanner visits one slot per clock, round robin: in
clock c it reads slot s's word and toggles, in clock c + 1 it writes the word back with one added to each count
whose toggle differs from the word's seen bit, and the seen bits updated. Each slot is visited every n clocks, so
two events of one kind on one slot within n clocks cancel: the block is meant for events that are at least n clocks
apart per slot and kind (a receiver's acquisition holds it for far longer than that).

Write-back stream: `wb_slot` and `wb_count[kind]` (width bits, combinational) are the slot written back in this
clock and its counts as written, i.e. the counts including every event up to about n clocks ago. A reader waits for
the slot it wants to come round (at most n clocks), so no second read port is needed.

Counts wrap at 2^width (a reader differences two readings modulo 2^width). The RAM, the toggles and the scanner are
reset-less on purpose: a reset of the clock domain neither clears the counts nor, by catching a toggle and a seen bit
out of step, adds a count; nothing needs initialising, the counts start from whatever the RAM holds (zero after
configuration on FPGAs that load initial RAM contents).

Word layout per slot: the counts of each kind in order, then one seen bit per kind: K * (width + 1) bits.
"""
from amaranth import *
from amaranth.lib import memory

__all__ = ["SlotCounters"]


class SlotCounters(Elaboratable):
    """n slots (n >= 2), one counter per slot and kind.

    kinds: input names, one per kind of event (Python identifiers). Each kind gets a vector input `<kind>` (n) and a
    tagged strobe `t_<kind>`; internal signal names use the kind's first letter when the first letters are distinct.
    width: counter width in bits.
    """

    def __init__(self, n, kinds=("acq", "good"), width=16):
        assert n >= 2                       # n = 1 would read and write one address in the same clock
        kinds = tuple(kinds)
        assert kinds and len(set(kinds)) == len(kinds) and all(k.isidentifier() for k in kinds)
        self.n, self.kinds, self.width = n, kinds, width
        firsts = [k[0] for k in kinds]
        self._tag = dict(zip(kinds, firsts if len(set(firsts)) == len(firsts) else kinds))
        self.ev = {}
        for k in kinds:
            self.ev[k] = Signal(n, name=k)
            setattr(self, k, self.ev[k])
        self.t_slot = Signal(range(n))
        self.t_ev = {}
        for k in kinds:
            self.t_ev[k] = Signal(name=f"t_{k}")
            setattr(self, f"t_{k}", self.t_ev[k])
        # write-back stream (driven by the scanner; RTLIL names s1 / new_<tag> are the scanner's own)
        self.wb_slot = Signal(range(n), reset_less=True, name="s1")
        self.wb_count = {k: Signal(width, name=f"new_{self._tag[k]}") for k in kinds}

    def _counters(self, m):
        """Build the counters into module m (a subclass that reads the write-back stream calls it on its own
        module first)."""
        n, kinds, w = self.n, self.kinds, self.width
        nk = len(kinds)
        m.submodules.mem = mem = memory.Memory(shape=nk * (w + 1), depth=n, init=[])
        wr = mem.write_port()
        rd = mem.read_port(domain="sync", transparent_for=())

        # ---- event toggles (reset-less: they and the RAM's seen bits must survive a reset together)
        tog = {k: Signal(n, reset_less=True, name=f"t{self._tag[k]}") for k in kinds}
        tag = Signal(n)
        m.d.comb += tag.eq(Const(1, n) << self.t_slot)
        m.d.sync += [tog[k].eq(tog[k] ^ (self.ev[k] | Mux(self.t_ev[k], tag, 0))) for k in kinds]
        # ---- scanner: clock c reads slot s and its toggles, clock c+1 writes slot s back
        # reset-less as well: the scanner runs straight through a reset, so a reset can never write a stale
        # toggle into a seen bit (that would add a spurious count)
        s = Signal(range(n), reset_less=True, name="s"); s1 = self.wb_slot
        x = {k: Signal(reset_less=True, name=f"x_{self._tag[k]}") for k in kinds}
        m.d.comb += rd.addr.eq(s)
        m.d.sync += [s.eq(Mux(s == n - 1, 0, s + 1)), s1.eq(s)] + [x[k].eq(tog[k].bit_select(s, 1)) for k in kinds]
        d = rd.data
        new = self.wb_count
        m.d.comb += [new[k].eq(d[j * w:(j + 1) * w] + (x[k] ^ d[nk * w + j])) for j, k in enumerate(kinds)]
        m.d.comb += [wr.addr.eq(s1), wr.en.eq(1), wr.data.eq(Cat(*(new[k] for k in kinds), *(x[k] for k in kinds)))]

    def elaborate(self, platform):
        m = Module()
        self._counters(m)
        return m
