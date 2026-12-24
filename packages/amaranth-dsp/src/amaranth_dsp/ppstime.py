"""PPS time: a UTC time-of-day label for every sample of a stream, disciplined by a GPS pulse per second, beside a
free-running sample counter that is never stepped.

  PpsTime      seconds + ticks, set to UTC at the next PPS edge (arm, then the edge takes the armed value), the
               measured samples per second, PPS presence, a flywheel (holdover) when the PPS goes, glitch rejection,
               and the phase error at reacquisition.
  StampAnchor  the sample counter at the first sample a downstream block counts after its reset is released: the
               anchor that turns that block's own short stamp counter (e.g. a 24-bit frame start time) back into the
               sample counter.
  PpsModel     the same rules as an event model over sample indices, and label_from(): the label of any later sample
               from the newest accepted edge (what a host computes from a register snapshot).

Time model. The sample counter `time` (64 bits, + 1 per sample) stays free-running and monotonic, so anything
scheduled or accounted in sample-counter time (timed transmit, loss counts) never moves when the clock is set. UTC
is a second counter in VITA 49 terms: integer seconds (TSI = UTC, POSIX seconds) + fractional sample count since
that second (TSF = sample count, rolling over to 0 at the integer-second boundary). This differs from UHD, which
jumps its single time counter at the PPS.

Per sample (a clock with `stb`): `utc_sec` / `utc_ticks` label that sample. At an accepted PPS edge the sample of that
clock (if any) is tick 0 of the new second. Definitions, P = `period` (ticks per second: the last measured, else
`nominal`), M = P >> win_log2 (the acceptance half-window; with the default 12, ~244 us), d = ticks since the last
boundary:

  present     an edge has been accepted and the flywheel has not run since
  accept      edge and (not present, or P - M <= d <= P + M); otherwise a glitch (counted, ignored)
  measure     an accepted edge while present: P <- d (the exact sample count between two PPS edges)
  seconds     accepted edge: armed -> sec <- the armed value (and utc_set); else sec + (d >= P/2)
  flywheel    no accepted edge by d = P + M: sec + 1, d <- M (the boundary was M ticks ago: no phase step), holdover;
              then every P ticks. A late edge after the flywheel reacquires (d < P/2: the flywheel already counted that
              second) and records the phase error (edge minus flywheel boundary, signed ticks) in `reacq`.

So with PPS present every second is exactly the sample count between two PPS edges, and the frequency error of the
sample clock against GPS is period / nominal - 1 to one sample per second; in holdover the seconds keep the last
measured length. A host reproduces the labels exactly from (edge time, edge seconds, P): `label_from`.

Prior art for the interface: UHD's time_spec / set_time_next_pps (arm, take effect at the next PPS edge), VITA 49.0
TSI/TSF fields, GNU Radio's rx_time tag (full seconds, fraction).
"""
from amaranth import *
from amaranth.lib.cdc import FFSynchronizer

WIN_LOG2 = 12           # default acceptance half-window: M = P >> 12


class PpsTime(Elaboratable):
    """The UTC second counter, in one clock domain ("sync"; rename it to the sample clock's domain).

    nominal:     samples per second before the first measurement (the nominal sample rate), 2^8 < nominal < 2^31.
    sync_stages: flops on `pps` (asynchronous input); 0 = `pps` is already synchronous.
    win_log2:    M = P >> win_log2, the acceptance half-window and the flywheel's grace.

    In:  pps, stb (a sample this clock), time (the 64-bit sample counter, for edge stamps), arm (pulse) + arm_sec
         (the seconds label of the next accepted edge).
    Out: utc_sec / utc_ticks (the label of this clock's sample, combinational); present, holdover, utc_set, armed,
         measured; period (P); edge_time / edge_sec (sample counter and label of the last accepted edge); edges
         (accepted, 16 bits), glitches (rejected, 8 bits), fly (flywheel seconds), reacq (signed ticks); edge_stb (a
         pulse with each accepted edge); sec / ticks (the registers behind utc_sec / utc_ticks).
    """

    def __init__(self, nominal, sync_stages=2, win_log2=WIN_LOG2):
        assert 1 << 8 < nominal < 1 << 31
        self.nominal, self.sync_stages, self.win_log2 = nominal, sync_stages, win_log2
        self.pps = Signal(); self.stb = Signal(); self.time = Signal(64)
        self.arm = Signal(); self.arm_sec = Signal(32)
        self.utc_sec = Signal(32); self.utc_ticks = Signal(32)
        self.present = Signal(); self.holdover = Signal(); self.utc_set = Signal(); self.armed = Signal()
        self.measured = Signal()
        self.period = Signal(32, init=nominal)
        self.edge_time = Signal(64); self.edge_sec = Signal(32)
        self.edges = Signal(16); self.glitches = Signal(8); self.fly = Signal(32); self.reacq = Signal(32)
        self.edge_stb = Signal()          # pulse: an accepted edge this clock
        self.sec = Signal(32); self.ticks = Signal(32)   # the registers behind utc_sec / utc_ticks

    def elaborate(self, platform):
        m = Module()
        p_s = Signal(); p_d = Signal()
        if self.sync_stages:
            m.submodules.pps_sync = FFSynchronizer(self.pps, p_s, stages=self.sync_stages)
        else:
            m.d.comb += p_s.eq(self.pps)
        m.d.sync += p_d.eq(p_s)
        edge = Signal()
        m.d.comb += edge.eq(p_s & ~p_d)

        P = self.period; ticks = self.ticks; sec = self.sec
        M = Signal(32); half = Signal(32)
        m.d.comb += [M.eq(P >> self.win_log2), half.eq(P >> 1)]
        got = Signal(); arm_val = Signal(32)
        m.d.comb += self.present.eq(got & ~self.holdover)
        in_win = Signal(); accept = Signal(); synth = Signal(); late = Signal()
        m.d.comb += [in_win.eq((ticks + M >= P) & (ticks <= P + M)),
                     accept.eq(edge & (~self.present | in_win)),
                     late.eq(ticks >= half),
                     synth.eq(~accept & (ticks >= P + M)),
                     self.edge_stb.eq(accept)]
        new_sec = Signal(32)
        m.d.comb += new_sec.eq(Mux(self.armed, arm_val, sec + late))
        # this clock's sample label
        m.d.comb += [self.utc_sec.eq(Mux(accept, new_sec, Mux(synth, sec + 1, sec))),
                     self.utc_ticks.eq(Mux(accept, 0, Mux(synth, M, ticks)))]

        with m.If(accept):
            m.d.sync += [ticks.eq(self.stb), sec.eq(new_sec), got.eq(1), self.holdover.eq(0),
                         self.edge_time.eq(self.time), self.edge_sec.eq(new_sec), self.edges.eq(self.edges + 1),
                         self.armed.eq(0)]
            with m.If(self.armed):
                m.d.sync += self.utc_set.eq(1)
            with m.If(self.present):
                m.d.sync += [P.eq(ticks), self.measured.eq(1)]
            with m.If(self.holdover):
                m.d.sync += self.reacq.eq(Mux(late, ticks - P, ticks))
        with m.Elif(synth):
            m.d.sync += [sec.eq(sec + 1), ticks.eq(M + self.stb), self.holdover.eq(1), self.fly.eq(self.fly + 1)]
        with m.Else():
            m.d.sync += ticks.eq(ticks + self.stb)
        with m.If(edge & ~accept):
            m.d.sync += self.glitches.eq(self.glitches + 1)
        with m.If(self.arm):                 # after the accept above: an arm in the edge's clock waits for the next edge
            m.d.sync += [self.armed.eq(1), arm_val.eq(self.arm_sec)]
        return m


class StampAnchor(Elaboratable):
    """The anchor of a downstream block's own stamp counter (one domain: that block's). `run` = the block's reset
    released (drive it from the very level its reset is made of), stb / time = the samples it is fed and the sample
    counter that travels with them. `anchor` is time[31:0] of the first sample with stb while run; `seen` is set from
    then until run drops; `count` counts anchors taken (one per run start, wrapping).

    For a block that registers stb once and then counts now += 1 per sample (so the first sample is now = 1), the
    sample counter of a stamp is (anchor + now - 1) mod 2^width of `now`; a host widens it with a nearby reference."""

    def __init__(self):
        self.run = Signal(); self.stb = Signal(); self.time = Signal(64)
        self.anchor = Signal(32); self.count = Signal(16); self.seen = Signal()

    def elaborate(self, platform):
        m = Module()
        with m.If(~self.run):
            m.d.sync += self.seen.eq(0)
        with m.Elif(self.stb & ~self.seen):
            m.d.sync += [self.anchor.eq(self.time[0:32]), self.seen.eq(1), self.count.eq(self.count + 1)]
        return m


class PpsModel:
    """PpsTime's rules as an event model over sample indices. An edge "at sample e" = the first sample at or after the
    edge's clock (that sample is tick 0 of the new second). advance(s) processes every event at a sample index <= s;
    label(s) is then what utc_sec / utc_ticks show for sample s. Attributes mirror PpsTime's outputs: P (period),
    measured, present, hold (holdover), set (utc_set), armed (None or the armed seconds), edge_s / edge_sec, edges,
    glitches, fly, reacq."""

    def __init__(self, nominal, win_log2=WIN_LOG2):
        self.nominal, self.win_log2 = nominal, win_log2
        self.P = nominal; self.measured = False; self.got = False; self.hold = False; self.set = False
        self.armed = None; self.sec = 0; self.base = 0; self.edge_s = 0; self.edge_sec = 0
        self.edges = 0; self.glitches = 0; self.fly = 0; self.reacq = 0; self.pos = -1

    @property
    def M(self): return self.P >> self.win_log2

    @property
    def present(self): return self.got and not self.hold

    def _synth_until(self, s, strict):
        """Flywheel seconds at indices < s (strict) or <= s."""
        while True:
            k = self.base + self.P + self.M
            if k > s or (strict and k == s): return
            self.sec = (self.sec + 1) & 0xFFFFFFFF; self.base += self.P; self.hold = True; self.fly += 1

    def advance(self, s):
        self._synth_until(s, strict=False); self.pos = max(self.pos, s)

    def edge(self, e):
        """An edge at sample index e (>= every earlier event). Returns True when accepted."""
        self._synth_until(e, strict=True)
        d = e - self.base; P, M = self.P, self.M
        if self.present and not (P - M <= d <= P + M):
            self.glitches += 1; self.pos = max(self.pos, e); return False
        late = d >= P >> 1
        new = self.armed if self.armed is not None else (self.sec + late) & 0xFFFFFFFF
        if self.hold: self.reacq = d - P if late else d
        if self.present: self.P = d; self.measured = True
        if self.armed is not None: self.set = True
        self.armed = None; self.sec = new; self.base = e; self.got = True; self.hold = False
        self.edge_s = e; self.edge_sec = new; self.edges += 1; self.pos = max(self.pos, e)
        return True

    def arm(self, sec): self.armed = sec & 0xFFFFFFFF

    def label(self, s):
        self.advance(s)
        return self.sec, s - self.base


def label_from(edge_flat, edge_sec, P, flat, win_log2=WIN_LOG2):
    """PpsTime's label of sample counter value `flat` (>= edge_flat), from the newest accepted edge before it and the
    period then: (seconds, ticks). Exact while no later edge was accepted before `flat`."""
    d = flat - edge_flat; M = P >> win_log2
    if d < 0: raise ValueError("flat before the edge")
    if d < P + M: return edge_sec, d
    j = (d - M) // P
    return (edge_sec + j) & 0xFFFFFFFF, d - j * P
