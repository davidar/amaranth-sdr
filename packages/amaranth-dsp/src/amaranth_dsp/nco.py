"""NcoMix: complex multiply by a numerically controlled oscillator, one sample per strobe.

The oscillator is TunableDdc's: a 32-bit phase accumulator whose top 12 bits address a 1024-entry quarter-wave
table of 16-bit magnitudes (sin(pi/2 (k + 1/2) / 1024) x 65535, `quarter_table`), read twice per sample (address
and its complement) from one dual-port RAMB18. Sample n is multiplied by e^{-j phase_n} (sign = -1, a mixer) or
e^{+j phase_n} (sign = +1, a derotator), phase_n = phase0 + n inc (mod 2^32), where n counts strobes since the last
`load` (phase0 taken with the first strobe after it) or since reset (phase0 = 0).

`load` must come at least one clock before the strobe of the first sample it applies to.

Output: (x * (cos +- j sin)) >> drop, either floor (round=False) or round half up, then saturated to out_width
(sat=True) or truncated to out_width (the caller guarantees the range). The pipeline runs every clock: stb comes
4 clocks after the input strobe. `ncomix_golden` is the bit-exact model.
"""
import numpy as np
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from .tunable_ddc import quarter_table

PHASE_BITS = 12
TABLE_BITS = 16


def nco_table(phase):
    """(cos, sin) for 32-bit phases (numpy, vectorised)."""
    t = np.array(quarter_table(), dtype=np.int64)
    p = (np.asarray(phase, dtype=np.int64) & 0xFFFFFFFF) >> (32 - PHASE_BITS)
    quad = p >> (PHASE_BITS - 2)
    a = p & ((1 << (PHASE_BITS - 2)) - 1)
    na = ((1 << (PHASE_BITS - 2)) - 1) - a
    ta, tn = t[a], t[na]
    sin = np.select([quad == 0, quad == 1, quad == 2, quad == 3], [ta, tn, -ta, -tn])
    cos = np.select([quad == 0, quad == 1, quad == 2, quad == 3], [tn, -ta, -tn, ta])
    return cos, sin


def ncomix_golden(i, q, inc, phase0=0, sign=-1, drop=13, round=False, out_width=16, sat=False):
    i = np.asarray(i, dtype=np.int64); q = np.asarray(q, dtype=np.int64)
    n = len(i)
    ph = (int(phase0) + np.arange(n, dtype=np.int64) * (int(inc) & 0xFFFFFFFF)) & 0xFFFFFFFF
    cos, sin = nco_table(ph)
    if sign < 0:
        re, im = i * cos + q * sin, q * cos - i * sin
    else:
        re, im = i * cos - q * sin, i * sin + q * cos
    if round:
        re, im = re + (1 << (drop - 1)), im + (1 << (drop - 1))
    re, im = re >> drop, im >> drop
    if sat:
        lim = 1 << (out_width - 1)
        re, im = np.clip(re, -lim, lim - 1), np.clip(im, -lim, lim - 1)
    return re, im


class NcoMix(wiring.Component):
    def __init__(self, in_width=12, out_width=16, drop=13, sign=-1, round=False, sat=False):
        self.in_width, self.out_width, self.drop = in_width, out_width, drop
        self.sign, self.round, self.sat = sign, round, sat
        self.latency = 4
        super().__init__({
            "i_in": In(signed(in_width)), "q_in": In(signed(in_width)), "stb_in": In(1),
            "inc": In(32), "phase0": In(32), "load": In(1),
            "i": Out(signed(out_width)), "q": Out(signed(out_width)), "stb": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        ib = self.in_width
        QB = PHASE_BITS - 2
        m.submodules.tab = tab = memory.Memory(shape=TABLE_BITS, depth=1 << QB, init=quarter_table())
        ra = tab.read_port(domain="sync"); rb = tab.read_port(domain="sync")
        acc = Signal(32); pend = Signal(); ph0 = Signal(32)
        with m.If(self.load):
            m.d.sync += [pend.eq(1), ph0.eq(self.phase0)]
        cur = Signal(32)
        m.d.comb += cur.eq(Mux(pend, ph0, acc))
        p = cur[32 - PHASE_BITS:]
        quad = p[QB:]
        a = p[:QB]
        m.d.comb += [ra.addr.eq(a), rb.addr.eq(~a), ra.en.eq(self.stb_in), rb.en.eq(self.stb_in)]
        i0 = Signal(signed(ib)); q0 = Signal(signed(ib)); quad0 = Signal(2); v0 = Signal()
        m.d.sync += v0.eq(self.stb_in)
        with m.If(self.stb_in):
            m.d.sync += [acc.eq(cur + self.inc), i0.eq(self.i_in), q0.eq(self.q_in), quad0.eq(quad)]
            with m.If(~self.load):
                m.d.sync += pend.eq(0)
        ta = Signal(TABLE_BITS); tn = Signal(TABLE_BITS)
        m.d.comb += [ta.eq(ra.data), tn.eq(rb.data)]
        sw = TABLE_BITS + 1
        sin1 = Signal(signed(sw)); cos1 = Signal(signed(sw)); i1 = Signal(signed(ib)); q1 = Signal(signed(ib)); v1 = Signal()
        m.d.sync += [v1.eq(v0), i1.eq(i0), q1.eq(q0)]
        with m.Switch(quad0):
            with m.Case(0): m.d.sync += [sin1.eq(ta), cos1.eq(tn)]
            with m.Case(1): m.d.sync += [sin1.eq(tn), cos1.eq(-ta)]
            with m.Case(2): m.d.sync += [sin1.eq(-ta), cos1.eq(-tn)]
            with m.Case(3): m.d.sync += [sin1.eq(-tn), cos1.eq(ta)]
        pw = ib + sw
        p_ic = Signal(signed(pw)); p_qs = Signal(signed(pw)); p_qc = Signal(signed(pw)); p_is = Signal(signed(pw)); v2 = Signal()
        m.d.sync += [v2.eq(v1), p_ic.eq(i1 * cos1), p_qs.eq(q1 * sin1), p_qc.eq(q1 * cos1), p_is.eq(i1 * sin1)]
        s_i = Signal(signed(pw + 1)); s_q = Signal(signed(pw + 1)); v3 = Signal()
        if self.sign < 0:
            m.d.sync += [v3.eq(v2), s_i.eq(p_ic + p_qs), s_q.eq(p_qc - p_is)]
        else:
            m.d.sync += [v3.eq(v2), s_i.eq(p_ic - p_qs), s_q.eq(p_is + p_qc)]
        oi = Signal(signed(self.out_width)); oq = Signal(signed(self.out_width)); v4 = Signal()
        m.d.sync += v4.eq(v3)
        lim = 1 << (self.out_width - 1)
        for s, o in ((s_i, oi), (s_q, oq)):
            r = (s + (1 << (self.drop - 1))) >> self.drop if self.round else s >> self.drop
            if self.sat:
                m.d.sync += o.eq(Mux(r >= lim, lim - 1, Mux(r < -lim, -lim, r)))
            else:
                m.d.sync += o.eq(r)
        m.d.comb += [self.i.eq(oi), self.q.eq(oq), self.stb.eq(v4)]
        return m
