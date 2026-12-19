"""Digital up-converter back end: narrow baseband in, 60 MS/s out (the transmit mirror of ``ddc.Ddc``).

halfband interpolate by 2 (15 taps, 4 multipliers) -> CIC interpolate by R (order 4) -> round to the DAC width.
Total ratio 2R; ``halfband=False`` gives ratio R for odd ratios. One clock domain. The block is pulled, not pushed:
``stb`` asks for one output sample (one per DAC sample), ``take`` says when an input sample was consumed (the
feeding FIFO advances on it); ``i_in``/``q_in`` must be the next input whenever ``take`` can fire. Fixed latency.

Passband: the halfband keeps |f| < 0.4 fin (image > 50 dB down); the CIC's droop at 0.4 fin is model_droop_db.
Gain is unity for a full-scale input (model_gain) with the output clipped to ``out_bits``.
"""
import math

import numpy as np
from scipy import signal

from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.fifo import SyncFIFO
from amaranth.lib.wiring import In, Out

CIC_ORDER = 4
HB_TAPS = 15


def halfband_taps(n=HB_TAPS, scale=1 << 14):
    """Integer halfband taps (centre = scale/2, even offsets exactly 0), windowed-sinc design."""
    h = signal.firwin(n, 0.5, window=("kaiser", 5.0))
    c = n // 2
    h[c + 2::2] = 0; h[c - 2::-2] = 0
    odd = h[c + 1::2].sum() * 2
    h = h * (0.5 / odd); h[c] = 0.5     # both phases gain 1: centre tap exactly 1/2, odd taps sum to 1/2
    return [int(round(v * scale)) for v in h]


class Halfband2(wiring.Component):
    """Interpolate by 2 with a symmetric halfband FIR: even outputs are the delayed input, odd ones the 4-multiplier sum."""

    def __init__(self, in_bits=16):
        self.in_bits = in_bits
        self.taps = halfband_taps()
        super().__init__({
            "i_in": In(signed(in_bits)), "q_in": In(signed(in_bits)), "take": Out(1),
            "stb": In(1), "i": Out(signed(in_bits)), "q": Out(signed(in_bits)), "stb_out": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        n = len(self.taps); c = n // 2; ib = self.in_bits
        odd = [(k, self.taps[c + k]) for k in range(1, c + 1, 2)]      # (offset, tap) for the odd phase
        depth = c + 1                                                     # samples kept: x[0] .. x[c]  (c even)
        xi = [Signal(signed(ib), name=f"xi{k}") for k in range(depth + 1)]
        xq = [Signal(signed(ib), name=f"xq{k}") for k in range(depth + 1)]
        phase = Signal()                                                  # 0: even output (needs a new input), 1: odd
        m.d.comb += self.take.eq(self.stb & ~phase)
        with m.If(self.stb):
            m.d.sync += phase.eq(~phase)
        with m.If(self.take):
            m.d.sync += [xi[0].eq(self.i_in), xq[0].eq(self.q_in)]
            for k in range(depth):
                m.d.sync += [xi[k + 1].eq(xi[k]), xq[k + 1].eq(xq[k])]
        # odd phase output sits between x[c/2] and x[c/2+1] (centre offset c on the 2x grid = c/2 on the input grid)
        h = c // 2
        pw = ib + 1 + 16
        sum_i = Signal(signed(pw + 3)); sum_q = Signal(signed(pw + 3))
        terms_i = []; terms_q = []
        for k, t in odd:
            a = h + (k + 1) // 2; b = h - (k - 1) // 2          # the two input samples at offsets +-k from the odd point
            terms_i.append((xi[a] + xi[b]) * C(t, signed(16)))
            terms_q.append((xq[a] + xq[b]) * C(t, signed(16)))
        v1 = Signal(); ph1 = Signal()
        m.d.sync += [v1.eq(self.stb), ph1.eq(phase), sum_i.eq(sum(terms_i)), sum_q.eq(sum(terms_q))]
        even_i = Signal(signed(ib)); even_q = Signal(signed(ib))
        m.d.sync += [even_i.eq(xi[h]), even_q.eq(xq[h])]                # the delayed input, one register later
        # even phase: centre tap scale/2 on a zero-stuffed stream = x * 1.0 after the output-rate gain of 2
        m.d.sync += self.stb_out.eq(v1)
        with m.If(ph1):
            m.d.sync += [self.i.eq(_sat(sum_i >> 13, ib)), self.q.eq(_sat(sum_q >> 13, ib))]   # taps are /2^14; x2 gain
        with m.Else():
            m.d.sync += [self.i.eq(even_i), self.q.eq(even_q)]
        return m


def _sat(v, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return Mux(v > hi, C(hi, signed(bits)), Mux(v < lo, C(lo, signed(bits)), v[:bits].as_signed()))


class CicInterp(wiring.Component):
    """CIC interpolator, order 4, ratio R: combs at the input rate, integrators at the output rate (zero-stuffed)."""

    def __init__(self, ratio, in_bits=16, out_bits=12):
        assert ratio >= 1
        self.ratio = ratio; self.in_bits = in_bits; self.out_bits = out_bits
        super().__init__({
            "i_in": In(signed(in_bits)), "q_in": In(signed(in_bits)), "take": Out(1),
            "stb": In(1), "i": Out(signed(out_bits)), "q": Out(signed(out_bits)), "stb_out": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        R, N, ib = self.ratio, CIC_ORDER, self.in_bits
        growth = math.ceil((N - 1) * math.log2(R)) if R > 1 else 0   # zero-stuffed interpolator gain R^(N-1)
        w = ib + growth + N + 1
        cnt = Signal(range(max(R, 2)))
        m.d.comb += self.take.eq(self.stb & (cnt == 0))
        with m.If(self.stb):
            m.d.sync += cnt.eq(Mux(cnt == R - 1, 0, cnt + 1))
        # combs run once per input sample
        x_i = Signal(signed(w)); x_q = Signal(signed(w)); x_v = Signal()
        m.d.sync += x_v.eq(self.take)
        with m.If(self.take):
            m.d.sync += [x_i.eq(self.i_in), x_q.eq(self.q_in)]
        c_i, c_q, c_v = x_i, x_q, x_v
        for n in range(N):
            d_i = Signal(signed(w), name=f"comb_di{n}"); d_q = Signal(signed(w), name=f"comb_dq{n}")
            y_i = Signal(signed(w), name=f"comb_i{n}"); y_q = Signal(signed(w), name=f"comb_q{n}"); y_v = Signal(name=f"comb_v{n}")
            m.d.sync += y_v.eq(c_v)
            with m.If(c_v):
                m.d.sync += [d_i.eq(c_i), d_q.eq(c_q), y_i.eq(c_i - d_i), y_q.eq(c_q - d_q)]
            c_i, c_q, c_v = y_i, y_q, y_v
        # zero-stuff: the comb output enters the first integrator once, zeros for the other R-1 output ticks
        st = Signal(N + 2)                                   # output ticks delayed to line up with the comb pipeline
        m.d.sync += st.eq(Cat(self.stb, st[:-1]))
        tick = st[N]                                         # the output tick that matches comb_v of its own input
        ints_i = [Signal(signed(w), name=f"int_i{n}") for n in range(N)]
        ints_q = [Signal(signed(w), name=f"int_q{n}") for n in range(N)]
        in_i = Mux(c_v, c_i, 0); in_q = Mux(c_v, c_q, 0)
        with m.If(tick):
            p_i, p_q = in_i, in_q
            for si, sq in zip(ints_i, ints_q):
                m.d.sync += [si.eq(si + p_i), sq.eq(sq + p_q)]
                p_i, p_q = si, sq
        shift = growth + (ib - self.out_bits)
        m.d.sync += self.stb_out.eq(st[N + 1])
        with m.If(st[N + 1]):
            m.d.sync += [self.i.eq(_sat(ints_i[-1] >> shift, self.out_bits)), self.q.eq(_sat(ints_q[-1] >> shift, self.out_bits))]
        return m


class Interp(wiring.Component):
    """halfband x2 (optional) then CIC xR. ratio = 2R (halfband) or R."""

    def __init__(self, ratio, halfband=True, in_bits=16, out_bits=12):
        if halfband:
            assert ratio % 2 == 0 and ratio >= 2
        self.ratio = ratio; self.halfband = halfband; self.in_bits = in_bits; self.out_bits = out_bits
        super().__init__({
            "i_in": In(signed(in_bits)), "q_in": In(signed(in_bits)), "take": Out(1),
            "stb": In(1), "i": Out(signed(out_bits)), "q": Out(signed(out_bits)), "stb_out": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        R = self.ratio // 2 if self.halfband else self.ratio
        m.submodules.cic = cic = CicInterp(R, self.in_bits, self.out_bits)
        m.d.comb += [cic.stb.eq(self.stb), self.i.eq(cic.i), self.q.eq(cic.q), self.stb_out.eq(cic.stb_out)]
        if self.halfband:
            # The halfband is pulled ahead of the CIC through a 4-deep FIFO: pull while the FIFO plus the pulls
            # still in flight (2-clock latency) leave room, so the CIC always finds its next sample ready, even at
            # ratio 2 where it takes one every clock. The first CIC takes after reset read zeros (FIFO empty).
            m.submodules.hb = hb = Halfband2(self.in_bits)
            m.submodules.fifo = fifo = SyncFIFO(width=2 * self.in_bits, depth=4)
            inflight = Signal(2)
            m.d.comb += [hb.i_in.eq(self.i_in), hb.q_in.eq(self.q_in), self.take.eq(hb.take)]
            m.d.comb += hb.stb.eq((fifo.level + inflight[0] + inflight[1]) < 4)
            m.d.sync += inflight.eq(Cat(hb.stb, inflight[0]))
            m.d.comb += [fifo.w_data.eq(Cat(hb.i, hb.q)), fifo.w_en.eq(hb.stb_out),
                         fifo.r_en.eq(cic.take), cic.i_in.eq(fifo.r_data[:self.in_bits].as_signed()),
                         cic.q_in.eq(fifo.r_data[self.in_bits:].as_signed())]
        else:
            m.d.comb += [cic.i_in.eq(self.i_in), cic.q_in.eq(self.q_in), self.take.eq(cic.take)]
        return m


def model_gain(ratio, halfband=True, in_bits=16, out_bits=12):
    """Amplitude gain for an in-band tone, output LSBs per input LSB (for tests)."""
    R = ratio // 2 if halfband else ratio
    growth = math.ceil((CIC_ORDER - 1) * math.log2(R)) if R > 1 else 0
    return (R ** (CIC_ORDER - 1)) / (1 << (growth + in_bits - out_bits))


def model_droop_db(ratio, f_rel, halfband=True):
    """CIC passband droop at f_rel (fraction of the final input rate) for an order-4 interpolator by R."""
    R = ratio // 2 if halfband else ratio
    x = f_rel / (2 if halfband else 1)       # fraction of the CIC input rate
    if x == 0: return 0.0
    h = (np.sin(np.pi * x) / (R * np.sin(np.pi * x / R))) ** CIC_ORDER
    return 20 * np.log10(abs(h))
