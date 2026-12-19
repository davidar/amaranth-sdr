"""Runtime-tunable digital down-converter: 60 MS/s wideband in, one channel out at any centre and one of 16 rates.

    NCO (32-bit phase accumulator, quarter-wave table) -> complex mix -> CIC (order 5, decimate by R/2, R/2 chosen
    at run time) -> serial symmetric FIR (47 taps, decimate by 2, per-ratio droop compensation and gain trim) -> sc16

Push interface as `ddc.Ddc`: `i_in`/`q_in`/`stb_in` (a strobe at most every second clock), `i`/`q`/`stb` out. One clock
domain (`sync`). Run-time controls (quasi-static, any clock):

    inc    32-bit phase increment: the input component at  f = inc / 2^32 * fs  (inc signed, two's complement) comes
           out at DC, i.e. the output is  x(n) * exp(-j 2 pi inc n / 2^32).  Applied from the next input sample on;
           the phase is continuous across a change.
    ratio  index into RATIOS (4 bits). Output rate fs / RATIOS[ratio]. A change clears the CIC and mutes the first
           MUTE outputs (the FIR still holds samples of the old rate), so no sample of a mixed rate is ever emitted.
    gain   0..7: output x 2^gain (saturating). gain 0 = unity: a full-scale 12-bit complex tone at the tuned centre
           (amplitude 2047 on each rail) comes out at amplitude 2047 * 16 (the raw ADC's sc16 scale, value << 4).

Status outputs: `ratio_active` (the ratio index the samples now coming out belong to), `inc_active` (the increment in
use), `epoch` (one-clock strobe whenever ratio or increment changed; a stream framer can close its chunk on it),
`muted` (high while the outputs after a ratio change are being suppressed).

Rates (fs = 60 MS/s): RATIOS = 8 10 12 16 20 24 30 32 40 48 60 64 80 100 120 240 ->
7.5 6 5 3.75 3 2.5 2 1.875 1.5 1.25 1 0.9375 0.75 0.6 0.5 0.25 MS/s. rtl_tcp clients' usual asks round to the nearest
(2.048 -> 2.0, 2.4 -> 2.5, 3.2 -> 3.0, 1.024 -> 1.0, 0.25 -> 0.25). Every R is even so the CIC ratio R/2 is an integer;
R = 8 is the floor because the FIR needs 12 clocks per output and gets 2R (at a strobe every second clock).

Gain per R: the CIC's gain (R/2)^5 is removed by a right shift s(R) = ceil(5 log2(R/2)) (CIC_SHIFT), leaving
g(R) = (R/2)^5 / 2^s in (0.5, 1] (exactly 1 for R = 8, 16, 32, 64); the FIR coefficients of that ratio carry 1/g(R), so
the passband gain is the same for every R (gain flatness < 0.01 dB in the model, test_gain_flat_across_ratios).

Droop compensation: one coefficient set per ratio (16 sets x 24 unique taps, 18-bit, in one RAMB18), each a weighted
least-squares fit of 1/H_cic(f) over |f| <= 0.4 fout with stopband from 0.6 fout. Measured on the quantised taps
(model_response): passband ripple at <= 80% of the output Nyquist  <= 0.03 dB for every R; FIR+CIC stopband (what aliases
onto 0..0.4 fout in the final decimation by 2) <= -85 dB; CIC alias bands folding onto |f| <= 0.4 fout <= -60 dB
(worst at R = 8, order 5). The outer 20% of the output band (0.4..0.5 fout) is the transition band: aliases there
are attenuated less. A single shared set was the alternative: it costs a gain multiplier per rail and leaves 0.18 dB of
droop at R = 8 (the set fitted to R = 240); per-ratio sets cost the same RAMB18 and are exact.

NCO: 12-bit phase into a 1024-entry quarter-wave table of 16-bit magnitudes (half-LSB phase offset, so the quadrant
mirror is a bit inversion), 17-bit signed sin/cos: phase-truncation spurs <= -72 dBc, amplitude 65535/65536.

Latency: an input sample reaches the output about 2R + 30 clocks after the last input of its output's window.
`model()` is bit-exact (test_bit_exact).

Yosys 0.72 `synth_xilinx -family xc7` (out of context): 2,618 LUT (1,481 of them LUT2: the 54-bit CIC adders) + 52
RAM64M (the FIR sample RAM, 64 x 38 bits read on four ports) / 2,353 FF (CIC integrators and combs 1,620) / 8 DSP48E1
(4 mixer, 4 FIR) / 2 RAMB18 (NCO table, coefficient sets) / 596 CARRY4. Estimates; LUT +-30%, DSP and RAMB18 should
hold. The combs are not pruned (Hogenauer) and the sample RAM could be two BRAMs: both are cheap savings if needed.
"""
import math

import numpy as np

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

FS = 60e6
RATIOS = (8, 10, 12, 16, 20, 24, 30, 32, 40, 48, 60, 64, 80, 100, 120, 240)
CIC_ORDER = 5
FIR_TAPS = 47
FIR_HALF = (FIR_TAPS + 1) // 2           # 24 unique taps
FIR_LANES = 2                            # multipliers per rail
COEF_STRIDE = 32                         # coefficient RAM slot per ratio
COEF_BITS = 18
COEF_SCALE_LOG2 = 16                     # 1.0 = 2^16
PHASE_BITS = 12                          # NCO table address (quadrant + 10)
TABLE_BITS = 16                          # quarter-table magnitude
MIX_BITS = 19                            # mixer output: input x 64 (6 extra fractional bits)
MIX_DROP = 10                            # (x * A) >> 10, A = 65535
MUTE = FIR_HALF + CIC_ORDER + 1          # outputs suppressed after a ratio change (FIR holds old samples)
PASS_EDGE, STOP_EDGE = 0.2, 0.3          # FIR design bands, in units of the FIR input rate (= 0.4 / 0.6 of fout)
OUT_SHIFT = COEF_SCALE_LOG2 + 2          # accumulator -> sc16 at gain 0 (mixer x64 -> x16)


def cic_shift(ratio):
    rc = ratio // 2
    return math.ceil(CIC_ORDER * math.log2(rc) - 1e-12)


CIC_SHIFT = tuple(cic_shift(r) for r in RATIOS)
CIC_WIDTH = MIX_BITS + max(CIC_SHIFT)   # integrator width (wrap-around arithmetic)


def quarter_table():
    n = 1 << (PHASE_BITS - 2)
    a = (1 << TABLE_BITS) - 1
    return [int(round(a * math.sin(math.pi / 2 * (k + 0.5) / n))) for k in range(n)]


def cic_mag(f, rc):
    """|H_cic| at f in units of the CIC output rate."""
    f = np.asarray(f, dtype=float)
    x = f / rc
    with np.errstate(all="ignore"):
        h = np.where(np.abs(x) < 1e-15, 1.0, np.sin(np.pi * x * rc) / (rc * np.sin(np.pi * x)))
    return np.abs(h) ** CIC_ORDER


def design_fir(ratio, taps=FIR_TAPS, stop_weight=30.0):
    """Float taps (symmetric) compensating the CIC's droop for this ratio, unity DC gain through CIC + FIR."""
    rc = ratio // 2
    half = (taps + 1) // 2
    f = np.linspace(0, 0.5, 4000)
    pb, sb = f <= PASS_EDGE, f >= STOP_EDGE
    ff = np.concatenate([f[pb], f[sb]])
    d = np.concatenate([1 / cic_mag(f[pb], rc), np.zeros(sb.sum())])
    w = np.concatenate([np.ones(pb.sum()), stop_weight * np.ones(sb.sum())])
    A = np.cos(2 * np.pi * np.outer(ff, np.arange(half)))
    A[:, 1:] *= 2
    sol = np.linalg.lstsq(A * w[:, None], d * w, rcond=None)[0]
    h = np.concatenate([sol[:0:-1], sol])
    return h / h.sum()


def coef_sets():
    """Integer taps per ratio index (the first FIR_HALF of each symmetric set; index FIR_HALF-1 is the centre),
    scaled by 2^COEF_SCALE_LOG2 / g(R)."""
    out = []
    for r, s in zip(RATIOS, CIC_SHIFT):
        g = (r // 2) ** CIC_ORDER / 2 ** s
        h = design_fir(r) / g * (1 << COEF_SCALE_LOG2)
        q = [int(round(v)) for v in h[:FIR_HALF]]
        assert all(abs(v) < 1 << (COEF_BITS - 1) for v in q)
        out.append(q)
    return out


COEFS = coef_sets()


def full_taps(idx):
    h = COEFS[idx]
    return h + h[-2::-1]


def nearest_ratio(rate, fs=FS, max_rate=None):
    """(index, actual rate) of the RATIOS entry nearest to `rate` (not above max_rate)."""
    best = None
    for k, r in enumerate(RATIOS):
        if max_rate and fs / r > max_rate * (1 + 1e-9): continue
        if best is None or abs(fs / r - rate) < abs(fs / RATIOS[best] - rate): best = k
    if best is None: best = len(RATIOS) - 1
    return best, fs / RATIOS[best]


def inc_for(offset_hz, fs=FS):
    """32-bit phase increment that brings the component at offset_hz to DC; and the frequency it really tunes."""
    inc = int(round(offset_hz / fs * (1 << 32))) & 0xFFFFFFFF
    s = inc - (1 << 32) if inc & (1 << 31) else inc
    return inc, s * fs / (1 << 32)


# ---------------------------------------------------------------------------------------------------- numpy model
def nco_mix(i, q, inc, phase0=0):
    """The NCO and mixer, bit-exact: int arrays (MIX_BITS) of the mixed stream. inc may be an array (per sample)."""
    i = np.asarray(i, dtype=np.int64); q = np.asarray(q, dtype=np.int64)
    n = len(i)
    inc = np.broadcast_to(np.asarray(inc, dtype=np.int64) & 0xFFFFFFFF, (n,))
    acc = (phase0 + np.concatenate([[0], np.cumsum(inc[:-1])])) & 0xFFFFFFFF
    p = acc >> (32 - PHASE_BITS)
    quad = p >> (PHASE_BITS - 2)
    a = p & ((1 << (PHASE_BITS - 2)) - 1)
    na = ((1 << (PHASE_BITS - 2)) - 1) - a
    t = np.array(quarter_table(), dtype=np.int64)
    ta, tn = t[a], t[na]
    sin = np.select([quad == 0, quad == 1, quad == 2, quad == 3], [ta, tn, -ta, -tn])
    cos = np.select([quad == 0, quad == 1, quad == 2, quad == 3], [tn, -ta, -tn, ta])
    mi = (i * cos + q * sin) >> MIX_DROP
    mq = (q * cos - i * sin) >> MIX_DROP
    return mi, mq


def cic_fir(mi, mq, idx, gain=0):
    """CIC + FIR + output stage from a zero state, bit-exact: int16 (n, 2) of every output (the gateware emits all
    but the first MUTE of them after a ratio change or reset)."""
    r = RATIOS[idx]; rc = r // 2; s = CIC_SHIFT[idx]
    def cic(x):
        # the gateware's integrators are pipelined (stage n adds stage n-1's previous value): N-1 samples of delay
        y = np.concatenate([np.zeros(CIC_ORDER - 1, dtype=object), np.asarray(x, dtype=object)])[:len(x)]
        # order-N CIC = N cumulative sums, decimate, N first differences (exact in Python ints)
        for _ in range(CIC_ORDER):
            y = np.cumsum(y)
        y = y[rc - 1::rc]
        for _ in range(CIC_ORDER):
            y = np.diff(np.concatenate([[0], y]))
        return np.array([int(v) >> s for v in y], dtype=np.int64)
    ci, cq = cic(mi), cic(mq)
    h = np.array(full_taps(idx), dtype=np.int64)
    def fir(x):
        xp = np.concatenate([np.zeros(FIR_TAPS - 1, dtype=np.int64), x])
        y = np.convolve(xp, h, mode="valid")          # y[k] = sum h[j] x[k-j]
        return y[1::2]                                 # every second CIC output, from the second on
    sh = OUT_SHIFT - gain
    def out(acc):
        v = (acc + (1 << (sh - 1))) >> sh
        return np.clip(v, -32768, 32767)
    oi, oq = out(fir(ci)), out(fir(cq))
    return np.stack([oi, oq], axis=1).astype(np.int16)


def model(i, q, inc, idx, gain=0, phase0=0):
    """The whole block from reset, bit-exact: int16 (n, 2) of every output the gateware emits (first MUTE dropped)."""
    mi, mq = nco_mix(i, q, inc, phase0)
    return cic_fir(mi, mq, idx, gain)[MUTE:]


def model_response(idx, f):
    """Float magnitude of the quantised CIC + FIR at f (units of the output rate), relative to DC."""
    r = RATIOS[idx]; rc = r // 2
    h = np.array(full_taps(idx), dtype=float)
    ff = np.asarray(f, dtype=float) / 2               # FIR input rate = 2 x output rate
    H = np.abs(np.exp(-2j * np.pi * np.outer(ff, np.arange(len(h)))) @ h)
    tot = H * cic_mag(ff, rc)
    return tot / (h.sum() * cic_mag(0, rc))


def model_droop_db(idx, f_rel=0.4):
    """Worst passband deviation (dB) of CIC + FIR over |f| <= f_rel of the output rate."""
    f = np.linspace(0, f_rel, 400)
    return float(np.max(np.abs(20 * np.log10(model_response(idx, f)))))


# ---------------------------------------------------------------------------------------------------- gateware
def _sat(v, bits):
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return Mux(v > hi, C(hi, signed(bits)), Mux(v < lo, C(lo, signed(bits)), v[:bits].as_signed()))


class TunableDdc(wiring.Component):
    def __init__(self, in_bits=12):
        assert in_bits <= 12, "the mixer's 19-bit output assumes at most 12-bit input"
        self.in_bits = in_bits
        super().__init__({
            "i_in": In(signed(in_bits)), "q_in": In(signed(in_bits)), "stb_in": In(1),
            "inc": In(32), "ratio": In(4), "gain": In(3),
            "i": Out(signed(16)), "q": Out(signed(16)), "stb": Out(1),
            "ratio_active": Out(4), "inc_active": Out(32), "epoch": Out(1), "muted": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        ib = self.in_bits
        QB = PHASE_BITS - 2

        # ---- NCO: phase accumulator, quarter table (two read ports of one RAMB18)
        m.submodules.tab = tab = memory.Memory(shape=TABLE_BITS, depth=1 << QB, init=quarter_table())
        ra = tab.read_port(domain="sync"); rb = tab.read_port(domain="sync")
        acc = Signal(32); inc_r = Signal(32)
        m.d.comb += self.inc_active.eq(inc_r)
        inc_chg = Signal()
        m.d.comb += inc_chg.eq(self.inc != inc_r)
        with m.If(inc_chg):
            m.d.sync += inc_r.eq(self.inc)
        # stage 0: address (registered inside the read ports) + input
        p = acc[32 - PHASE_BITS:]
        quad = p[QB:]
        a = p[:QB]
        m.d.comb += [ra.addr.eq(a), rb.addr.eq(~a), ra.en.eq(self.stb_in), rb.en.eq(self.stb_in)]
        i0 = Signal(signed(ib)); q0 = Signal(signed(ib)); quad0 = Signal(2); v0 = Signal()
        m.d.sync += v0.eq(self.stb_in)
        with m.If(self.stb_in):
            m.d.sync += [acc.eq(acc + inc_r), i0.eq(self.i_in), q0.eq(self.q_in), quad0.eq(quad)]
        # stage 1: table data valid -> signed sin/cos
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
        # stage 2: four products; stage 3: sums; stage 4: drop to MIX_BITS
        pw = ib + sw
        p_ic = Signal(signed(pw)); p_qs = Signal(signed(pw)); p_qc = Signal(signed(pw)); p_is = Signal(signed(pw)); v2 = Signal()
        m.d.sync += [v2.eq(v1), p_ic.eq(i1 * cos1), p_qs.eq(q1 * sin1), p_qc.eq(q1 * cos1), p_is.eq(i1 * sin1)]
        s_i = Signal(signed(pw + 1)); s_q = Signal(signed(pw + 1)); v3 = Signal()
        m.d.sync += [v3.eq(v2), s_i.eq(p_ic + p_qs), s_q.eq(p_qc - p_is)]
        mi = Signal(signed(MIX_BITS)); mq = Signal(signed(MIX_BITS)); v4 = Signal()
        m.d.sync += [v4.eq(v3), mi.eq(s_i >> MIX_DROP), mq.eq(s_q >> MIX_DROP)]

        # ---- ratio control: a change clears the CIC and mutes the FIR's first outputs
        cur = Signal(4); clear = Signal()
        m.d.comb += self.ratio_active.eq(cur)
        m.d.comb += clear.eq(self.ratio != cur)
        with m.If(clear):
            m.d.sync += cur.eq(self.ratio)
        m.d.sync += self.epoch.eq(clear | inc_chg)

        # ---- CIC integrators (input rate), decimation counter (runtime R/2)
        W = CIC_WIDTH
        ints_i = [Signal(signed(W), name=f"int_i{n}") for n in range(CIC_ORDER)]
        ints_q = [Signal(signed(W), name=f"int_q{n}") for n in range(CIC_ORDER)]
        rc_m1 = Array(C(r // 2 - 1, 8) for r in RATIOS)[cur]
        cnt = Signal(8); dec = Signal()
        m.d.sync += dec.eq(0)
        with m.If(clear):
            m.d.sync += [s.eq(0) for s in ints_i + ints_q] + [cnt.eq(0)]
        with m.Elif(v4):
            prev_i, prev_q = mi, mq
            for si, sq in zip(ints_i, ints_q):
                m.d.sync += [si.eq(si + prev_i), sq.eq(sq + prev_q)]
                prev_i, prev_q = si, sq
            with m.If(cnt == rc_m1):
                m.d.sync += [cnt.eq(0), dec.eq(1)]
            with m.Else():
                m.d.sync += cnt.eq(cnt + 1)
        # dec fires the clock after the integrators took the window's last sample: the last integrator now holds it
        # ---- combs (one pipeline stage each, once per R/2 inputs)
        x_i, x_q, x_v = ints_i[-1], ints_q[-1], dec
        for n in range(CIC_ORDER):
            d_i = Signal(signed(W), name=f"comb_di{n}"); d_q = Signal(signed(W), name=f"comb_dq{n}")
            y_i = Signal(signed(W), name=f"comb_i{n}"); y_q = Signal(signed(W), name=f"comb_q{n}")
            y_v = Signal(name=f"comb_v{n}")
            m.d.sync += y_v.eq(x_v & ~clear)
            with m.If(clear):
                m.d.sync += [d_i.eq(0), d_q.eq(0)]
            with m.Elif(x_v):
                m.d.sync += [d_i.eq(x_i), d_q.eq(x_q), y_i.eq(x_i - d_i), y_q.eq(x_q - d_q)]
            x_i, x_q, x_v = y_i, y_q, y_v
        # ---- runtime shift by CIC_SHIFT[cur] (a 16-way mux of slices), registered
        c_i = Signal(signed(MIX_BITS)); c_q = Signal(signed(MIX_BITS)); c_v = Signal()
        m.d.sync += c_v.eq(x_v & ~clear)
        with m.Switch(cur):
            for k, s in enumerate(CIC_SHIFT):
                with m.Case(k):
                    m.d.sync += [c_i.eq(x_i[s:s + MIX_BITS].as_signed()), c_q.eq(x_q[s:s + MIX_BITS].as_signed())]

        # ---- FIR: sample RAM (64 x 2 rails), decimate by 2, FIR_LANES MACs per rail, per-ratio coefficients
        DEPTH = 64; AB = 6
        assert FIR_TAPS <= DEPTH
        m.submodules.xram = xram = memory.Memory(shape=2 * MIX_BITS, depth=DEPTH, init=[])
        wr = xram.write_port()
        wptr = Signal(AB); phase = Signal(); newest = Signal(AB)
        K = (FIR_HALF + FIR_LANES - 1) // FIR_LANES          # cycles per output
        k = Signal(range(K + 1)); run = Signal()
        m.d.comb += [wr.addr.eq(wptr), wr.data.eq(Cat(c_i, c_q)), wr.en.eq(c_v)]
        with m.If(clear):
            m.d.sync += [phase.eq(0), run.eq(0)]
        with m.Elif(c_v):
            m.d.sync += [wptr.eq(wptr + 1), phase.eq(~phase)]
            with m.If(phase):
                m.d.sync += [newest.eq(wptr), k.eq(0), run.eq(1)]
        with m.If(run & ~(c_v & phase) & ~clear):
            m.d.sync += k.eq(k + 1)
            with m.If(k == K - 1):
                m.d.sync += run.eq(0)
        m.submodules.cram = cram = memory.Memory(shape=signed(COEF_BITS), depth=len(RATIOS) * COEF_STRIDE,
                                                 init=[c for s in COEFS for c in s + [0] * (COEF_STRIDE - len(s))])
        odd = FIR_TAPS % 2 == 1
        lanes = []
        for l in range(FIR_LANES):
            rp_a = xram.read_port(domain="sync"); rp_b = xram.read_port(domain="sync"); rp_c = cram.read_port(domain="sync")
            j = Signal(range(K * FIR_LANES + 1), name=f"j{l}")
            m.d.comb += j.eq(k * FIR_LANES + l)
            m.d.comb += [rp_a.addr.eq(newest - j), rp_b.addr.eq(newest - (FIR_TAPS - 1) + j),
                         rp_c.addr.eq(Cat(j[:5], cur)), rp_a.en.eq(1), rp_b.en.eq(1), rp_c.en.eq(1)]
            # stage 1: RAM data valid
            va = Signal(name=f"va{l}"); fa = Signal(name=f"fa{l}"); la = Signal(name=f"la{l}"); ca = Signal(name=f"ca{l}")
            use = run & (j < FIR_HALF)
            m.d.sync += [va.eq(use), fa.eq(run & (k == 0)), la.eq(run & (k == K - 1)),
                         ca.eq(run & (j == FIR_HALF - 1) & odd)]
            # stage 2: register data, coefficient
            vb = Signal(name=f"vb{l}"); fb = Signal(name=f"fb{l}"); lb = Signal(name=f"lb{l}"); cb = Signal(name=f"cb{l}")
            ai = Signal(signed(MIX_BITS), name=f"ai{l}"); aq = Signal(signed(MIX_BITS), name=f"aq{l}")
            bi = Signal(signed(MIX_BITS), name=f"bi{l}"); bq = Signal(signed(MIX_BITS), name=f"bq{l}")
            co = Signal(signed(COEF_BITS), name=f"co{l}")
            m.d.sync += [vb.eq(va), fb.eq(fa), lb.eq(la), cb.eq(ca), co.eq(rp_c.data),
                         ai.eq(rp_a.data[:MIX_BITS]), aq.eq(rp_a.data[MIX_BITS:]),
                         bi.eq(rp_b.data[:MIX_BITS]), bq.eq(rp_b.data[MIX_BITS:])]
            # stage 3: pre-add (zero for the padding pairs)
            vc = Signal(name=f"vc{l}"); fc = Signal(name=f"fc{l}"); lc = Signal(name=f"lc{l}")
            si_ = Signal(signed(MIX_BITS + 1), name=f"pre_i{l}"); sq_ = Signal(signed(MIX_BITS + 1), name=f"pre_q{l}")
            cc = Signal(signed(COEF_BITS), name=f"cc{l}")
            m.d.sync += [vc.eq(vb), fc.eq(fb), lc.eq(lb), cc.eq(co),
                         si_.eq(Mux(vb, Mux(cb, ai, ai + bi), 0)), sq_.eq(Mux(vb, Mux(cb, aq, aq + bq), 0))]
            # stage 4: multiply
            fd = Signal(name=f"fd{l}"); ld = Signal(name=f"ld{l}")
            pi_ = Signal(signed(MIX_BITS + 1 + COEF_BITS), name=f"prod_i{l}")
            pq_ = Signal(signed(MIX_BITS + 1 + COEF_BITS), name=f"prod_q{l}")
            m.d.sync += [fd.eq(fc), ld.eq(lc), pi_.eq(si_ * cc), pq_.eq(sq_ * cc)]
            # stage 5: accumulate
            AW = MIX_BITS + 1 + COEF_BITS + 5
            acc_i = Signal(signed(AW), name=f"acc_i{l}"); acc_q = Signal(signed(AW), name=f"acc_q{l}")
            de = Signal(name=f"done{l}")
            m.d.sync += [acc_i.eq(Mux(fd, pi_, acc_i + pi_)), acc_q.eq(Mux(fd, pq_, acc_q + pq_)), de.eq(ld)]
            lanes.append((acc_i, acc_q, de))
        # stage 6: sum the lanes; stage 7: round, shift by gain, saturate, mute
        SW = len(lanes[0][0]) + FIR_LANES
        t_i = Signal(signed(SW)); t_q = Signal(signed(SW)); t_v = Signal()
        m.d.sync += [t_i.eq(sum(x[0] for x in lanes)), t_q.eq(sum(x[1] for x in lanes)), t_v.eq(lanes[0][2])]
        mute = Signal(range(MUTE + 1), init=MUTE)
        m.d.comb += self.muted.eq(mute != 0)
        g = Signal(3)
        m.d.sync += g.eq(self.gain)
        o_i = Signal(signed(16)); o_q = Signal(signed(16))
        with m.Switch(g):
            for gv in range(8):
                sh = OUT_SHIFT - gv
                with m.Case(gv):
                    m.d.comb += [o_i.eq(_sat((t_i + (1 << (sh - 1))) >> sh, 16)),
                                 o_q.eq(_sat((t_q + (1 << (sh - 1))) >> sh, 16))]
        # a run already in the lanes when the ratio changed finishes within KILL clocks: not counted, not emitted
        KILL = 8
        kill = Signal(range(KILL + 1))
        m.d.sync += self.stb.eq(0)
        with m.If(clear):
            m.d.sync += [mute.eq(MUTE), kill.eq(KILL)]
        with m.Elif(kill != 0):
            m.d.sync += kill.eq(kill - 1)
        with m.Elif(t_v):
            with m.If(mute != 0):
                m.d.sync += mute.eq(mute - 1)
            with m.Else():
                m.d.sync += [self.stb.eq(1), self.i.eq(o_i), self.q.eq(o_q)]
        return m
