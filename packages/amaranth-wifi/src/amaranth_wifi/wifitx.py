r"""WifiTx: the 802.11a/g (non-HT, 20 MHz, all eight legacy rates) OFDM transmitter of the access point.

    arm (rate, LENGTH, mode, T)        byte stream / ACK RA / TSF
            |                                 |
    stage A: SIGNAL bits | SERVICE+PSDU+FCS+tail+pad -> scrambler -> K=7 encoder -> puncture -> interleaver bank (x2)
    stage B: bins 0..63 in natural order: data (Gray PAM x K_MOD), pilots (polarity p_n), zeros  -> Fft(64) as an IFFT
    stage C: 64 time samples -> symbol RAM bank (x4, unscaled)
    generator: STF (ROM, 160) LTF (ROM, 160) then per symbol CP + 64 (RAM) -> x scale -> 8-deep sample FIFO (20 MS/s)
    Interp3: x3 third-band interpolator (pulled every third 60 MS/s strobe) -> NCO (optional) -> 12-bit I/Q, tx_active

`txmodel.py` is the reference. `golden_s20` / `golden_s60` below are the bit-exact integer models of the gateware;
they take their bits from txmodel's own functions (scramble_data, encode_data, signal_coded), so stage A is checked
against txmodel bit for bit, and their samples are within 1 LSB of round(txmodel.ofdm_frame x gain) (test_wifitx).

Fixed point:
  constellation unit U = 2^13 (BPSK +-8192, QPSK +-5793, 16-QAM {1,3}/sqrt10, 64-QAM {1,3,5,7}/sqrt42, STF
  sqrt(13/6)(+-1+-j)); Fft(64, width 16), unnormalised, output 22 bits (per-axis RMS sqrt(26) U = 41771).
  DAC level: y20 = sat14((v x scale + 2^19) >> 20); reset scale = SCALE_DEFAULT = 12852 -> per-axis RMS 512 codes
  (txmodel's recommendation: 12 dB back-off of 12 bits). Interpolator taps round(INTERP_H x 2^16), output
  saturated to 12 bits; the NCO (amaranth_dsp NcoMix, drop 16, rounded, saturated) is bypassed unless enabled.

Timing: one sync domain with a 60 MS/s strobe `stb` never closer than `period` clocks (e.g. 120 MHz, period 2;
period 1 = a 60 MHz clock with stb always high, the worst case for throughput, which the tests run).
The frame starts in the clock where stb comes with now == T (timed) or at the first strobe once the sample FIFO
holds a sample (immediate). Counted in strobes from that strobe, tx_active rises with output WifiTx.lat_first = 3K
(the interpolator's first emission; its pre-ringing a_0 x[0] is 1.4e-4 x[0]) and sample x[0] itself is output
WifiTx.lat_x0 = 3 (K + 11); each output appears OUT_LAT clocks after its strobe (WIFI_NOTES "Transmitter gateware",
Latency). Stages A-C run ahead of the generator during the 16 us preamble, which comes
from a ROM, so nothing has to be prepared before the start strobe.

Implemented from IEEE Std 802.11-2024.
"""
import math

import numpy as np
from amaranth import *
from amaranth.hdl import ResetInserter
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from amaranth_dsp.fft import Fft, fft_golden
from amaranth_dsp.nco import NcoMix, ncomix_golden

from . import txmodel as tm

# ------------------------------------------------------------------ constants
RATES = (6, 9, 12, 18, 24, 36, 48, 54)            # rate index 0..7
U = 1 << 13                                       # constellation unit
FFT_W = 16
FFT_OW = FFT_W + 6
S20_W = 14                                        # 20 MS/s samples: DAC codes with one bit of headroom over 12 (+ sign)
OUT_W = 12
SCALE_SHIFT = 20
SCALE_DEFAULT = int(round(512 / (math.sqrt(26) * U) * (1 << SCALE_SHIFT)))   # 12852
INTERP_SHIFT = 16
INTERP_HI = np.round(tm.INTERP_H * (1 << INTERP_SHIFT)).astype(np.int64)      # 67 taps, centre 65536
assert INTERP_HI[33] == 1 << INTERP_SHIFT and all(INTERP_HI[3 * j] == 0 for j in range(23) if j != 11)
A1 = [int(INTERP_HI[3 * j + 1]) for j in range(22)]     # phase-1 taps a_j; phase 2 = a_{21-j}
assert all(int(INTERP_HI[3 * j + 2]) == A1[21 - j] for j in range(22))
MIN_LEAD = 8                                      # arming window: T - now (mod 2^24) in [MIN_LEAD, 2^23)
FIFO_DEPTH = 8
OUT_LAT = 6                                       # clocks from a strobe to its output on o_i/o_q (interp register + NCO/bypass 5)
NCO_DROP = 16
NCO_LAT = 5                                       # NcoMix: input strobe -> output strobe, clocks (measured; the bypass matches it)

ST_SENT, ST_LATE, ST_CANCELLED, ST_UNDERRUN, ST_REFUSED = range(5)
STATUS = ["sent", "late", "cancelled", "underrun", "refused"]

ACK_LEN = 14
# DATA symbol (0-based) holding PSDU bit 8*24 (the first Timestamp bit), as air time from the frame start in us:
# 20 + 4 floor((16 + 192) / N_DBPS)  (802.11-2020 11.1.3.1: the timestamp is the TSF when that symbol leaves)
TSF_SYM_US = [20 + 4 * ((16 + 8 * 24) // tm.rate_info(r)[4]) for r in RATES]


def rate_params(ri):
    bits, nbpsc, cr, ncbps, ndbps = tm.rate_info(RATES[ri])
    return bits, nbpsc, cr, ndbps


def pam_levels(nbpsc):
    """Quantised per-axis levels indexed by the Gray bit group (first bit = MSB), as txmodel._PAM_LUT x K_MOD x U."""
    if nbpsc == 1:
        return [-U, U]
    h = nbpsc // 2
    return [int(round(v * tm.K_MOD[nbpsc] * U)) for v in tm._PAM_LUT[h]]


# bins 0..63 (natural IFFT order): (kind, value) kind 0 zero, 1 pilot (base sign), 2 data (index in M(k) order)
def _bin_table():
    dk = {int(k): i for i, k in enumerate(tm.DATA_K)}
    pk = {int(k): int(b) for k, b in zip(tm.PILOT_K, tm.PILOT_BASE)}
    out = []
    for n in range(64):
        k = n if n < 32 else n - 64
        if k in dk:
            out.append((2, dk[k]))
        elif k in pk:
            out.append((1, 1 if pk[k] < 0 else 0))
        else:
            out.append((0, 0))
    return out


BINS = _bin_table()


def ifft_int(X64):
    """Unnormalised integer IFFT as the gateware does it: swap(Fft(swap(X))). X64: 64 (re, im) ints, natural order."""
    y = fft_golden([(int(q), int(i)) for i, q in X64], FFT_W)
    return [(q, i) for i, q in y]


def _spec53_to_bins(F53_int):
    X = [(0, 0)] * 64
    for idx, k in enumerate(range(-26, 27)):
        X[k % 64] = F53_int[idx]
    return X


def preamble_rom():
    """STF one period (16) then LTF one period (64), unscaled IFFT outputs."""
    stf = [(int(round(v.real * U)), int(round(v.imag * U))) for v in tm.STF_FREQ]
    ltf = [(int(round(v * U)), 0) for v in tm.LTF_FREQ]
    t_s = ifft_int(_spec53_to_bins(stf))
    t_l = ifft_int(_spec53_to_bins(ltf))
    return t_s[:16] + t_l


PRE_ROM = preamble_rom()

# ------------------------------------------------------------------ golden (bit-exact) models


def _sat(v, w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return max(lo, min(hi, v))


def scale_sample(v, scale=SCALE_DEFAULT):
    return tuple(_sat((c * scale + (1 << (SCALE_SHIFT - 1))) >> SCALE_SHIFT, S20_W) for c in v)


def symbol_time(bits_ilv, nbpsc, n):
    """One OFDM symbol: interleaved bits (N_CBPS) -> 64 unscaled time samples. n = pilot polarity index."""
    lv = pam_levels(nbpsc)
    h = max(nbpsc // 2, 1)
    pts = []
    for d in range(48):
        g = [int(b) for b in bits_ilv[d * nbpsc:(d + 1) * nbpsc]]
        if nbpsc == 1:
            pts.append((lv[g[0]], 0))
        else:
            ii = int("".join(map(str, g[:h])), 2)
            qq = int("".join(map(str, g[h:])), 2)
            pts.append((lv[ii], lv[qq]))
    pol = int(tm.PILOT_POLARITY[n % 127])
    X = []
    for kind, v in BINS:
        if kind == 2:
            X.append(pts[v])
        elif kind == 1:
            X.append(((-1 if v else 1) * pol * U, 0))
        else:
            X.append((0, 0))
    return ifft_int(X)


def golden_symbols(psdu, rate, seed):
    """Unscaled time samples per symbol: [SIGNAL, DATA 1..N_SYM], each 64 (re, im)."""
    psdu = bytes(psdu)
    syms = [symbol_time(tm.signal_coded(rate, len(psdu)), 1, 0)]
    _, nbpsc, _, ncbps, _ = tm.rate_info(rate)
    il = tm.encode_data(tm.scramble_data(tm.data_bits(psdu, rate), len(psdu), seed), rate)
    for i in range(len(il) // ncbps):
        syms.append(symbol_time(il[i * ncbps:(i + 1) * ncbps], nbpsc, i + 1))
    return syms


def golden_s20(psdu, rate, seed, scale=SCALE_DEFAULT):
    """The 20 MS/s sample stream of WifiTx as complex ints (400 + 80 N_SYM samples)."""
    raw = [PRE_ROM[i % 16] for i in range(160)] + [PRE_ROM[16 + (i + 32) % 64] for i in range(160)]
    for t64 in golden_symbols(psdu, rate, seed):
        raw += [t64[(i + 48) % 64] for i in range(80)]
    s = [scale_sample(v, scale) for v in raw]
    return np.array([complex(a, b) for a, b in s])


def interp3_golden(x20):
    """Full x3 interpolation of a frame (zeros outside): out[n'] for n' = -33 .. 3N + 32, as ints (complex).
    out[3m + p] = sat12((sum_j h[3j + p] x[m + 11 - j] + 2^15) >> 16)."""
    N = len(x20)
    xi = np.concatenate([np.zeros(22, np.int64), np.real(x20).astype(np.int64), np.zeros(22, np.int64)])
    xq = np.concatenate([np.zeros(22, np.int64), np.imag(x20).astype(np.int64), np.zeros(22, np.int64)])
    out = []
    for m in range(-11, N + 11):
        for p in range(3):
            ai = aq = 0
            for j in range(22):
                h = int(INTERP_HI[3 * j + p])
                if h:
                    ai += h * int(xi[22 + m + 11 - j]) if 0 <= m + 11 - j + 22 < len(xi) else 0
                    aq += h * int(xq[22 + m + 11 - j]) if 0 <= m + 11 - j + 22 < len(xq) else 0
            out.append(complex(_sat((ai + (1 << 15)) >> 16, OUT_W), _sat((aq + (1 << 15)) >> 16, OUT_W)))
    return np.array(out)          # index 0 is n' = -33


def golden_s60(psdu, rate, seed, K, scale=SCALE_DEFAULT, inc=None):
    """60 MS/s output of WifiTx from the first output strobe after the start strobe (index 0), through LAT
    alignment: out60[i] = interp(i - 3 (11 + K)) (pre-ringing included), then the NCO when inc is given."""
    y = interp3_golden(golden_s20(psdu, rate, seed, scale))     # y[0] is n' = -33
    lead = 3 * K                                                # indices before n' = -33
    z = np.concatenate([np.zeros(lead, complex), y])
    if inc is not None:
        re, im = ncomix_golden(np.real(z).astype(np.int64), np.imag(z).astype(np.int64), inc, 0, +1, NCO_DROP,
                               True, OUT_W, True)
        z = re + 1j * im
    return z


def tsf_value(tsf, rate_idx, adj=0):
    return (tsf + TSF_SYM_US[rate_idx] + adj) & ((1 << 64) - 1)


def insert_tsf(mpdu_nofcs, ts):
    b = bytearray(mpdu_nofcs)
    b[24:32] = ts.to_bytes(8, "little")
    return bytes(b)


def free_seed_lfsr(seed):
    """The seed LFSR (x^7 + x^6 + 1, Fibonacci, never 0) advanced one clock."""
    fb = ((seed >> 6) ^ (seed >> 5)) & 1
    return ((seed << 1) | fb) & 0x7F


# ------------------------------------------------------------------ x3 interpolator

def _interp_cycles(period):
    return 3 * period


def _interp_latency(period):
    """Clocks from a pull to the result pushed into the result queue (see Interp3)."""
    return _interp_cycles(period) + 6


def k_pulls(period):
    return -(-(_interp_latency(period) + 1) // _interp_cycles(period))


class Interp3(Elaboratable):
    """x3 third-band interpolator, 20 -> 60 MS/s, pulled. out[3m] = x[m]; out[3m+1] = sum_j a_j x[m+11-j];
    out[3m+2] = sum_j a_{21-j} x[m+11-j] (a_j = h[3j+1]), computed as S = out1 + out2 and D = out1 - out2 with
    11 symmetric products each (pre-added data, (a_j +- a_{21-j}) coefficients), so 22 products per axis per input.

    `start` (with stb) begins a run: that strobe pulls x[0]; then every third strobe pulls. While idle the delay
    line and the result queue are cleared and the outputs are zero. A pull at strobe k emits (registered, one clock
    later) the result of pull k - K at strobes k, k+1, k+2 (K = k_pulls(period)); the result queue absorbs the MAC
    latency whatever the strobe spacing (>= period).
    """

    def __init__(self, period=2, in_w=S20_W):
        self.period, self.in_w = period, in_w
        self.cycles = _interp_cycles(period)
        self.K = k_pulls(period)
        self.stb = Signal(); self.start = Signal(); self.stop_ok = Signal()
        self.x_i = Signal(signed(in_w)); self.x_q = Signal(signed(in_w)); self.x_live = Signal()
        self.pull = Signal()
        self.o_i = Signal(signed(OUT_W)); self.o_q = Signal(signed(OUT_W)); self.o_live = Signal(); self.o_stb = Signal()
        self.active = Signal(); self.busy = Signal()

    def elaborate(self, platform):
        m = Module()
        W, cyc, K = self.in_w, self.cycles, self.K
        NL = 22 + K
        ph = Signal(2)
        live_sr = Signal(NL)
        m.d.comb += self.pull.eq(self.stb & (self.start | (self.active & (ph == 0))))
        with m.If(self.stb & self.start):
            m.d.sync += [self.active.eq(1), ph.eq(1)]
        with m.Elif(self.stb & self.active):
            m.d.sync += ph.eq(Mux(ph == 2, 0, ph + 1))
        # leave the run when nothing live remains anywhere (delay line, queue, emission) and the source is done
        with m.If(self.active & self.pull & ~self.start & self.stop_ok & ~live_sr.any() & ~self.x_live):
            m.d.sync += self.active.eq(0)
        self._live_sr = live_sr

        # delay line
        w = {r: [Signal(signed(W), name=f"w{r}{j}") for j in range(22)] for r in "iq"}
        with m.If(~self.active & ~self.start):
            m.d.sync += [s.eq(0) for r in "iq" for s in w[r]]
            m.d.sync += live_sr.eq(0)
        with m.Elif(self.pull):
            for r, x in (("i", self.x_i), ("q", self.x_q)):
                m.d.sync += w[r][0].eq(x)
                m.d.sync += [w[r][j].eq(w[r][j - 1]) for j in range(1, 22)]
            m.d.sync += live_sr.eq(Cat(self.x_live, live_sr[:-1]))

        # MAC schedule (DecimFir's pattern): products S_j = cs_j (w_j + w_{21-j}), D_j = cd_j (w_j - w_{21-j})
        prods = {"S": [(j, A1[j] + A1[21 - j]) for j in range(11)], "D": [(j, A1[j] - A1[21 - j]) for j in range(11)]}
        lanes = -(-11 // cyc)
        cw = max(abs(c) for v in prods.values() for _, c in v).bit_length() + 1
        run = Signal(cyc + 1)
        m.d.sync += run.eq(Cat(self.pull, run[:-1]))
        cur = Signal(range(cyc))
        for k in range(cyc):
            with m.If(run[k]):
                m.d.comb += cur.eq(k)
        active = Signal()
        m.d.comb += active.eq(run[:cyc].any())
        act = Signal(4); first = Signal(4); last = Signal(4)
        m.d.sync += [act.eq(Cat(active, act[:-1])), first.eq(Cat(run[0], first[:-1])),
                     last.eq(Cat(run[cyc - 1], last[:-1]))]
        # out[3m] = x[m] = w[11] as seen in the run[0] clock, carried by a clock-by-clock delay line to done[1]
        # (run[0] + cyc + 4), so a later pull cannot overwrite it
        x0 = {}
        for r in "iq":
            dl = [Signal(signed(W), name=f"x0{r}_{k}") for k in range(cyc + 4)]
            m.d.sync += dl[0].eq(w[r][11])
            m.d.sync += [dl[k].eq(dl[k - 1]) for k in range(1, cyc + 4)]
            x0[r] = dl[-1]
        PW = W + 1
        accw = PW + cw + 4
        accs = {(r, sd): [] for r in "iq" for sd in "SD"}
        for sd, plist in prods.items():
            for li in range(lanes):
                mine = [plist[li * cyc + k] if li * cyc + k < 11 else None for k in range(cyc)]
                coef = Signal(signed(cw), name=f"c{sd}{li}")
                with m.Switch(cur):
                    for k, p in enumerate(mine):
                        with m.Case(k):
                            m.d.comb += coef.eq(p[1] if p else 0)
                coef_r = Signal(signed(cw), name=f"c{sd}{li}_r"); coef_rr = Signal(signed(cw), name=f"c{sd}{li}_rr")
                m.d.sync += [coef_r.eq(coef), coef_rr.eq(coef_r)]
                for r in "iq":
                    a = Signal(signed(W), name=f"{r}{sd}{li}_a"); b = Signal(signed(W), name=f"{r}{sd}{li}_b")
                    with m.Switch(cur):
                        for k, p in enumerate(mine):
                            with m.Case(k):
                                if p:
                                    m.d.sync += [a.eq(w[r][p[0]]), b.eq(w[r][21 - p[0]])]
                                else:
                                    m.d.sync += [a.eq(0), b.eq(0)]
                    pre = Signal(signed(PW), name=f"{r}{sd}{li}_pre")
                    m.d.sync += pre.eq(a + b if sd == "S" else a - b)
                    prod = Signal(signed(PW + cw), name=f"{r}{sd}{li}_prod")
                    m.d.sync += prod.eq(pre * coef_rr)
                    acc = Signal(signed(accw), name=f"{r}{sd}{li}_acc")
                    with m.If(act[2]):
                        m.d.sync += acc.eq(Mux(first[2], prod, acc + prod))
                    accs[(r, sd)].append(acc)
        done = Signal(3)
        m.d.sync += done.eq(Cat(last[2], done[:-1]))
        lim = 1 << (OUT_W - 1)
        res = {}
        for r in "iq":
            tS = Signal(signed(accw + 2), name=f"{r}_S"); tD = Signal(signed(accw + 2), name=f"{r}_D")
            x0d = x0[r]
            m.d.sync += [tS.eq(sum(accs[(r, "S")])), tD.eq(sum(accs[(r, "D")]))]
            outs = []
            for nm, v in (("1", tS + tD), ("2", tS - tD)):
                rr = Signal(signed(accw + 3), name=f"{r}_r{nm}")
                m.d.comb += rr.eq((v + (1 << INTERP_SHIFT)) >> (INTERP_SHIFT + 1))
                o = Signal(signed(OUT_W), name=f"{r}_o{nm}")
                with m.If(done[1]):
                    m.d.sync += o.eq(Mux(rr >= lim, lim - 1, Mux(rr < -lim, -lim, rr)))
                outs.append(o)
            o0 = Signal(signed(OUT_W), name=f"{r}_o0")
            with m.If(done[1]):
                m.d.sync += o0.eq(Mux(x0d >= lim, lim - 1, Mux(x0d < -lim, -lim, x0d)))
            res[r] = [o0] + outs
        push = done[2]
        assert _interp_latency(self.period) == cyc + 6
        m.d.comb += self.busy.eq(self.active | live_sr.any() | run.any() | act.any() | done.any())

        # result queue: depth 4, primed with K zero entries at every start
        QD = 8
        assert K + 1 <= QD
        q = [[Signal(signed(OUT_W), name=f"q{e}_{r}{p}") for r in "iq" for p in range(3)] for e in range(QD)]
        wp = Signal(3); rp = Signal(3)
        with m.If(self.stb & self.start):
            m.d.sync += [wp.eq(K), rp.eq(1)]
            for e in range(QD):
                m.d.sync += [s.eq(0) for s in q[e]]
        with m.If(~(self.stb & self.start)):
            with m.If(push):
                with m.Switch(wp):
                    for e in range(QD):
                        with m.Case(e):
                            m.d.sync += [q[e][k].eq(v) for k, v in enumerate(res["i"] + res["q"])]
                m.d.sync += wp.eq(wp + 1)
            with m.If(self.pull):
                m.d.sync += rp.eq(rp + 1)
        # emission registers, loaded at each pull from the queue head (slot 0 at start)
        e = [Signal(signed(OUT_W), name=f"e{k}") for k in range(6)]
        e_live = Signal()
        head = Signal(range(QD))
        m.d.comb += head.eq(Mux(self.start, 0, rp))
        with m.If(self.pull):
            with m.Switch(head):
                for ent in range(QD):
                    with m.Case(ent):
                        m.d.sync += [e[k].eq(Mux(self.start, 0, q[ent][k])) for k in range(6)]
            m.d.sync += e_live.eq(Mux(self.start, 0, live_sr[K - 1:K + 21].any()))
        with m.If(~self.active & ~self.start):
            m.d.sync += [s.eq(0) for s in e] + [e_live.eq(0)]
        # output: phase 0 at the pull strobe, then 1, 2 (registered)
        oph = Signal(2)
        with m.If(self.stb):
            with m.If(self.pull):
                m.d.sync += oph.eq(1)
            with m.Elif(oph != 0):
                m.d.sync += oph.eq(Mux(oph == 2, 0, oph + 1))
        sel = Signal(2)
        m.d.comb += sel.eq(Mux(self.pull, 0, oph))
        ni = Signal(signed(OUT_W)); nq = Signal(signed(OUT_W))
        # at the pull strobe phase 0 of the NEW emission is the queue head itself
        hi_ = [Signal(signed(OUT_W), name=f"h{k}") for k in range(6)]
        with m.Switch(head):
            for ent in range(QD):
                with m.Case(ent):
                    m.d.comb += [hi_[k].eq(Mux(self.start, 0, q[ent][k])) for k in range(6)]
        with m.Switch(sel):
            with m.Case(0):
                m.d.comb += [ni.eq(hi_[0]), nq.eq(hi_[3])]
            with m.Case(1):
                m.d.comb += [ni.eq(e[1]), nq.eq(e[4])]
            with m.Default():
                m.d.comb += [ni.eq(e[2]), nq.eq(e[5])]
        nlive = Signal()
        m.d.comb += nlive.eq(Mux(self.pull, Mux(self.start, 0, live_sr[K - 1:K + 21].any()), e_live))
        m.d.sync += [self.o_stb.eq(self.stb), self.o_i.eq(0), self.o_q.eq(0), self.o_live.eq(0)]
        with m.If(self.stb & (self.active | self.start)):
            m.d.sync += [self.o_i.eq(ni), self.o_q.eq(nq), self.o_live.eq(nlive)]
        return m


# ------------------------------------------------------------------ the frame pipeline (stages A, B, C, generator)

class _Pipe(Elaboratable):
    """Everything that holds frame state; WifiTx resets it (ResetInserter) whenever it returns to idle."""

    def __init__(self, fft_latency):
        self.fft_latency = fft_latency
        # frame parameters (stable from arm to idle)
        self.rate = Signal(3); self.length = Signal(12); self.add_fcs = Signal(); self.tsf_mode = Signal()
        self.ack = Signal(); self.ack_bytes = Signal(80)
        self.seed = Signal(7); self.tsf_ins = Signal(64)
        self.armed = Signal(); self.running = Signal()     # armed: SIGNAL + preamble prefill; running: after start
        # byte stream
        self.byte_data = Signal(8); self.byte_valid = Signal(); self.byte_ready = Signal()
        # fft
        self.fi = Signal(signed(FFT_W)); self.fq = Signal(signed(FFT_W)); self.fsof = Signal()
        self.fo_i = Signal(signed(FFT_OW)); self.fo_q = Signal(signed(FFT_OW)); self.fo_sof = Signal()
        self.bctr = Signal(6)
        # sample FIFO out
        self.pop = Signal(); self.s_i = Signal(signed(S20_W)); self.s_q = Signal(signed(S20_W))
        self.s_valid = Signal(); self.level = Signal(range(FIFO_DEPTH + 1))
        self.gen_done = Signal(); self.scale = Signal(16)
        self.cap_misalign = Signal(); self.a_stall = Signal()

    def elaborate(self, platform):
        m = Module()
        # ---- rate decode
        nbpsc_c = Signal(2)      # 0:1 1:2 2:4 3:6
        cr = Signal(2)           # 0:1/2 1:2/3 2:3/4
        ndbps = Signal(8)
        rbits = Signal(4)
        with m.Switch(self.rate):
            for ri in range(8):
                bits, nb, c, nd = rate_params(ri)
                with m.Case(ri):
                    m.d.comb += [nbpsc_c.eq({1: 0, 2: 1, 4: 2, 6: 3}[nb]), cr.eq({(1, 2): 0, (2, 3): 1, (3, 4): 2}[c]),
                                 ndbps.eq(nd), rbits.eq(bits[0] | bits[1] << 1 | bits[2] << 2 | bits[3] << 3)]
        L = self.length
        sigb = Signal(24)
        par = Signal()
        m.d.comb += par.eq(rbits.xor() ^ L.xor())
        m.d.comb += sigb.eq(Cat(rbits, C(0, 1), L, par, C(0, 6)))
        psdu_end = Signal(16)
        m.d.comb += psdu_end.eq(16 + (L << 3))
        fcs_start = Signal(12)
        m.d.comb += fcs_start.eq(L - 4)

        # ---- interleaver banks: 2 x 16 rows x 18 bits; row = k mod 16, column = k div 16
        ilv = [[Signal(18, name=f"ilv{b}_{r}") for r in range(16)] for b in range(2)]
        ilv_full = Signal(2); ilv_sig = Signal(2); ilv_last = Signal(2)

        # ---- stage A
        a_sym = Signal(12); a_on = Signal(); a_j = Signal(8); a_k = Signal(9); a_pp = Signal(2)
        a_b = Signal(16); byte_idx = Signal(12); bit_idx = Signal(3); sh = Signal(7)
        crc = Signal(32); scr = Signal(7); er = Signal(7); a_alldone = Signal()
        a_bank = Signal()
        m.d.comb += a_bank.eq(a_sym[0])
        is_sig = Signal()
        m.d.comb += is_sig.eq(a_sym == 0)
        can_start_a = Signal()
        m.d.comb += can_start_a.eq(~a_on & ~a_alldone & ~ilv_full.bit_select(a_bank, 1) &
                                   Mux(is_sig, self.armed | self.running, self.running))
        with m.If(can_start_a):
            m.d.sync += [a_on.eq(1), a_j.eq(0), a_k.eq(0), a_pp.eq(0)]
            with m.If(a_sym <= 1):
                m.d.sync += er.eq(0)
            with m.If(a_sym == 1):
                m.d.sync += [scr.eq(self.seed), a_b.eq(0), byte_idx.eq(0), bit_idx.eq(0), crc.eq(0xFFFFFFFF)]

        # data bit (DATA symbols)
        in_psdu = Signal(); in_tail = Signal(); in_fcs = Signal(); need_byte = Signal()
        m.d.comb += [
            in_psdu.eq((a_b >= 16) & (a_b < psdu_end)),
            in_tail.eq((a_b >= psdu_end) & (a_b < psdu_end + 6)),
            in_fcs.eq(in_psdu & self.add_fcs & (byte_idx >= fcs_start)),
            need_byte.eq(in_psdu & ~in_fcs & (bit_idx == 0)),
        ]
        # byte source
        src_byte = Signal(8); src_avail = Signal()
        ackb = Signal(8)
        with m.Switch(byte_idx[:4]):
            for i in range(10):
                with m.Case(i):
                    m.d.comb += ackb.eq(self.ack_bytes[8 * i:8 * i + 8])
        tsfb = Signal(8)
        with m.Switch(byte_idx[:3]):
            for i in range(8):
                with m.Case(i):
                    m.d.comb += tsfb.eq(self.tsf_ins[8 * i:8 * i + 8])
        in_ts = Signal()
        m.d.comb += in_ts.eq(self.tsf_mode & (byte_idx >= 24) & (byte_idx < 32))
        with m.If(self.ack):
            m.d.comb += [src_byte.eq(ackb), src_avail.eq(1)]
        with m.Else():
            m.d.comb += [src_byte.eq(Mux(in_ts, tsfb, self.byte_data)), src_avail.eq(self.byte_valid)]
        step = Signal()
        m.d.comb += step.eq(a_on & ~(~is_sig & need_byte & ~src_avail))
        m.d.comb += self.a_stall.eq(a_on & ~step)
        m.d.comb += self.byte_ready.eq(a_on & ~is_sig & need_byte & ~self.ack)
        raw = Signal()
        with m.If(in_fcs):
            m.d.comb += raw.eq(~crc[0])
        with m.Elif(in_psdu):
            m.d.comb += raw.eq(Mux(bit_idx == 0, src_byte[0], sh[0]))
        sb = Signal()
        m.d.comb += sb.eq(scr[6] ^ scr[3])
        d = Signal()
        with m.If(is_sig):
            m.d.comb += d.eq(sigb.bit_select(a_j[:5], 1))
        with m.Else():
            m.d.comb += d.eq(Mux(in_tail, 0, raw ^ sb))
        ern = Signal(7)
        m.d.comb += ern.eq(Cat(er[1:7], d))
        A = Signal(); B = Signal()
        m.d.comb += [A.eq((ern & 0o133).xor()), B.eq((ern & 0o171).xor())]
        c0 = Signal(); c1 = Signal(); two = Signal()
        crr = Signal(2)
        m.d.comb += crr.eq(Mux(is_sig, 0, cr))
        with m.Switch(crr):
            with m.Case(0):
                m.d.comb += [c0.eq(A), c1.eq(B), two.eq(1)]
            with m.Case(1):
                m.d.comb += [c0.eq(A), c1.eq(B), two.eq(a_pp == 0)]
            with m.Default():
                with m.Switch(a_pp):
                    with m.Case(0):
                        m.d.comb += [c0.eq(A), c1.eq(B), two.eq(1)]
                    with m.Case(1):
                        m.d.comb += [c0.eq(A), two.eq(0)]
                    with m.Default():
                        m.d.comb += [c0.eq(B), two.eq(0)]
        k1 = Signal(9)
        m.d.comb += k1.eq(a_k + 1)
        nbits = Signal(8)
        m.d.comb += nbits.eq(Mux(is_sig, 24, ndbps))
        last_bit = Signal()
        m.d.comb += last_bit.eq(a_j == nbits - 1)
        with m.If(step):
            for bk in range(2):
                for r in range(16):
                    with m.If(a_bank == bk):
                        with m.If(a_k[:4] == r):
                            m.d.sync += ilv[bk][r].bit_select(a_k[4:], 1).eq(c0)
                        with m.If(two & (k1[:4] == r)):
                            m.d.sync += ilv[bk][r].bit_select(k1[4:], 1).eq(c1)
            m.d.sync += [er.eq(ern), a_k.eq(a_k + 1 + two), a_j.eq(a_j + 1)]
            with m.Switch(crr):
                with m.Case(1):
                    m.d.sync += a_pp.eq(Mux(a_pp == 1, 0, a_pp + 1))
                with m.Case(2):
                    m.d.sync += a_pp.eq(Mux(a_pp == 2, 0, a_pp + 1))
            with m.If(~is_sig):
                m.d.sync += [a_b.eq(a_b + 1), scr.eq(Cat(sb, scr[:6]))]
                with m.If(in_psdu):
                    m.d.sync += bit_idx.eq(bit_idx + 1)
                    with m.If(bit_idx == 7):
                        m.d.sync += byte_idx.eq(byte_idx + 1)
                    with m.If(bit_idx == 0):
                        m.d.sync += sh.eq(src_byte[1:])
                    with m.Else():
                        m.d.sync += sh.eq(sh >> 1)
                    with m.If(in_fcs):
                        m.d.sync += crc.eq(crc >> 1)
                    with m.Else():
                        m.d.sync += crc.eq((crc >> 1) ^ Mux(crc[0] ^ raw, 0xEDB88320, 0))
            with m.If(last_bit):
                lastsym = Signal()
                m.d.comb += lastsym.eq(~is_sig & (a_b + 1 >= psdu_end + 6))
                m.d.sync += [a_on.eq(0), a_sym.eq(a_sym + 1)]
                m.d.sync += [ilv_full.bit_select(a_bank, 1).eq(1), ilv_sig.bit_select(a_bank, 1).eq(is_sig),
                             ilv_last.bit_select(a_bank, 1).eq(lastsym)]
                with m.If(lastsym):
                    m.d.sync += a_alldone.eq(1)

        # ---- stage B: map + feed the Fft on its 64-clock grid (bin n enters while bctr == n)
        ram_state = Array(Signal(2, name=f"ram_state{i}") for i in range(4))     # 0 free, 1 filling, 2 full
        ram_last = Signal(4)
        b_sym = Signal(12); b_on = Signal(); b_cnt = Signal(6); plfsr = Signal(7, init=0x7F)
        b_ib = Signal(); b_rb = Signal(2); b_sig = Signal(); b_last = Signal()
        m.d.comb += [b_ib.eq(b_sym[0]), b_rb.eq(b_sym[:2])]
        with m.If(~b_on & ilv_full.bit_select(b_ib, 1) & (ram_state[b_rb] == 0) & (self.bctr == 60)):
            m.d.sync += [b_on.eq(1), b_cnt.eq(0), ram_state[b_rb].eq(1),
                         b_sig.eq(ilv_sig.bit_select(b_ib, 1)), b_last.eq(ilv_last.bit_select(b_ib, 1))]
        with m.If(b_on):
            m.d.sync += b_cnt.eq(b_cnt + 1)
            with m.If(b_cnt == 63):
                m.d.sync += [b_on.eq(0), ilv_full.bit_select(b_ib, 1).eq(0), b_sym.eq(b_sym + 1),
                             plfsr.eq(Cat(plfsr[6] ^ plfsr[3], plfsr[:6]))]
        # st0: per-bin table (kind, interleaver row/field of the data index, pilot sign), registered together with
        # everything of the symbol that changes at its end (bank, pilot polarity, constellation)
        def dfr(v, kind):
            return (v // 3, v % 3) if kind == 2 else (0, 0)
        t_kind = Array(C(k, 2) for k, _ in BINS)
        t_row = Array(C(dfr(v, k)[0], 4) for k, v in BINS)
        t_field = Array(C(dfr(v, k)[1], 2) for k, v in BINS)
        t_pv = Array(C(v & 1 if k == 1 else 0, 1) for k, v in BINS)
        kind = Signal(2); drow = Signal(4); dfield = Signal(2); pv0 = Signal(); live0 = Signal(); first0 = Signal()
        ib0 = Signal(); pol0 = Signal(); nbc = Signal(2); rb0 = Signal(2); last0 = Signal()
        m.d.sync += [kind.eq(t_kind[b_cnt]), drow.eq(t_row[b_cnt]), dfield.eq(t_field[b_cnt]), pv0.eq(t_pv[b_cnt]),
                     live0.eq(b_on), first0.eq(b_on & (b_cnt == 0)), ib0.eq(b_ib),
                     pol0.eq(plfsr[6] ^ plfsr[3]),                       # 1 -> polarity -1
                     nbc.eq(Mux(b_sig, 0, nbpsc_c)), rb0.eq(b_rb), last0.eq(b_last)]
        # st1: interleaver read
        rword = Signal(18)
        with m.Switch(ib0):
            for bk in range(2):
                with m.Case(bk):
                    m.d.comb += rword.eq(Array(ilv[bk])[drow])
        gbits = Signal(6)
        rmod3 = Array(C(r % 3, 2) for r in range(16))
        with m.Switch(nbc):
            for code, nb in enumerate((1, 2, 4, 6)):
                s = max(nb // 2, 1)
                with m.Case(code):
                    rot = Signal(2, name=f"rot{nb}")
                    if s == 1:
                        m.d.comb += rot.eq(0)
                    elif s == 2:
                        m.d.comb += rot.eq(drow[0])
                    else:
                        m.d.comb += rot.eq(rmod3[drow])
                    for t in range(nb):
                        # column = field nb + s floor(t/s) + (t + row) mod s
                        base = s * (t // s)
                        if s == 1:
                            col = dfield * nb + base
                        else:
                            off = Signal(2, name=f"off{nb}_{t}")
                            m.d.comb += off.eq(Mux(t % s + rot >= s, t % s + rot - s, t % s + rot))
                            col = dfield * nb + base + off
                        m.d.comb += gbits[t].eq(rword.bit_select(col, 1))
        s1_kind = Signal(2); s1_bits = Signal(6); s1_pv = Signal(2); s1_live = Signal(); s1_nbc = Signal(2)
        m.d.sync += [s1_kind.eq(kind), s1_bits.eq(gbits), s1_live.eq(live0), s1_nbc.eq(nbc),
                     s1_pv.eq(Cat(pv0, pol0))]       # pilot: bit 0 = base sign (1 = -1), bit 1 = polarity (1 = -1)
        # st2: levels
        fi = Signal(signed(FFT_W)); fq = Signal(signed(FFT_W))
        LV = {nb: pam_levels(nb) for nb in (2, 4, 6)}
        with m.If(s1_live):
            with m.Switch(s1_kind):
                with m.Case(2):
                    with m.Switch(s1_nbc):
                        with m.Case(0):
                            m.d.sync += [fi.eq(Mux(s1_bits[0], U, -U)), fq.eq(0)]
                        for code, nb in ((1, 2), (2, 4), (3, 6)):
                            h = nb // 2
                            with m.Case(code):
                                ii = Signal(h, name=f"ii{nb}"); qq = Signal(h, name=f"qq{nb}")
                                m.d.comb += [ii.eq(Cat(*[s1_bits[h - 1 - t] for t in range(h)])),
                                             qq.eq(Cat(*[s1_bits[nb - 1 - t] for t in range(h)]))]
                                lv = Array(C(v, signed(FFT_W)) for v in LV[nb])
                                m.d.sync += [fi.eq(lv[ii]), fq.eq(lv[qq])]
                with m.Case(1):
                    neg = Signal()
                    m.d.comb += neg.eq(s1_pv[0] ^ s1_pv[1])
                    m.d.sync += [fi.eq(Mux(neg, -U, U)), fq.eq(0)]
                with m.Default():
                    m.d.sync += [fi.eq(0), fq.eq(0)]
        with m.Else():
            m.d.sync += [fi.eq(0), fq.eq(0)]
        # Fft as IFFT: swap re/im in and out
        m.d.comb += [self.fi.eq(fq), self.fq.eq(fi), self.fsof.eq(self.bctr == 0)]
        # tag into a delay line matching the Fft latency, when bin 0 of a live symbol enters
        s2_live = Signal(); s2_first = Signal(); s1_first = Signal()
        m.d.sync += [s1_first.eq(first0), s2_first.eq(s1_first), s2_live.eq(s1_live)]
        tag_w = 1 + 2 + 1
        dl = [Signal(tag_w, name=f"tag{i}") for i in range(self.fft_latency)]
        tag_in = Signal(tag_w)
        b_rb1 = Signal(2); b_rb2 = Signal(2); b_last1 = Signal(); b_last2 = Signal()
        m.d.sync += [b_rb1.eq(rb0), b_rb2.eq(b_rb1), b_last1.eq(last0), b_last2.eq(b_last1)]
        m.d.comb += tag_in.eq(Cat(s2_first, b_rb2, b_last2))
        m.d.sync += dl[0].eq(tag_in)
        m.d.sync += [dl[i].eq(dl[i - 1]) for i in range(1, self.fft_latency)]
        tag_out = dl[-1]

        # ---- stage C: capture into the symbol RAM
        m.submodules.ram = ram = memory.Memory(shape=2 * FFT_OW, depth=256, init=[])
        rw = ram.write_port(); rr = ram.read_port()
        c_on = Signal(); c_cnt = Signal(6); c_bank = Signal(2); c_last = Signal()
        cap_start = Signal()
        m.d.comb += cap_start.eq(tag_out[0])
        with m.If(cap_start):
            m.d.sync += [c_on.eq(1), c_cnt.eq(1), c_bank.eq(tag_out[1:3]), c_last.eq(tag_out[3])]
            with m.If(~self.fo_sof):
                m.d.sync += self.cap_misalign.eq(1)
        wa_cnt = Mux(cap_start, 0, c_cnt)
        wa_bank = Mux(cap_start, tag_out[1:3], c_bank)
        m.d.comb += [rw.addr.eq(Cat(wa_cnt, wa_bank)), rw.data.eq(Cat(self.fo_q, self.fo_i)),
                     rw.en.eq(cap_start | c_on)]
        with m.If(c_on & ~cap_start):
            m.d.sync += c_cnt.eq(c_cnt + 1)
            with m.If(c_cnt == 63):
                m.d.sync += [c_on.eq(0), ram_state[c_bank].eq(2), ram_last.bit_select(c_bank, 1).eq(c_last)]

        # ---- generator
        m.submodules.rom = rom = memory.Memory(shape=2 * FFT_OW, depth=128,
                                               init=[(i & ((1 << FFT_OW) - 1)) | ((q & ((1 << FFT_OW) - 1)) << FFT_OW)
                                                     for i, q in PRE_ROM])
        romr = rom.read_port()
        G_STF, G_LTF, G_SYM, G_END = range(4)
        g_st = Signal(2); g_i = Signal(8); g_sym = Signal(2)
        # FIFO
        fd_i = [Signal(signed(S20_W), name=f"fifo_i{k}") for k in range(FIFO_DEPTH)]
        fd_q = [Signal(signed(S20_W), name=f"fifo_q{k}") for k in range(FIFO_DEPTH)]
        f_wp = Signal(3); f_rp = Signal(3); level = Signal(range(FIFO_DEPTH + 1))
        v1 = Signal(); v1b = Signal(); v2 = Signal(); v3 = Signal()
        inflight = Signal(3)
        m.d.comb += inflight.eq(v1 + v1b + v2 + v3)
        can = Signal()
        m.d.comb += can.eq((self.armed | self.running) & (level + inflight < FIFO_DEPTH))
        issue = Signal(); src_ram = Signal(); raddr = Signal(8); romaddr = Signal(7)
        gb = Signal(2)
        m.d.comb += gb.eq(g_sym)
        m.d.comb += romaddr.eq(Mux(g_st == G_STF, g_i[:4], 16 + (g_i + 32)[:6]))
        m.d.comb += raddr.eq(Cat((g_i + 48)[:6], gb))
        with m.Switch(g_st):
            with m.Case(G_STF, G_LTF):
                m.d.comb += issue.eq(can)
            with m.Case(G_SYM):
                m.d.comb += [issue.eq(can & (ram_state[gb] == 2)), src_ram.eq(1)]
        m.d.comb += [romr.addr.eq(romaddr), rr.addr.eq(raddr), romr.en.eq(1), rr.en.eq(1)]
        with m.If(issue):
            m.d.sync += g_i.eq(g_i + 1)
            with m.Switch(g_st):
                with m.Case(G_STF):
                    with m.If(g_i == 159):
                        m.d.sync += [g_st.eq(G_LTF), g_i.eq(0)]
                with m.Case(G_LTF):
                    with m.If(g_i == 159):
                        m.d.sync += [g_st.eq(G_SYM), g_i.eq(0)]
                with m.Case(G_SYM):
                    with m.If(g_i == 79):
                        m.d.sync += [g_i.eq(0), ram_state[gb].eq(0), g_sym.eq(g_sym + 1)]
                        with m.If(ram_last.bit_select(gb, 1)):
                            m.d.sync += g_st.eq(G_END)
        sel1 = Signal()
        m.d.sync += [v1.eq(issue), sel1.eq(src_ram)]
        dat = Signal(2 * FFT_OW)
        m.d.sync += [dat.eq(Mux(sel1, rr.data, romr.data)), v1b.eq(v1)]
        di = Signal(signed(FFT_OW)); dq = Signal(signed(FFT_OW))
        m.d.comb += [di.eq(dat[:FFT_OW]), dq.eq(dat[FFT_OW:])]
        pi_ = Signal(signed(FFT_OW + 17)); pq_ = Signal(signed(FFT_OW + 17))
        m.d.sync += [v2.eq(v1b), pi_.eq(di * self.scale), pq_.eq(dq * self.scale)]
        lim = 1 << (S20_W - 1)
        ri_ = Signal(signed(S20_W)); rq_ = Signal(signed(S20_W))
        for p, o in ((pi_, ri_), (pq_, rq_)):
            r = Signal(signed(FFT_OW + 17), name=f"rnd_{o.name}")
            m.d.comb += r.eq((p + (1 << (SCALE_SHIFT - 1))) >> SCALE_SHIFT)
            m.d.sync += o.eq(Mux(r >= lim, lim - 1, Mux(r < -lim, -lim, r)))
        m.d.sync += v3.eq(v2)
        push = v3
        with m.If(push):
            with m.Switch(f_wp):
                for k in range(FIFO_DEPTH):
                    with m.Case(k):
                        m.d.sync += [fd_i[k].eq(ri_), fd_q[k].eq(rq_)]
            m.d.sync += f_wp.eq(f_wp + 1)
        popv = Signal()
        m.d.comb += popv.eq(self.pop & (level != 0))
        with m.If(popv):
            m.d.sync += f_rp.eq(f_rp + 1)
        m.d.sync += level.eq(level + push - popv)
        m.d.comb += [self.s_i.eq(Array(fd_i)[f_rp]), self.s_q.eq(Array(fd_q)[f_rp]), self.s_valid.eq(level != 0),
                     self.level.eq(level),
                     self.gen_done.eq((g_st == G_END) & (inflight == 0))]
        return m


# ------------------------------------------------------------------ WifiTx

class WifiTx(wiring.Component):
    """The transmitter. Ports (one sync domain, 60 MS/s strobe `stb` never closer than `period` clocks):

    Arm (one-clock `arm` pulse, all fields sampled then; refused with status REFUSED while busy):
      rate      0..7 = 6 9 12 18 24 36 48 54 Mbit/s (ignored for an ACK: 6)
      length    PSDU octets including the FCS, 1..4095 (ignored for an ACK: 14)
      add_fcs   the stream gives length - 4 octets; the FCS is computed and appended
      tsf_mode  octets 24..31 (the Timestamp) are replaced by tsf + TSF_SYM_US[rate] + tsf_adj (the stream still
                gives placeholder octets for them); needs add_fcs
      ack       ACK frame from ack_ra (48 bits, octet 0 = bits 7:0 = first on air) and ack_dur (Duration, us);
                the 10 octets are generated inside, the FCS computed, rate 6, no byte stream used
      at_en, at T = start_at (24-bit `now` stamp): start in the clock where stb comes with now == T; arming window
                T - now in [MIN_LEAD, 2^23) mod 2^24, else status LATE at once. at_en = 0: start as soon as the
                first sample is ready (a few clocks).
    cancel: drop an armed frame that has not started (status CANCELLED). A started frame is never cut off.
    Byte stream (generic frames): byte_data/byte_valid in, byte_ready out (a byte moves when both are high); bytes
      are taken during the frame as the encoder needs them (one per 8 data bits; the encoder waits while
      byte_valid is low, and a long wait shows as UNDERRUN).
    Registers: scale (DAC level, default SCALE_DEFAULT = per-axis RMS 512 codes), nco_en + nco_inc (shift to the
      AP channel: +f is inc = round(f / 60 MHz x 2^32); the phase restarts at 0 with each frame), seed_force
      (nonzero: use it as the scrambler seed; 0: the free-running LFSR), tsf (64-bit us counter), tsf_adj (signed).
    Out: o_i/o_q (12 bits) with o_stb (one per stb, registered), tx_active (frame energy on o_i/o_q), busy,
      status/status_stb, seed_used, s20_* (the 20 MS/s stream as the interpolator takes it, for tests and the LA),
      underruns (16-bit counter).
    """

    def __init__(self, period=2):
        self.period = period
        self.fft = Fft(64, FFT_W)
        self.interp = Interp3(period)
        self.K = self.interp.K
        # latencies in strobes from the start strobe (output register adds one clock; NCO/bypass 4 clocks)
        self.lat_first = 3 * self.K          # first output with tx_active (the first emission of pull 0)
        self.lat_x0 = 3 * (self.K + 11)      # output equal to x[0]
        super().__init__({
            "stb": In(1), "now": In(24),
            "arm": In(1), "rate": In(3), "length": In(12), "add_fcs": In(1), "tsf_mode": In(1), "ack": In(1),
            "ack_ra": In(48), "ack_dur": In(16), "at_en": In(1), "start_at": In(24), "cancel": In(1),
            "byte_data": In(8), "byte_valid": In(1), "byte_ready": Out(1),
            "scale": In(16), "nco_en": In(1), "nco_inc": In(32), "seed_force": In(7),
            "tsf": In(64), "tsf_adj": In(signed(16)),
            "o_i": Out(signed(OUT_W)), "o_q": Out(signed(OUT_W)), "o_stb": Out(1), "tx_active": Out(1),
            "busy": Out(1), "started": Out(1), "status": Out(3), "status_stb": Out(1), "seed_used": Out(7),
            "s20_i": Out(signed(S20_W)), "s20_q": Out(signed(S20_W)), "s20_live": Out(1), "s20_stb": Out(1),
            "underruns": Out(16), "cap_misalign": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.fft = fft = self.fft
        m.submodules.interp = ip = self.interp
        clr = Signal()
        pipe = _Pipe(fft.latency)
        m.submodules.pipe = ResetInserter(clr)(pipe)

        IDLE, ARMED, RUN, FLUSH = range(4)
        st = Signal(2)
        # free-running scrambler-seed LFSR (x^7 + x^6 + 1), never 0
        lfsr = Signal(7, init=0x5D)
        m.d.sync += lfsr.eq(Cat(lfsr[6] ^ lfsr[5], lfsr[:6]))
        # frame registers
        f_rate = Signal(3); f_len = Signal(12); f_fcs = Signal(); f_tsf = Signal(); f_ack = Signal()
        f_ackb = Signal(80); f_at = Signal(); f_T = Signal(24); seed = Signal(7); tsf_ins = Signal(64)
        bctr = Signal(6)
        m.d.sync += bctr.eq(bctr + 1)
        m.d.comb += [
            fft.i_in.eq(pipe.fi), fft.q_in.eq(pipe.fq), fft.stb_in.eq(1), fft.sof_in.eq(pipe.fsof),
            pipe.fo_i.eq(fft.i_out), pipe.fo_q.eq(fft.q_out), pipe.fo_sof.eq(fft.sof_out), pipe.bctr.eq(bctr),
            pipe.rate.eq(f_rate), pipe.length.eq(f_len), pipe.add_fcs.eq(f_fcs), pipe.tsf_mode.eq(f_tsf),
            pipe.ack.eq(f_ack), pipe.ack_bytes.eq(f_ackb), pipe.seed.eq(seed), pipe.tsf_ins.eq(tsf_ins),
            pipe.armed.eq(st == ARMED), pipe.running.eq((st == RUN) | (st == FLUSH)),
            pipe.byte_data.eq(self.byte_data), pipe.byte_valid.eq(self.byte_valid), self.byte_ready.eq(pipe.byte_ready),
            pipe.scale.eq(self.scale),
            self.busy.eq(st != IDLE), self.seed_used.eq(seed), self.cap_misalign.eq(pipe.cap_misalign),
        ]
        # status
        m.d.sync += self.status_stb.eq(0)

        def status(code):
            return [self.status.eq(code), self.status_stb.eq(1)]

        bl = Signal(NCO_LAT)
        under = Signal()
        lead = Signal(24)
        m.d.comb += lead.eq(self.start_at - self.now)
        tsf_off = Signal(8)
        with m.Switch(f_rate):
            for ri in range(8):
                with m.Case(ri):
                    m.d.comb += tsf_off.eq(TSF_SYM_US[ri])
        start = Signal()
        m.d.comb += start.eq((st == ARMED) & self.stb & pipe.s_valid & (~f_at | (self.now == f_T)))
        late_at_T = Signal()
        m.d.comb += late_at_T.eq((st == ARMED) & self.stb & f_at & (self.now == f_T) & ~pipe.s_valid)
        m.d.comb += self.started.eq(start)
        m.d.comb += clr.eq(0)
        with m.Switch(st):
            with m.Case(IDLE):
                m.d.comb += clr.eq(1)
                with m.If(self.arm):
                    lr = Mux(self.ack, 0, self.rate)
                    m.d.sync += [f_rate.eq(lr), f_len.eq(Mux(self.ack, ACK_LEN, self.length)),
                                 f_fcs.eq(self.add_fcs | self.ack), f_tsf.eq(self.tsf_mode & ~self.ack),
                                 f_ack.eq(self.ack), f_at.eq(self.at_en), f_T.eq(self.start_at),
                                 f_ackb.eq(Cat(C(0xD4, 8), C(0, 8), self.ack_dur, self.ack_ra)), under.eq(0)]
                    with m.If(self.at_en & ((lead < MIN_LEAD) | lead[23])):
                        m.d.sync += status(ST_LATE)
                    with m.Else():
                        m.d.sync += st.eq(ARMED)
            with m.Case(ARMED):
                with m.If(self.arm):
                    m.d.sync += status(ST_REFUSED)
                with m.If(self.cancel):
                    m.d.sync += [st.eq(IDLE)] + status(ST_CANCELLED)
                with m.Elif(late_at_T):
                    m.d.sync += [st.eq(IDLE)] + status(ST_LATE)
                with m.Elif(start):
                    m.d.sync += [st.eq(RUN), seed.eq(Mux(self.seed_force != 0, self.seed_force, lfsr)),
                                 tsf_ins.eq(self.tsf + tsf_off + self.tsf_adj.as_signed())]
            with m.Case(RUN):
                with m.If(self.arm):
                    m.d.sync += status(ST_REFUSED)
                with m.If(pipe.gen_done & ~pipe.s_valid):
                    m.d.sync += st.eq(FLUSH)
            with m.Case(FLUSH):
                with m.If(self.arm):
                    m.d.sync += status(ST_REFUSED)
                with m.If(~ip.busy & ~bl.any()):
                    m.d.sync += [st.eq(IDLE)] + status(Mux(under, ST_UNDERRUN, ST_SENT))

        # interpolator pull / FIFO pop
        running = Signal()
        m.d.comb += running.eq((st == RUN) | (st == FLUSH) | start)
        m.d.comb += [ip.stb.eq(self.stb), ip.start.eq(start),
                     ip.stop_ok.eq((st == FLUSH) | ((st == RUN) & pipe.gen_done & ~pipe.s_valid)),
                     pipe.pop.eq(ip.pull & running)]
        xi = Signal(signed(S20_W)); xq = Signal(signed(S20_W)); xl = Signal()
        m.d.comb += [xl.eq(running & pipe.s_valid), xi.eq(Mux(xl, pipe.s_i, 0)), xq.eq(Mux(xl, pipe.s_q, 0))]
        m.d.comb += [ip.x_i.eq(xi), ip.x_q.eq(xq), ip.x_live.eq(xl)]
        m.d.comb += [self.s20_i.eq(xi), self.s20_q.eq(xq), self.s20_live.eq(xl), self.s20_stb.eq(ip.pull)]
        cnt_u = Signal(16)
        with m.If(ip.pull & (st == RUN) & ~pipe.s_valid & ~pipe.gen_done):
            m.d.sync += [under.eq(1), cnt_u.eq(cnt_u + 1)]
        m.d.comb += self.underruns.eq(cnt_u)

        # NCO or bypass (both 4 clocks), then the output
        m.submodules.nco = nco = NcoMix(OUT_W, OUT_W, NCO_DROP, +1, True, True)
        m.d.comb += [nco.i_in.eq(ip.o_i), nco.q_in.eq(ip.o_q), nco.stb_in.eq(ip.o_stb), nco.inc.eq(self.nco_inc),
                     nco.phase0.eq(0), nco.load.eq(start)]
        bi = [Signal(signed(OUT_W), name=f"bi{k}") for k in range(NCO_LAT)]
        bq = [Signal(signed(OUT_W), name=f"bq{k}") for k in range(NCO_LAT)]
        bs = Signal(NCO_LAT)
        m.d.sync += [bi[0].eq(ip.o_i), bq[0].eq(ip.o_q), bl.eq(Cat(ip.o_live, bl[:-1])), bs.eq(Cat(ip.o_stb, bs[:-1]))]
        m.d.sync += [bi[k].eq(bi[k - 1]) for k in range(1, NCO_LAT)] + [bq[k].eq(bq[k - 1]) for k in range(1, NCO_LAT)]
        m.d.comb += [self.o_i.eq(Mux(self.nco_en, nco.i, bi[-1])), self.o_q.eq(Mux(self.nco_en, nco.q, bq[-1])),
                     self.o_stb.eq(bs[-1]), self.tx_active.eq(bl[-1])]
        return m



def main(argv=None):
    """python -m amaranth_wifi.wifitx OUTDIR [period ...]: Yosys synth_xilinx (xc7) out-of-context estimate of WifiTx
    (and Interp3 alone), logs OUTDIR/wifitx_p<P>.xc7.log. yosys on PATH, AMARANTH_USE_YOSYS=system."""
    import os, subprocess, sys
    from amaranth.back import rtlil
    argv = sys.argv[1:] if argv is None else argv
    out = argv[0]
    periods = [int(a) for a in argv[1:]] or [2]
    os.makedirs(out, exist_ok=True)
    procs = []
    for p in periods:
        for name, dut in ((f"wifitx_p{p}", WifiTx(p)), (f"interp3_p{p}", Interp3(p))):
            il = os.path.join(out, name + ".il")
            kw = {}
            if isinstance(dut, Interp3):
                kw["ports"] = [dut.stb, dut.start, dut.stop_ok, dut.x_i, dut.x_q, dut.x_live, dut.pull, dut.o_i, dut.o_q,
                               dut.o_live, dut.o_stb, dut.active, dut.busy]
            with open(il, "w") as f:
                f.write(rtlil.convert(dut, name=name, **kw))
            log = os.path.join(out, name + ".xc7.log")
            procs.append((name, log, subprocess.Popen(
                [os.environ.get("YOSYS", "yosys"), "-q", "-l", log, "-p",
                 f"read_rtlil {il}; synth_xilinx -family xc7 -top {name}; stat"], stdout=subprocess.DEVNULL)))
    for name, log, pr in procs:
        if pr.wait():
            raise SystemExit(f"yosys failed on {name}, see {log}")
        print(f"== {name}: {log}")


if __name__ == "__main__":
    main()
