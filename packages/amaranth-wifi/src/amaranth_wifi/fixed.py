"""Bit-exact fixed-point model of the Wi-Fi CSI front end gateware (wifirx.py).

This file is the specification the RTL is tested against, word for word. `model.py` (float, from IEEE Std
802.11-2020 clause 17) is the reference this file is measured against; WIFI_NOTES.md "Gateware vs model" has the
numbers. Every arithmetic step here exists once in the gateware with the same widths, shifts, rounding and tie
rules; where the gateware departs from model.py the docstring of the step says so and why.

Signal path (one 120 MHz clock domain, 60 MS/s input strobe every second clock):

  12-bit I/Q -> NCO mixer (32-bit increment from the host; window centre to the Wi-Fi channel), 16-bit, x8 the ADC
  scale -> third-band FIR, 67 taps, decimate by 3 -> y, 16-bit complex at 20 MS/s (6 clocks per sample)
    -> sample buffer (8192 x 33 bits: y and the ADC-rail bit of its three input samples)
    -> detector: lag-16 products, 48-sample moving sums C and P, |C| > 0.8 P (squared, block-normalised) and
       8 P > K x (minimum of P over the previous 16384-sample block), held 32 samples -> candidate t;
       40 samples later the 64-term sum of C (coarse CFO) is latched into a candidate FIFO with t.
  frame processor, one candidate at a time, reading y back from the buffer:
    coarse CFO (CORDIC) -> LTF timing (cross-correlation with the quantised LTF, 337 positions, CORDIC magnitudes,
    argmax of xc[i] + xc[i + 64]) -> fine CFO (LTF1 against LTF2 over GI2 + LTF) -> FFT64 of LTF1 + LTF2 and of
    LTF1 - LTF2 -> H, SNR, mean |H| -> L-SIG (FFT, pilot phase and slope, CORDIC rotation, soft bits, deinterleave,
    Viterbi) -> format test and HT-SIG (6 Mbit/s) -> DATA symbols of 6 and 9 Mbit/s legacy frames (Viterbi with a
    sliding traceback, descrambler, CRC-32, PSDU bytes 0-23) -> rail flags -> one record (source 53).

Units: phase is a 32-bit unsigned integer, 2^32 = 2 pi (wraps). y is 8 x the raw ADC value (the mixer keeps 3
fractional bits). The 20 MS/s index m of y corresponds to input sample 3m counted from reset (the FIR is centred).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import model as fm
from amaranth_dsp.tunable_ddc import quarter_table
from amaranth_dsp.fft import fft_golden

# ---------------------------------------------------------------------------------------------------- constants
FS60 = 60e6
FS = 20e6
PHASE_BITS = 32
NCO_ADDR = 12                       # mixer and derotator: 12-bit phase into TunableDdc's 1024-entry quarter table
QTAB = np.array(quarter_table(), dtype=np.int64)      # 16-bit magnitudes, sin(pi/2 (k + 0.5) / 1024) * 65535
MIX_DROP = 13                       # (x * 65535) >> 13: 12-bit ADC -> 16-bit, 8 x the ADC scale (3 fraction bits)
Y_BITS = 16

DEC_COEF_BITS = 18
DEC_SCALE = 17                      # sum of the taps = 2^17 exactly (DC gain 1)
DEC_H = np.round(fm.DECIM_H * (1 << DEC_SCALE)).astype(np.int64)      # 67 taps, 45 non-zero, symmetric
DEC_C = 33                          # centre tap; y[m] = sum_j h[j] x[3m + 33 - j]
assert DEC_H.sum() == 1 << DEC_SCALE and np.array_equal(DEC_H, DEC_H[::-1])

LAG, WIN, HOLD = 16, 48, 32         # detector: lag-16 autocorrelation over 48 samples, held 32 samples
DET_NORM = 17                       # |C|, P normalised so that P fits 17 bits before the squared comparison
FLOOR_BLOCK = 1 << 14               # noise floor = min of P over the previous 8 blocks of 16384 samples (6.6 ms)
FLOOR_NBLK = 8                      #   (one block was not enough: a long strong frame filling it lifted the floor)
FLOOR_K = 52                        # power gate: 8 P > K floor, P > 6.5 x floor = 4 x the 10th percentile of P
# record gate (CMD_WIFI field 4): a frame that passed L-SIG is sent only if it is plausible (length >= 14 and the
# LTF SNR >= MIN_SNR_Q, parity and a legal RATE being part of L-SIG ok already) or its FCS passed. 0 = gate off.
MIN_SNR_Q = 24                      # 6 dB in the record's 0.25 dB units (signed 8-bit)
MIN_LEN = 14                        # the shortest 802.11 MPDU (ACK, CTS)
# CFO gate (CMD_WIFI field 6): ... and |CFO| <= MAX_CFO_Q x 2.56 kHz (unsigned 8-bit; one unit = 128 of the record's
# 20 Hz CFO units, so the test is |cfo20| <= MAX_CFO_Q << 7 and 255 covers the record's whole +-655 kHz). 0 = off.
# 802.11 allows +-20 ppm per side (+-97 kHz between two radios at 2.4 GHz); real frames on the air files are within
# +-125 kHz, most false candidates (BLE / 802.15.4 bursts in the same window, through the decimator skirt) are not.
MAX_CFO_Q = 49                      # 125.44 kHz
CFO_UNIT_HZ = 2560
# rate limiter (CMD_WIFI field 5): at most LIM_N records per window of 2^LIM_W samples (20 MS/s) of the record's own
# LTF position (t_ltf, 24-bit, wraps), so that it is deterministic and in the model. LIM_N = 0: off.
LIM_N = 16
LIM_W = 20                          # 52.4 ms: at most 305 records/s, about 20k words/s
LIM_W_MAX = 23
STAT_PERIOD_BITS = 20               # a status record (kind 3) every 2^20 samples (20 MS/s, 52.4 ms)
                                    #   (model.py's gate; p10 / min8 = 1.62 on channel-1 air recordings, WIFI_NOTES)
CFO_DELAY = 40                      # the 64-term C sum c[t+8 .. t+71] is complete 40 samples after the candidate
BUF_DEPTH = 8192                    # sample buffer (410 us at 20 MS/s)

CORDIC_ITERS = 20
CORDIC_IN = 30                      # |x|, |y| < 2^30 at the CORDIC input
CORDIC_ATAN = [int(round(math.atan(2.0 ** -i) / (2 * math.pi) * (1 << 32))) for i in range(CORDIC_ITERS)]
CORDIC_K = float(np.prod([math.sqrt(1 + 2.0 ** (-2 * i)) for i in range(CORDIC_ITERS)]))

LTF_SCALE = 17                      # correlator reference conj(LTF_T) x 2^17, 16-bit
LTF_REF = np.round(np.conj(fm.LTF_T) * (1 << LTF_SCALE))
LTF_RE = LTF_REF.real.astype(np.int64)
LTF_IM = LTF_REF.imag.astype(np.int64)
XC_SHIFT = 8                        # correlation sums >> 8 before the CORDIC magnitude
XC_POS = 337                        # positions 0..336 (search window z[0:400] as in model.py)
BACKOFF = 3

H18 = 18                            # H for the equaliser multiplier: block-shifted to 18 bits per frame
WN_SAT = (1 << 28) - 1              # W = Y conj(H18) >> sw, saturated: four pilots sum below 2^30
SOFT_BITS = 8
SOFT_MAX = (1 << (SOFT_BITS - 1)) - 1

USED_K = fm.USED_K                  # -26..26 without 0 (52)
PILOT_K = fm.PILOT_K
PILOT_VAL = fm.PILOT_VAL.astype(int)
DATA_K = fm.DATA_K
PILOT_POL = fm.PILOT_POLARITY.astype(int)
LTF_USED = fm.LTF_USED.astype(int)
PERM48 = fm.interleave_perm(48, 1)  # deinterleave: soft_in[k] = soft[PERM48[k]]
PIDX = np.searchsorted(USED_K, PILOT_K)
DIDX = np.searchsorted(USED_K, DATA_K)

RAIL = 2047                         # |x| >= 2047 on either rail = clipped (as air.py)

SRC_WIFI = 53
FMT_CODE = {"legacy": 0, "ht": 1, "he": 2, "?": 3}
RATE_NIBBLE = {v[0]: (r[0] << 3) | (r[1] << 2) | (r[2] << 1) | r[3] for r, v in fm.RATES.items()}   # 6 -> 0xD
NDBPS = {6: 24, 9: 36, 12: 48, 18: 72, 24: 96, 36: 144, 48: 192, 54: 216}

VIT_K = 7
VIT_MW = 16                         # path metrics wrap at 16 bits (spread stays far below 2^15)
VIT_INIT = 4096                     # states other than 0 start this far down
VIT_L = 32                          # sliding traceback: every 32 steps, 64 steps of convergence then 32 bits out
VIT_D = 64
CRC_MAGIC = 0xDEBB20E3              # CRC-32 register after the FCS of a good frame (before the final inversion)


# ---------------------------------------------------------------------------------------------------- helpers
def s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v & (1 << 31) else v


def sat(v, bits):
    hi = (1 << (bits - 1)) - 1
    return max(-hi - 1, min(hi, v))


def nbits_signed(v):
    """Bits needed beside the sign: v fits B-bit signed iff nbits_signed(v) <= B - 1."""
    v = int(v)
    return (v if v >= 0 else ~v).bit_length()


def round_shift(v, s):
    """(v + 2^(s-1)) >> s, the gateware's rounding (half up)."""
    return (v + (1 << (s - 1))) >> s if s > 0 else v


def nco(phase):
    """(cos, sin) of a 32-bit phase: top 12 bits into the quarter table (vectorised)."""
    p = (np.asarray(phase, dtype=np.int64) & 0xFFFFFFFF) >> (32 - NCO_ADDR)
    quad = p >> (NCO_ADDR - 2)
    a = p & ((1 << (NCO_ADDR - 2)) - 1)
    na = ((1 << (NCO_ADDR - 2)) - 1) - a
    ta, tn = QTAB[a], QTAB[na]
    sin = np.select([quad == 0, quad == 1, quad == 2, quad == 3], [ta, tn, -ta, -tn])
    cos = np.select([quad == 0, quad == 1, quad == 2, quad == 3], [tn, -ta, -tn, ta])
    return cos, sin


def inc_for(offset_hz, fs=FS60):
    """32-bit increment of the input mixer that brings offset_hz (channel centre minus LO) to DC."""
    return int(round(offset_hz / fs * (1 << 32))) & 0xFFFFFFFF


def inc_hz(inc, fs=FS60):
    return s32(inc) * fs / (1 << 32)


def log2_fix(v, frac=10):
    """floor(log2 v) << frac plus a 7-bit-indexed fraction table (v >= 1). The gateware's log unit."""
    v = int(v)
    if v <= 0:
        return 0
    e = v.bit_length() - 1
    top = (v << 7 >> e) & 0x7F if e < 7 else (v >> (e - 7)) & 0x7F
    return (e << frac) + LOG2_TAB[top]


LOG2_TAB = [int(round(math.log2(1 + (k + 0.5) / 128) * 1024)) for k in range(128)]


# ---------------------------------------------------------------------------------------------------- CORDIC
def cordic(x, y, z, rotate):
    """One pass of the gateware CORDIC (amaranth_dsp.cordic, ITERS = 20). Inputs |x|, |y| < 2^30, z 32-bit phase.

    Vectoring (rotate=False): returns (K |x + jy|, ~0, z + angle(x + jy)).
    Rotation (rotate=True): returns K (x + jy) e^{jz} as (x, y) and the residual angle.
    Arithmetic shifts (floor). Pre-rotation by pi brings the vector (vectoring) or the angle (rotation) into the
    right half plane / [-pi/2, pi/2]."""
    x, y, z = int(x), int(y), int(z) & 0xFFFFFFFF
    if not rotate:
        if x < 0:
            x, y, z = -x, -y, (z + (1 << 31)) & 0xFFFFFFFF
        for i, a in enumerate(CORDIC_ATAN):
            if y < 0:
                x, y, z = x - (y >> i), y + (x >> i), (z - a) & 0xFFFFFFFF
            else:
                x, y, z = x + (y >> i), y - (x >> i), (z + a) & 0xFFFFFFFF
        return x, y, z
    zs = s32(z)
    if zs > (1 << 30) or zs < -(1 << 30):
        x, y, z = -x, -y, (z + (1 << 31)) & 0xFFFFFFFF
    for i, a in enumerate(CORDIC_ATAN):
        if s32(z) >= 0:
            x, y, z = x - (y >> i), y + (x >> i), (z - a) & 0xFFFFFFFF
        else:
            x, y, z = x + (y >> i), y - (x >> i), (z + a) & 0xFFFFFFFF
    return x, y, z


def norm30(re, im):
    """Shift a complex pair right (arithmetic) until both parts fit the CORDIC input (|v| < 2^30)."""
    nb = max(nbits_signed(re), nbits_signed(im))
    s = max(0, nb - (CORDIC_IN - 1))
    return re >> s, im >> s


def angle_of(re, im):
    return cordic(*norm30(re, im), 0, False)[2]


# ---------------------------------------------------------------------------------------------------- streaming front end
def mix(i12, q12, inc):
    """x e^{-j phase}, phase = n inc from reset. 16-bit out (floor)."""
    i = np.asarray(i12, dtype=np.int64); q = np.asarray(q12, dtype=np.int64)
    n = len(i)
    ph = (np.arange(n, dtype=np.int64) * (int(inc) & 0xFFFFFFFF)) & 0xFFFFFFFF
    cos, sin = nco(ph)
    mi = (i * cos + q * sin) >> MIX_DROP
    mq = (q * cos - i * sin) >> MIX_DROP
    return mi, mq


def decimate(x):
    """Third-band FIR, decimate by 3: y[m] = sat16((sum_j h[j] x[3m + 33 - j] + 2^16) >> 17), x = 0 before reset.
    Returns as many outputs as have their full window (3m + 33 < len)."""
    x = np.asarray(x, dtype=np.int64)
    nout = max(0, (len(x) - 1 - DEC_C) // 3 + 1)
    xp = np.concatenate([np.zeros(len(DEC_H), np.int64), x])
    full = np.convolve(xp, DEC_H)                     # full[k] = sum_j h[j] xp[k - j]
    idx = len(DEC_H) + 3 * np.arange(nout) + DEC_C   # xp index of x[3m + 33]
    acc = full[idx]
    y = (acc + (1 << (DEC_SCALE - 1))) >> DEC_SCALE
    return np.clip(y, -(1 << 15), (1 << 15) - 1)


def rails(i12, q12):
    """Rail bit per 20 MS/s sample m: any of input samples 3m, 3m+1, 3m+2 at the rails (|v| >= 2047)."""
    r = (np.abs(np.asarray(i12)) >= RAIL) | (np.abs(np.asarray(q12)) >= RAIL)
    n = len(r) // 3 * 3
    g = r[:n].reshape(-1, 3).any(axis=1)
    return g


def detector(yr, yi, floor_k=FLOOR_K, block=FLOOR_BLOCK, nblk=FLOOR_NBLK):
    """Streaming detector over y (index N). Returns dict of per-N arrays and the candidate list [(t, c64re, c64im)].

    prod_N = y[N-16] conj(y[N]); pw_N = |y[N]|^2; C_N, P_N = sums over N-47..N (so C_N = c[N-63] of model.py).
    metric: 25 |C|^2 > 16 P^2 after both are shifted right by max(0, bitlen(P) - 17) (C clamped to 18 bits).
    power: 8 P_N > K floor_N, floor_N = min of P over the previous 8 blocks of 16384 samples. Block 0 (warm-up) is
    never used, so detection starts in block 9 (7.4 ms after reset).
    A run of 32 good samples ending at N gives candidate t = N - 94 (model.py's run start, in its c index).
    """
    yr = np.asarray(yr, dtype=np.int64); yi = np.asarray(yi, dtype=np.int64)
    n = len(yr)
    dr = np.concatenate([np.zeros(LAG, np.int64), yr[:-LAG]]) if n > LAG else np.zeros(n, np.int64)
    di = np.concatenate([np.zeros(LAG, np.int64), yi[:-LAG]]) if n > LAG else np.zeros(n, np.int64)
    pre = dr * yr + di * yi
    pim = di * yr - dr * yi
    pw = yr * yr + yi * yi

    def msum(v, w):
        cs = np.concatenate([[0], np.cumsum(v)])
        k = np.arange(1, n + 1)
        return cs[k] - cs[np.maximum(0, k - w)]
    Cr, Ci, P = msum(pre, WIN), msum(pim, WIN), msum(pw, WIN)
    # normalisation and squared comparison (exact integers; the gateware does the same with 18-bit operands)
    blen = np.array([int(v).bit_length() for v in P])
    sh = np.maximum(0, blen - DET_NORM)
    ps = P >> sh
    lim = (1 << 17) - 1
    cs_r = np.clip(Cr >> sh, -lim, lim)
    cs_i = np.clip(Ci >> sh, -lim, lim)
    metric = 25 * (cs_r * cs_r + cs_i * cs_i) > 16 * ps * ps
    # noise floor
    nb = (n + block - 1) // block
    floor = np.full(n, -1, np.int64)                  # -1: none yet
    bmin = [int(P[b * block:(b + 1) * block].min()) for b in range(nb)]
    for b in range(1 + nblk, nb):                      # block 0's minimum includes the FIR/sum warm-up
        floor[b * block:(b + 1) * block] = min(bmin[b - nblk:b])
    power = (floor >= 0) & (8 * P > floor_k * np.maximum(floor, 0))
    good = metric & power
    C64r, C64i = msum(Cr, 64), msum(Ci, 64)
    cands = []
    run = 0
    for N in range(n):
        if good[N]:
            run += 1
            if run == HOLD:
                t = N - 94
                L = N + CFO_DELAY
                if L < n:
                    cands.append((t, int(C64r[L]), int(C64i[L])))
        else:
            run = 0
    return dict(C_re=Cr, C_im=Ci, P=P, floor=floor, good=good, metric=metric, power=power), cands


# ---------------------------------------------------------------------------------------------------- FFT64
# amaranth_dsp.fft.Fft(64, 17): the existing streaming mixed-radix FFT (radices 4, 4, 4, twiddles with 16 fraction
# bits, 2 guard bits, unscaled: 23-bit output). Inputs here are at most 17-bit (S = LTF1 + LTF2 of 16-bit samples).
FFT_IN = 17


def fft64(xr, xi):
    """Bit-exact model of Fft(64, 17): natural-order bins."""
    o = fft_golden([(int(a), int(b)) for a, b in zip(xr, xi)], width=FFT_IN)
    return np.array([v[0] for v in o], np.int64), np.array([v[1] for v in o], np.int64)


# ---------------------------------------------------------------------------------------------------- Viterbi
def _vit_tables():
    out = np.zeros((64, 2, 2), np.int64)
    for st in range(64):
        for b in range(2):
            reg = (b << 6) | st
            out[st, b] = (1 - 2 * (bin(reg & fm.G0).count("1") & 1), 1 - 2 * (bin(reg & fm.G1).count("1") & 1))
    return out


VIT_OUT = _vit_tables()


def _wrap(v):
    v &= (1 << VIT_MW) - 1
    return v - (1 << VIT_MW) if v & (1 << (VIT_MW - 1)) else v


class Viterbi:
    """The gateware Viterbi (amaranth_dsp.viterbi): soft pairs in, bits out, sliding traceback.

    Path metrics in 16-bit wrapping arithmetic (decisions compare wrapped differences: identical to exact integers
    while the spread stays below 2^15). Butterfly j: predecessors 2j, 2j+1 -> states j (input 0) and j + 32
    (input 1); decision = 1 when the odd predecessor is strictly better (ties: even). Every VIT_L steps, once
    VIT_D + VIT_L steps are stored, a traceback from state 0 runs back VIT_D steps and outputs the VIT_L oldest
    undecided bits. At the end: traceback from state 0 (terminated) or from the best state (first on ties,
    metrics compared relative to state 0) over everything not yet output."""

    def __init__(self):
        self.pm = [0] + [-VIT_INIT] * 63
        self.dec = []                 # decision words (64-bit ints), one per step
        self.out = []
        self.done_upto = 0            # steps whose bits are already output

    def step(self, a, b):
        new = [0] * 64
        word = 0
        for j in range(32):
            p0, p1 = 2 * j, 2 * j + 1
            for inp, s in ((0, j), (1, j + 32)):
                c0 = _wrap(self.pm[p0] + a * VIT_OUT[p0, inp, 0] + b * VIT_OUT[p0, inp, 1])
                c1 = _wrap(self.pm[p1] + a * VIT_OUT[p1, inp, 0] + b * VIT_OUT[p1, inp, 1])
                if _wrap(c1 - c0) > 0:
                    new[s] = c1; word |= 1 << s
                else:
                    new[s] = c0
        self.pm = new
        self.dec.append(word)
        n = len(self.dec)
        if n - self.done_upto == VIT_D + VIT_L:
            self._traceback(0, n, VIT_D, VIT_L)

    def _traceback(self, st, n, skip, nout):
        bits = []
        for k in range(n - 1, n - 1 - skip - nout, -1):
            if k < n - skip:
                bits.append(st >> 5)
            bit = (self.dec[k] >> st) & 1
            st = 2 * (st & 31) + bit
        self.out.extend(reversed(bits))
        self.done_upto += nout

    def finish(self, terminated):
        n = len(self.dec)
        if terminated:
            st = 0
        else:
            ref = self.pm[0]
            best, st = None, 0
            for s in range(64):
                d = _wrap(self.pm[s] - ref)
                if best is None or d > best:
                    best, st = d, s
        self._traceback(st, n, 0, n - self.done_upto)
        return np.array(self.out, np.uint8)


def viterbi_bits(soft, terminated=True):
    v = Viterbi()
    for i in range(len(soft) // 2):
        v.step(int(soft[2 * i]), int(soft[2 * i + 1]))
    return v.finish(terminated)


def crc8_ok(bits):
    return bool(np.array_equal(fm.crc8_htsig(bits[:34]), bits[34:42]))


# ---------------------------------------------------------------------------------------------------- frame processor
@dataclass
class Rec:
    t: int                          # candidate (20 MS/s index)
    t_ltf: int = 0
    i1: int = 0
    inc: int = 0                    # total derotation increment per 20 MS/s sample (32-bit phase)
    cfo20: int = 0                  # CFO, 20 Hz units (record word 1)
    snr_q: int = 0                  # 0.25 dB units, signed 8-bit
    rate: int = 0
    length: int = 0
    parity_ok: bool = False
    sig_ok: bool = False
    fmt: str = ""
    ht: dict | None = None
    ht_crc_ok: bool = False
    H: np.ndarray = field(default_factory=lambda: np.zeros((52, 2), np.int64))   # gateware units
    csi_exp: int = 0
    mean_log: int = 0               # log2 mean |H|, 8.8
    clipped_ltf: bool = False
    clipped: bool = False
    psdu: bytes | None = None
    fcs_ok: bool = False
    nbytes: int = 0
    end: int = 0
    emit: bool = False              # sig_ok and passed the record gate and the rate limiter: a record is sent
    drop: str = ""                  # "gate" / "cfo" / "limit" for a sig_ok frame that was not sent
    dbg: dict = field(default_factory=dict)


class Processor:
    """Per-frame arithmetic. y: (yr, yi) int arrays at 20 MS/s; rail: bool array (same index)."""

    def __init__(self, yr, yi, rail, chan=0):
        self.yr = np.asarray(yr, np.int64); self.yi = np.asarray(yi, np.int64)
        self.rail = np.asarray(rail, bool)
        self.n = len(self.yr)
        self.chan = chan
        self.trace = []                 # (name, value) of intermediate results, for the gateware tests

    # --- buffer read with derotation: z[n] = y[t + n] e^{j n inc}
    def fetch(self, t, n0, cnt, inc):
        idx = t + n0 + np.arange(cnt)
        ok = (idx >= 0) & (idx < self.n)
        yr = np.where(ok, self.yr[np.clip(idx, 0, self.n - 1)], 0)
        yi = np.where(ok, self.yi[np.clip(idx, 0, self.n - 1)], 0)
        ph = ((n0 + np.arange(cnt, dtype=np.int64)) * (inc & 0xFFFFFFFF)) & 0xFFFFFFFF
        cos, sin = nco(ph)
        zr = (yr * cos - yi * sin + (1 << 15)) >> 16
        zi = (yr * sin + yi * cos + (1 << 15)) >> 16
        lim = (1 << 15) - 1
        return np.clip(zr, -lim - 1, lim), np.clip(zi, -lim - 1, lim)

    def process(self, t, c64re, c64im):
        r = Rec(t=t)
        d = r.dbg
        if t + 400 + 160 > self.n:            # end of the stream (model.py returns None here too)
            return None
        # ---- coarse CFO
        ang_c = angle_of(c64re, c64im)
        inc_c = s32(ang_c) >> 4                 # phase per sample, applied as e^{+j n inc}
        d["inc_c"] = inc_c
        # ---- LTF timing: xc[i] = |sum_n z[i+n] c[n]|, z coarse-derotated
        zr, zi = self.fetch(t, 0, 400, inc_c)
        xc = np.zeros(XC_POS, np.int64)
        for i in range(XC_POS):
            ar = int(np.dot(zr[i:i + 64], LTF_RE) - np.dot(zi[i:i + 64], LTF_IM))
            ai = int(np.dot(zr[i:i + 64], LTF_IM) + np.dot(zi[i:i + 64], LTF_RE))
            xc[i] = cordic(ar >> XC_SHIFT, ai >> XC_SHIFT, 0, False)[0]
        pair = xc[:XC_POS - 64] + xc[64:]
        i1 = int(np.argmax(pair))               # first maximum, as np.argmax in model.py
        d["xc"] = xc; d["i1"] = i1
        r.i1 = i1
        t1 = i1 - BACKOFF
        if t1 < 0:
            return None
        # ---- fine CFO: GI2 + LTF1 against LTF2 (lag 64), coarse-derotated
        g = min(32, i1)
        a_r, a_i = zr[i1 - g:i1 + 64], zi[i1 - g:i1 + 64]
        b_r, b_i = zr[i1 - g + 64:i1 + 128], zi[i1 - g + 64:i1 + 128]
        fr_ = int(np.dot(a_r, b_r) + np.dot(a_i, b_i))
        fi_ = int(np.dot(a_i, b_r) - np.dot(a_r, b_i))
        ang_f = angle_of(fr_, fi_)
        inc = (inc_c + (s32(ang_f) >> 6)) & 0xFFFFFFFF
        r.inc = inc
        d["inc"] = inc
        # CFO in 20 Hz units: cfo = -inc_signed * 20e6 / 2^32 Hz -> -inc * 1e6 / 2^32 units, rounded half up
        r.cfo20 = sat(-((s32(inc) * 1_000_000 + (1 << 31)) >> 32), 16)
        r.t_ltf = t + t1
        # ---- LTF: S = LTF1 + LTF2, D = LTF1 - LTF2 (time domain), FFT both
        lr, li = self.fetch(t, t1, 128, inc)
        Sr, Si = lr[:64] + lr[64:], li[:64] + li[64:]
        Dr, Di = lr[:64] - lr[64:], li[:64] - li[64:]
        YSr, YSi = fft64(Sr, Si)
        YDr, YDi = fft64(Dr, Di)
        u = USED_K % 64
        Hr = YSr[u] * LTF_USED
        Hi = YSi[u] * LTF_USED
        r.H = np.stack([Hr, Hi], 1)
        s2 = int(np.sum(YSr[u] ** 2 + YSi[u] ** 2))
        d2 = int(np.sum(YDr[u] ** 2 + YDi[u] ** 2))
        # SNR = 10 log10(sum|S|^2 / (2 sum|D|^2)) in 0.25 dB units: 40 log10(2) = 12.0412 per octave
        if d2 == 0:
            r.snr_q = 127
        else:
            dl = log2_fix(s2) - log2_fix(2 * d2)
            r.snr_q = sat((dl * 12330 + (1 << 19)) >> 20, 8)
        nb = max(max(nbits_signed(v) for v in Hr), max(nbits_signed(v) for v in Hi))
        eh = max(0, nb - (H18 - 1))
        r.csi_exp = max(0, nb - 11)
        h18r, h18i = Hr >> eh, Hi >> eh
        w = (h18r * h18r + h18i * h18i) >> 16          # |H18|^2 >> 16, <= 19 bits
        sw = eh + 6                                     # W = Y conj(H18) >> sw
        ss = int(w.max()).bit_length() + 4               # soft = -Re(rotated W) >> ss, saturated to 8 bits
        d.update(eh=eh, sw=sw, ss=ss, s2=s2, d2=d2)
        # mean |H|: CORDIC magnitudes of H (24-bit), log2 in 8.8 minus log2(52 K)
        msum = 0
        for hr, hi in zip(Hr, Hi):
            msum += cordic(int(hr), int(hi), 0, False)[0]
        r.mean_log = max(0, min(0xFFFF, (log2_fix(msum) >> 2) - MEANLOG_OFF)) if msum > 0 else 0
        self._frame = dict(h18r=h18r, h18i=h18i, w=w, sw=sw, ss=ss)

        # ---- clip flag of the LTF window
        l0 = max(0, r.t_ltf - 32)
        r.clipped_ltf = bool(self.rail[l0:r.t_ltf + 128].any())

        # ---- L-SIG
        s0 = t1 + 128 + 16
        W0 = self._wsym(t, s0, inc)
        soft, sgn, ph0 = self._equalise(W0, PILOT_POL[0], True, imag=False)
        bits = viterbi_bits(soft[PERM48], True)
        d["sig_bits"] = bits
        ok, pok, rate, length = fm.parse_signal(bits)
        r.sig_ok, r.parity_ok, r.rate, r.length = bool(ok), bool(pok), rate, length
        if not r.sig_ok:
            r.end = t + s0 + 64
            return r
        nsym = -(-(16 + 8 * length + 6) // NDBPS[rate])
        r.end = t + s0 + 64 + 80 * nsym
        end2 = max(r.end, t + 400)
        r.clipped = bool(self.rail[t:end2].any())
        s1 = s0 + 80
        r.fmt = "legacy"
        if rate == 6:
            # format test on the symbol after L-SIG. Departure from model.py: the QBPSK statistic and the L-SIG
            # phase are |H|^2-weighted (W = Y conj H instead of Y / H): no divider; see WIFI_NOTES.
            W1 = self._wsym(t, s1, inc)
            R1 = [cordic(int(W1[k][0]), int(W1[k][1]), (-ph0) & 0xFFFFFFFF, True) for k in DIDX]
            ire = sum((x >> 14) ** 2 for x, _, _ in R1)
            iim = sum((y >> 14) ** 2 for _, y, _ in R1)
            rl = abs(sum((1 if x > 0 else -1 if x < 0 else 0) * s for (x, _, _), s in zip(R1, sgn)))
            d.update(ire=ire, iim=iim, rl=rl)
            if iim > 2 * ire:
                W2 = self._wsym(t, s1 + 80, inc)
                sa, _, _ = self._equalise(W1, PILOT_POL[1], False, imag=True)
                sb, _, _ = self._equalise(W2, PILOT_POL[2], False, imag=True)
                hb = viterbi_bits(np.concatenate([sa[PERM48], sb[PERM48]]), True)
                crc = crc8_ok(hb)
                r.ht = {"crc_ok": crc, "mcs": int(sum(int(hb[i]) << i for i in range(7))), "cbw40": int(hb[7]),
                        "length": int(sum(int(hb[8 + i]) << i for i in range(16))),
                        "sgi": int(hb[31]), "stbc": int(hb[28]) | (int(hb[29]) << 1)}
                r.ht_crc_ok = crc
                if crc:
                    r.fmt = "ht"
                    return r
            if rl >= 39:                                 # model.py: rl / 48 > 0.8
                r.fmt = "he"
                return r
        if rate in (6, 9):
            self._data(r, t, s1, inc, nsym)
        return r

    def _wsym(self, t, start, inc):
        """FFT of z[start..start+63] and W[k] = (Y[k] conj(H18[k])) >> sw (saturated) for the 52 used k."""
        f = self._frame
        zr, zi = self.fetch(t, start, 64, inc)
        Yr, Yi = fft64(zr, zi)
        u = USED_K % 64
        yr, yi = Yr[u], Yi[u]
        wr = (yr * f["h18r"] + yi * f["h18i"]) >> f["sw"]
        wi = (yi * f["h18r"] - yr * f["h18i"]) >> f["sw"]
        return np.stack([np.clip(wr, -WN_SAT, WN_SAT), np.clip(wi, -WN_SAT, WN_SAT)], 1)

    def _equalise(self, W, pol, track_slope, imag):
        """Pilot phase (+ slope), rotate the 48 data W by -(ph + slope k), soft = -Re (or -Im) >> ss, 8-bit.
        Returns (soft in DATA_K order, sign of Re of the rotated W (-1/0/1), ph)."""
        f = self._frame
        pv = PILOT_VAL * pol
        sr = int(sum(int(W[p][0]) * int(v) for p, v in zip(PIDX, pv)))
        si = int(sum(int(W[p][1]) * int(v) for p, v in zip(PIDX, pv)))
        ph = cordic(sr, si, 0, False)[2]                 # |sum| < 2^30: no normalisation needed
        slope = 0
        if track_slope:
            num = 0; den = 0
            for p, v, k in zip(PIDX, pv, PILOT_K):
                ap = cordic(int(W[p][0]) * int(v), int(W[p][1]) * int(v), 0, False)[2]
                rp = s32(ap - ph)
                wp = int(f["w"][p])
                num += wp * rp * int(k)
                den += wp * int(k) * int(k)
            slope = sat(_div_trunc(num, den), 32) if den else 0
        soft = np.zeros(48, np.int64)
        sgn = np.zeros(48, np.int64)
        for n, k in enumerate(DATA_K):
            j = DIDX[n]
            phi = (ph + slope * int(k)) & 0xFFFFFFFF
            x, y, _ = cordic(int(W[j][0]), int(W[j][1]), (-phi) & 0xFFFFFFFF, True)
            v = -(y if imag else x)
            soft[n] = sat(v >> f["ss"], SOFT_BITS)
            sgn[n] = 1 if x > 0 else -1 if x < 0 else 0
        self._last_slope = slope
        self.trace.append(("ph", ph)); self.trace.append(("slope", slope))
        return soft, sgn, ph

    def _data(self, r, t, s1, inc, nsym):
        rate = r.rate
        cr = (1, 2) if rate == 6 else (3, 4)
        v = Viterbi()
        pend = []
        for n in range(nsym):
            W = self._wsym(t, s1 + 80 * n, inc)
            soft, _, _ = self._equalise(W, PILOT_POL[(n + 1) % 127], True, imag=False)
            s = list(soft[PERM48])
            if cr == (1, 2):
                pend += s
            else:                                         # 3/4: A0 B0 A1 B2 kept of A0 B0 A1 B1 A2 B2
                for q in range(0, 48, 4):
                    a0, b0, a1, b2 = s[q:q + 4]
                    pend += [a0, b0, a1, 0, 0, b2]
            while len(pend) >= 2:
                v.step(int(pend[0]), int(pend[1])); pend = pend[2:]
        bits = v.finish(False)
        nbits = 16 + 8 * r.length
        bits = bits[:nbits]
        s = np.zeros(nbits, np.uint8)
        s[:7] = bits[:7]
        for i in range(7, nbits):
            s[i] = s[i - 4] ^ s[i - 7]
        dbits = bits ^ s
        psdu = fm.bits_to_bytes(dbits[16:16 + 8 * r.length])
        r.psdu = psdu
        r.nbytes = r.length
        crc = 0xFFFFFFFF
        for b in dbits[16:16 + 8 * r.length]:
            crc = (crc >> 1) ^ 0xEDB88320 if (crc ^ int(b)) & 1 else crc >> 1
        r.fcs_ok = r.length >= 4 and crc == CRC_MAGIC


MEANLOG_OFF = int(round(math.log2(52 * CORDIC_K) * 256))


def _div_trunc(n, d):
    q = abs(n) // abs(d)
    return q if (n >= 0) == (d > 0) else -q


# ---------------------------------------------------------------------------------------------------- whole receiver
def snr_pass(r: Rec, min_snr=MIN_SNR_Q):
    """The SNR half of the record gate: plausible L-SIG and SNR >= min_snr (signed, 0.25 dB). min_snr 0 = off."""
    min_snr = s8(min_snr)
    if min_snr == 0:
        return True
    return r.parity_ok and r.rate in NDBPS and r.length >= MIN_LEN and r.snr_q >= min_snr


def cfo_pass(r: Rec, max_cfo=MAX_CFO_Q):
    """The CFO half of the record gate: |cfo20| <= max_cfo << 7 (max_cfo unsigned 8-bit, 2.56 kHz). 0 = off."""
    max_cfo &= 0xFF
    return max_cfo == 0 or abs(s16(r.cfo20)) <= (max_cfo << 7)


def gate_drop(r: Rec, min_snr=MIN_SNR_Q, max_cfo=MAX_CFO_Q):
    """The record gate (WIFI_NOTES "Record gate"): (plausible L-SIG and SNR and |CFO|) or a good FCS.
    Returns "" (passes), "gate" (stopped by the SNR half) or "cfo" (SNR half passed, stopped by the CFO half): the
    two status counters are disjoint."""
    if r.fcs_ok:
        return ""
    if not snr_pass(r, min_snr):
        return "gate"
    if not cfo_pass(r, max_cfo):
        return "cfo"
    return ""


def gate_pass(r: Rec, min_snr=MIN_SNR_Q, max_cfo=MAX_CFO_Q):
    return gate_drop(r, min_snr, max_cfo) == ""


def s16(v):
    v &= 0xFFFF
    return v - 65536 if v & 0x8000 else v


def s8(v):
    v &= 0xFF
    return v - 256 if v & 0x80 else v


class Limiter:
    """At most n records per window of 2^w samples of t_ltf (24-bit). n = 0: off."""

    def __init__(self, n=LIM_N, w=LIM_W):
        self.n, self.w = n & 0xFF, min(w, LIM_W_MAX)
        self.win, self.cnt = None, 0

    def take(self, t_ltf):
        if self.n == 0:
            return True
        win = (t_ltf & 0xFFFFFF) >> self.w
        if win != self.win:
            self.win, self.cnt = win, 0
        if self.cnt < self.n:
            self.cnt += 1
            return True
        return False


def receiver(i12, q12, inc, floor_k=FLOOR_K, chan=0, front=None, block=FLOOR_BLOCK, nblk=FLOOR_NBLK,
             min_snr=MIN_SNR_Q, lim_n=LIM_N, lim_w=LIM_W, max_cfo=MAX_CFO_Q):
    """Run the gateware model over a 60 MS/s int stream from reset. Returns (records, front).

    Every processed candidate is in the list; the ones with `emit` set are the records the gateware sends
    (sig_ok, then the record gate, then the rate limiter; `drop` says which one stopped a sig_ok frame)."""
    if front is None:
        mi, mq = mix(i12, q12, inc)
        yr, yi = decimate(mi), decimate(mq)
        rail = rails(i12, q12)[:len(yr)]
        det, cands = detector(yr, yi, floor_k, block, nblk)
        front = dict(yr=yr, yi=yi, rail=rail, det=det, cands=cands)
    proc = Processor(front["yr"], front["yi"], front["rail"], chan)
    lim = Limiter(lim_n, lim_w)
    recs, busy = [], None
    for t, cr, ci in front["cands"]:
        if busy is not None and t < busy:
            continue
        r = proc.process(t, cr, ci)
        if r is None:
            continue
        busy = r.end if r.sig_ok else t + 320
        if r.sig_ok:
            r.drop = gate_drop(r, min_snr, max_cfo)
            if r.drop:
                pass
            elif not lim.take(r.t_ltf):
                r.drop = "limit"
            else:
                r.emit = True
        recs.append(r)
    return recs, front


# ---------------------------------------------------------------------------------------------------- record words
def word(kind, payload):
    return (SRC_WIFI << 26) | (kind << 24) | (payload & 0xFFFFFF)


def record_words(r: Rec, chan=0, ts_base=0):
    """The source-53 record of a frame that passed L-SIG (WIFI_NOTES "CSI record as packet words")."""
    assert r.sig_ok
    w = [word(0, (3 * r.t_ltf + ts_base) & 0xFFFFFF),
         word(1, ((r.cfo20 & 0xFFFF) << 8) | (r.snr_q & 0xFF)),
         word(1, (RATE_NIBBLE[r.rate] << 20) | ((r.length & 0xFFF) << 8) | (FMT_CODE[r.fmt] << 6)
              | (int(r.parity_ok) << 5) | (int(r.clipped_ltf) << 4) | (int(r.clipped) << 3) | (chan & 7))]
    if r.fmt == "ht" and r.ht:
        h = r.ht
        w.append(word(1, (h["mcs"] << 17) | (h["cbw40"] << 16) | (h["stbc"] << 14) | (h["sgi"] << 13) | (int(h["crc_ok"]) << 12)
                      | (h.get("aggregation", 0) << 11) | (h.get("fec", 0) << 10) | (h.get("not_sounding", 0) << 9)
                      | (h.get("smoothing", 0) << 8) | (h.get("ness", 0) << 6)))   # [11:6]: WifiApRx(htsig=True) only
    else:
        w.append(word(1, 0))
    w.append(word(1, (r.csi_exp << 20) | (2 << 16) | (r.mean_log & 0xFFFF)))
    for hr, hi in r.H:
        w.append(word(1, (((int(hr) >> r.csi_exp) & 0xFFF) << 12) | ((int(hi) >> r.csi_exp) & 0xFFF)))
    hdr = r.fcs_ok and r.psdu is not None
    if hdr:
        b = bytes(r.psdu[:24]).ljust(24, b"\0")
        for q in range(0, 24, 3):
            w.append(word(1, b[q] | (b[q + 1] << 8) | (b[q + 2] << 16)))
    w.append(word(2, (int(r.fcs_ok) << 23) | (int(hdr) << 22) | (r.nbytes & 0xFFFF)))
    return w


def emitted_words(recs, chan=0, ts_base=0):
    """All record words the gateware sends for `recs` (status records excluded: their timing is not modelled)."""
    return [w for r in recs if r.emit for w in record_words(r, chan=chan, ts_base=ts_base)]


STAT_NAMES = ("gated", "limited", "ovf", "cand_drops", "frames", "cfo_gated")   # index 5 added with the CFO gate


def status_words(counts):
    """A status record: one kind-3 word per counter, [23:21] index (STAT_NAMES), [15:0] the 16-bit counter."""
    return [word(3, (k << 21) | (counts[n] & 0xFFFF)) for k, n in enumerate(STAT_NAMES)]
