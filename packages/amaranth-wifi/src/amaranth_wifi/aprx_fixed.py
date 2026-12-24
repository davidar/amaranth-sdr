"""Bit-exact fixed-point model of the streaming 802.11 OFDM receiver for the access point (aprx.py).

This file is the specification aprx.py is tested against, word for word (Verilator, amaranth_wifi/vaprx/). It reuses
the arithmetic of the CSI receiver's model (fixed.py: mixer, third-band decimator, detector sums, CORDIC,
FFT64, W = Y conj(H18)) and changes what a real-time receiver needs changed. APRX_NOTES.md has the design, the word
format and the measurements; IEEE Std 802.11-2024 clause 17 (OFDM PHY) is the standard behind every table here.

Differences from fixed.py (the CSI receiver), each because of latency or sensitivity:
  * detector: metric threshold 25 |C|^2 > T P^2 with T = 1 << thr_sh (reset T = 4, |C|/P > 0.4) and power gate
    K = 20 (reset): txsweep.py's tuned acquisition (det_thr 0.4, pwr_k 1.5 x p10 = K 19.4 against the min-of-blocks floor).
  * LTF timing: correlation with a three-level (-1/0/+1 per axis) copy of conj(LTF) over positions XC0..XC0+XCN-1 =
    32..319 (pairs xc[i] + xc[i + 64] for i in 32..255), computed by 32 adder lanes as the samples arrive. fixed.py
    correlates with the 16-bit LTF over 0..336 after the fact. No multiplier; the fine CFO then reads z up to
    i1 + 127 (ZN = 447), so acquisition is done about 130 samples after LTF1 starts.
  * symbol phase: per-symbol common phase from the four pilots, each first rotated by the predicted slope; the slope
    (timing drift across subcarriers) is predicted from the CFO (clause 17.3.9.5/17.3.9.6: transmit carrier and symbol
    clock come from the same reference), slope_s = e (7 + 5 s), e = round(-inc sfo_k / 2^24), with sfo_k =
    round(5 MHz / f_c x 2^24) set by the host for the channel. No per-symbol pilot slope fit (txsweep: it costs
    1.5 dB at 4-5 dB SNR with four pilots).
  * all eight legacy rates: max-log Gray demapping per axis (QPSK, 16-QAM, 64-QAM) with |H18|^2-scaled thresholds.
  * the Viterbi decoder runs only to the end of the tail bits (16 + 8 LENGTH + 6 steps) and traces back from state 0
    there (the tail flushes the encoder; pad bits are not needed); window 64, chunks of 64 (amaranth_dsp
    viterbi_golden with out_len 64).
  * an acquisition gate: a candidate whose LTF SNR is below acq_min (reset 4 = 1 dB) is dropped before L-SIG, so that
    noise rarely produces an L-SIG that passes parity and blinds the receiver for its LENGTH.

Channel-state reports (WifiApRx(csi=True), APRX_NOTES "Channel-state reports"): every frame whose L-SIG passed
yields the record of the former CSI receiver (fixed.record_words, source 53 by default) built from this receiver's
own LTF estimate H, through fixed.py's record gate and rate limiter (csi_select, csi_words). What differs from the
CSI receiver's record is listed at csi_rec.

Units are fixed.py's: 32-bit phase, y = 8 x ADC at 20 MS/s, index m of y = input sample 3m from reset.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import fixed as fx
from . import model as fm
from amaranth_dsp.viterbi import viterbi_golden

# ------------------------------------------------------------------------------------------------- constants
SRC_AP = 52                         # default 6-bit source tag of the receiver's words (WifiApRx(source=))
CMD_AP = 0x41                       # default command opcode of this receiver (WifiApRx(opcode=); the CSI receiver: 0x40)

THR_SH = 2                          # metric: 25 |C|^2 > (P^2 << thr_sh): 2 -> |C|/P > 0.4; 4 -> 0.8 (fixed.py's)
FLOOR_K = 20                        # power gate 8 P > K floor (fixed.py: 52)
ACQ_MIN = 4                         # acquisition gate: LTF SNR >= 1 dB (0.25 dB units, signed); -128 = off
BACKOFF = 4                         # FFT window this many samples into the cyclic prefix
XC0, XCN, LANES = 32, 288, 32       # correlation positions XC0 .. XC0 + XCN - 1, 32 per chunk
ZN = XC0 + XCN - 1 + 128            # z[0 .. ZN-1] needed (447: fine CFO of the last position reads z[i1 + 127])
assert XCN % LANES == 0
SFO_SH = 24
SFO_K_CH1 = 34779                   # round(5e6 / 2412e6 x 2^24): Wi-Fi channel 1
VIT_W, VIT_L = 64, 64
BUF_BITS = 11                       # sample buffer 2048 x (32 + rail)
SOFT_ADJ = {1: 0, 2: 0, 4: 1, 6: 2}   # soft shift relief per modulation (bits per subcarrier)
C16 = 8533                          # 16 x 2 K 512 / sqrt(10): 16-QAM threshold (level 2) per unit w
C64 = 8327                          # 16 x 4 K 512 / sqrt(42): 64-QAM threshold (level 4) per unit w
STAT_NAMES = ("frames", "fcs_ok", "sig_fail", "weak", "cand_drops", "trunc", "ovf", "ht", "snr_gated", "cfo_gated")
N_STAT = len(STAT_NAMES)              # words 8, 9: [20] = 1, [23:21] = index - 8
# candidate gate (tested after the acquisition gate, before L-SIG): 0 = off. The receiver's own reset is off; the
# access point (ap.py, CMD_WIFI_AP field 15) resets it to the CSI receiver's record gate values, 6 dB and 125.44 kHz.
GATE_SNR_Q = 0                        # minimum LTF SNR, signed, 0.25 dB units
GATE_CFO_Q = 0                        # maximum |CFO|, 2.56 kHz units (128 x the 20 Hz cfo20 units)
AP_GATE_SNR_Q = 24                    # 6 dB  (fixed.MIN_SNR_Q)
AP_GATE_CFO_Q = 49                    # 125.44 kHz  (fixed.MAX_CFO_Q)
STAT_PERIOD_BITS = 20

LTF_QR = np.where(np.abs(fx.LTF_RE) < 1000, 0, np.sign(fx.LTF_RE)).astype(np.int64)   # three-level conj(LTF)
LTF_QI = np.where(np.abs(fx.LTF_IM) < 1000, 0, np.sign(fx.LTF_IM)).astype(np.int64)

RATE_PARAMS = {r: fm.rate_params(r) for r in fx.NDBPS}          # (bpsc, cr, ncbps, ndbps)
INV = {}                                                        # deinterleave write address of received index j
for _r, (_b, _cr, _nc, _nd) in RATE_PARAMS.items():
    _p = fm.interleave_perm(_nc, _b)
    _inv = np.zeros(_nc, np.int64)
    _inv[_p] = np.arange(_nc)
    INV[(_nc, _b)] = _inv
NIB_RATE = {v: k for k, v in fx.RATE_NIBBLE.items()}


def s24(v):
    v &= 0xFFFFFF
    return v - (1 << 24) if v & (1 << 23) else v


def sfo_k_for(fc_hz):
    return int(round(5e6 / fc_hz * (1 << SFO_SH)))


# ------------------------------------------------------------------------------------------------- vector CORDIC
_ATAN = np.array(fx.CORDIC_ATAN, np.int64)
M32 = 0xFFFFFFFF


def cordic_vec(x, y, z, rotate):
    """fx.cordic on int64 arrays (same pre-rotation, floor shifts, 20 iterations)."""
    x = np.array(x, np.int64, copy=True); y = np.array(y, np.int64, copy=True)
    z = np.array(z, np.int64, copy=True) & M32
    x, y, z = np.broadcast_arrays(x, y, z)
    x = x.copy(); y = y.copy(); z = z.copy()
    if not rotate:
        neg = x < 0
        x = np.where(neg, -x, x); y = np.where(neg, -y, y); z = np.where(neg, (z + (1 << 31)) & M32, z)
        for i, a in enumerate(_ATAN):
            d = y < 0
            nx = np.where(d, x - (y >> i), x + (y >> i))
            ny = np.where(d, y + (x >> i), y - (x >> i))
            z = np.where(d, (z - a) & M32, (z + a) & M32)
            x, y = nx, ny
        return x, y, z
    zs = np.where(z & (1 << 31), z - (1 << 32), z)
    flip = (zs > (1 << 30)) | (zs < -(1 << 30))
    x = np.where(flip, -x, x); y = np.where(flip, -y, y); z = np.where(flip, (z + (1 << 31)) & M32, z)
    for i, a in enumerate(_ATAN):
        d = (z & (1 << 31)) == 0                     # s32(z) >= 0
        nx = np.where(d, x - (y >> i), x + (y >> i))
        ny = np.where(d, y + (x >> i), y - (x >> i))
        z = np.where(d, (z - a) & M32, (z + a) & M32)
        x, y = nx, ny
    return x, y, z


# ------------------------------------------------------------------------------------------------- build options
# Resource trades, off by default (APRX_NOTES "Build options"). rotator="mult" (aprxrot.py): the CORDIC's three jobs
# on three smaller units. Rotation = complex multiply by a 1024-entry sine/cosine table at the CORDIC's gain K
# (rot_table); angles = the same CORDIC run serially (fx.angle_of, unchanged); magnitudes = max(L, L - L/8 + S/2)
# (mag_approx).
ROTATORS = ("cordic", "mult")
ROT_BITS = 10                       # table index: the phase rounded to 10 bits
ROT_N = 1 << ROT_BITS
ROT_TW = 18                         # table entries signed 18-bit (one DSP48 B input)
ROT_SH = 16                         # entries are round(K 2^16 cos), K = the 20-iteration CORDIC gain
ROT_COS = [int(round(fx.CORDIC_K * (1 << ROT_SH) * math.cos(2 * math.pi * k / ROT_N))) for k in range(ROT_N)]
ROT_SIN = [int(round(fx.CORDIC_K * (1 << ROT_SH) * math.sin(2 * math.pi * k / ROT_N))) for k in range(ROT_N)]
MAG_GAIN = 0.99383                  # mean of mag_approx over the angle (aprxrot.MagApprox)
MEANLOG_OFF_MAG = int(round(math.log2(52 * MAG_GAIN) * 256))   # fx.MEANLOG_OFF for the approximate magnitudes

# max_rate: the highest legacy rate decoded (default 54 = all). A frame whose L-SIG names a higher rate is reported
# (header, end timestamp, EOF bit 12 "above max_rate", no bytes) and the receiver stays busy for its air time. The
# Viterbi decoder folds to VIT_ACS[max_rate] add-compare-selects per clock (64 / ACS clocks per trellis step: at
# most 384 of the 480 clocks per symbol), the demapper keeps only the modulations up to max_rate.
MAX_RATES = (6, 9, 12, 18, 24, 36, 48, 54)
VIT_ACS = {54: 64, 48: 32, 36: 32, 24: 16, 18: 16, 12: 8, 9: 8, 6: 4}


def rot_table(x, y, z):
    """aprxrot.TableRotator on int64 arrays: K (x + jy) e^{jz} with the table's rounded phase, floor >> 16."""
    x = np.asarray(x, np.int64); y = np.asarray(y, np.int64)
    z = np.broadcast_to(np.asarray(z, np.int64) & M32, np.broadcast(x, y).shape)
    idx = ((z + (1 << (31 - ROT_BITS))) >> (32 - ROT_BITS)) & (ROT_N - 1)
    c = np.asarray(ROT_COS, np.int64)[idx]; s = np.asarray(ROT_SIN, np.int64)[idx]
    return (x * c - y * s) >> ROT_SH, (x * s + y * c) >> ROT_SH


def mag_approx(x, y):
    """aprxrot.MagApprox: max(L, L - (L >> 3) + (S >> 1)), L/S the larger/smaller of |x|, |y|."""
    ax_ = np.abs(np.asarray(x, np.int64)); ay_ = np.abs(np.asarray(y, np.int64))
    L = np.maximum(ax_, ay_); S = np.minimum(ax_, ay_)
    return np.maximum(L, L - (L >> 3) + (S >> 1))


def max_bpsc(max_rate):
    return max(RATE_PARAMS[r][0] for r in RATE_PARAMS if r <= max_rate)


# ------------------------------------------------------------------------------------------------- detector
def detector(yr, yi, floor_k=FLOOR_K, thr_sh=THR_SH, block=fx.FLOOR_BLOCK, nblk=fx.FLOOR_NBLK):
    """fx.detector with the metric threshold 25 |C|^2 > (P^2 << thr_sh). Returns (per-N dict, candidates)."""
    yr = np.asarray(yr, dtype=np.int64); yi = np.asarray(yi, dtype=np.int64)
    n = len(yr)
    L = fx.LAG
    dr = np.concatenate([np.zeros(L, np.int64), yr[:-L]]) if n > L else np.zeros(n, np.int64)
    di = np.concatenate([np.zeros(L, np.int64), yi[:-L]]) if n > L else np.zeros(n, np.int64)
    pre = dr * yr + di * yi
    pim = di * yr - dr * yi
    pw = yr * yr + yi * yi

    def msum(v, w):
        cs = np.concatenate([[0], np.cumsum(v)])
        k = np.arange(1, n + 1)
        return cs[k] - cs[np.maximum(0, k - w)]
    Cr, Ci, P = msum(pre, fx.WIN), msum(pim, fx.WIN), msum(pw, fx.WIN)
    blen = np.zeros(n, np.int64)                      # exact bit length of P (P < 2^62)
    for st in (32, 16, 8, 4, 2, 1):
        blen += st * ((P >> (blen + st)) > 0)
    blen = np.where(P > 0, blen + 1, 0)
    sh = np.maximum(0, blen - fx.DET_NORM)
    ps = P >> sh
    lim = (1 << 17) - 1
    cs_r = np.clip(Cr >> sh, -lim, lim)
    cs_i = np.clip(Ci >> sh, -lim, lim)
    metric = 25 * (cs_r * cs_r + cs_i * cs_i) > (ps * ps) << thr_sh
    nb = (n + block - 1) // block
    floor = np.full(n, -1, np.int64)
    bmin = [int(P[b * block:(b + 1) * block].min()) for b in range(nb)]
    for b in range(1 + nblk, nb):
        floor[b * block:(b + 1) * block] = min(bmin[b - nblk:b])
    power = (floor >= 0) & (8 * P > floor_k * np.maximum(floor, 0))
    good = metric & power
    C64r, C64i = msum(Cr, 64), msum(Ci, 64)
    cands = []
    run = 0
    idx = np.flatnonzero(good)
    # runs of good samples: a candidate where a run reaches HOLD
    if len(idx):
        brk = np.flatnonzero(np.diff(idx) != 1)
        starts = np.concatenate([[idx[0]], idx[brk + 1]])
        ends = np.concatenate([idx[brk], [idx[-1]]])
        for s, e in zip(starts, ends):
            if e - s + 1 >= fx.HOLD:
                N = s + fx.HOLD - 1
                t, Lx = N - 94, N + fx.CFO_DELAY
                if Lx < n:
                    cands.append((int(t), int(C64r[Lx]), int(C64i[Lx])))
    del run
    return dict(P=P, floor=floor, good=good), cands


# ------------------------------------------------------------------------------------------------- frame record
@dataclass
class Frame:
    t: int
    i1: int = 0
    inc: int = 0
    cfo20: int = 0
    snr_q: int = 0
    rssi: int = 0
    status: str = ""                 # "weak" (acquisition gate), "snr_gated" / "cfo_gated" (candidate gate), "sig" (L-SIG failed), "ok"
    rate: int = 0
    length: int = 0
    sig_bits: np.ndarray | None = None
    ht: bool = False
    ht_sig: dict | None = None       # Cfg(htsig=True): the HT-SIG fields of an HT frame (htsig_fields)
    over_cap: bool = False           # L-SIG names a rate above max_rate: reported, not decoded (EOF bit 12)
    nsym: int = 0
    end: int = 0                     # y index one past the last OFDM sample (from L-SIG)
    busy: int = 0                    # the next candidate is taken only if t >= busy
    clip_hdr: bool = False           # rail hit in the LTF or L-SIG FFT window
    clip: bool = False               # ... or in any data symbol's FFT window that was fetched
    psdu: bytes | None = None
    fcs_ok: bool = False
    to_us: bool = False
    match: int = 0
    group: bool = False
    ack_req: bool = False
    ra: bytes = b""
    soft: list = field(default_factory=list)
    t_ltf: int = 0                   # FFT window start of LTF1 (t + i1 - BACKOFF): the channel report's time
    H: np.ndarray | None = None      # LTF estimate (52, 2): FFT of LTF1 + LTF2 times the LTF sign, 23-bit
    csi_exp: int = 0                 # report exponent: the 52 values >> csi_exp fit 12 bits
    mean_log: int = 0                # log2 of the mean CORDIC magnitude of H, 8.8 (fixed.Rec.mean_log)
    dbg: dict = field(default_factory=dict)

    @property
    def emit(self):
        return self.status == "ok"


@dataclass
class Cfg:
    inc: int = fx.inc_for(2412e6 - 2429e6)        # input mixer: Wi-Fi channel 1 at LO 2429 MHz
    floor_k: int = FLOOR_K
    thr_sh: int = THR_SH
    acq_min: int = ACQ_MIN
    gate_snr: int = GATE_SNR_Q                    # candidate gate, SNR half (0 = off)
    gate_cfo: int = GATE_CFO_Q                    # candidate gate, |CFO| half (0 = off)
    sfo_k: int = SFO_K_CH1
    addrs: tuple = ()                             # up to 4 (6-byte) addresses that are "us"
    block: int = fx.FLOOR_BLOCK
    nblk: int = fx.FLOOR_NBLK
    gain: int = 0                                 # gain tag copied into word 3
    rotator: str = "cordic"                       # build option WifiApRx(rotator=): "cordic" or "mult"
    max_rate: int = 54                            # build option WifiApRx(max_rate=): highest rate decoded
    htsig: bool = False                           # build option WifiApRx(htsig=): HT-SIG decode for the reports


# ------------------------------------------------------------------------------------------------- MAC header rules
def mac_rules(psdu, fcs_ok, addrs):
    """(to_us, match index, group, ack_req, ra) from the PSDU (frame without FCS removed)."""
    n = len(psdu)
    to_us, match, group, ack_req, ra = False, 0, False, False, b""
    if n >= 10:
        a1 = bytes(psdu[4:10])
        group = bool(a1[0] & 1)
        for k, a in enumerate(addrs[:4]):
            if a is not None and bytes(a) == a1:
                to_us, match = True, k
                break
    if n >= 16:
        ra = bytes(psdu[10:16])
    fc0 = psdu[0] if n > 0 else 0
    fc1 = psdu[1] if n > 1 else 0
    ftype, sub = (fc0 >> 2) & 3, fc0 >> 4
    if ftype == 0:
        tok = True
    elif ftype == 1:
        tok = sub == 10                                   # PS-Poll
    elif ftype == 2:
        if sub & 8:                                       # QoS data: ack policy bits 5-6 of QoS control octet 0
            q = 30 if (fc1 & 3) == 3 else 24
            pol = (psdu[q] >> 5) & 3 if n > q else 3
            tok = pol == 0
        else:
            tok = True
    else:
        tok = False
    ack_req = bool(fcs_ok and to_us and not group and tok and n >= 16)
    return to_us, match, group, ack_req, ra


# ------------------------------------------------------------------------------------------------- processor
def bitlen(v):
    return int(v).bit_length()


class Processor:
    def __init__(self, yr, yi, rail, cfg: Cfg):
        self.yr = np.asarray(yr, np.int64); self.yi = np.asarray(yi, np.int64)
        self.rail = np.asarray(rail, bool)
        self.n = len(self.yr)
        self.cfg = cfg
        self._fx = fx.Processor(yr, yi, rail)        # fetch (derotation) is fixed.py's

    def fetch(self, t, n0, cnt, inc):
        return self._fx.fetch(t, n0, cnt, inc)

    def railhit(self, a, b):
        a = max(a, 0)
        return bool(self.rail[a:max(a, b)].any())

    def wsym(self, t, start, inc):
        """FFT of z[start .. start + 63] and W = (Y conj(H18)) >> sw saturated (fx.Processor._wsym)."""
        zr, zi = self.fetch(t, start, 64, inc)
        Yr, Yi = fx.fft64(zr, zi)
        u = fx.USED_K % 64
        yr, yi = Yr[u], Yi[u]
        f = self.fr
        wr = (yr * f["h18r"] + yi * f["h18i"]) >> f["sw"]
        wi = (yi * f["h18r"] - yr * f["h18i"]) >> f["sw"]
        return np.clip(wr, -fx.WN_SAT, fx.WN_SAT), np.clip(wi, -fx.WN_SAT, fx.WN_SAT)

    def phase(self, wr, wi, pol, slope):
        """Pilot common phase: each pilot W x value x polarity rotated by -slope k, summed, normalised, angle."""
        pv = fx.PILOT_VAL * pol
        k = np.asarray(fx.PILOT_K, np.int64)
        if self.cfg.rotator == "mult":
            x, y = rot_table(wr[fx.PIDX] * pv, wi[fx.PIDX] * pv, (-(slope * k)) & M32)
        else:
            x, y, _ = cordic_vec(wr[fx.PIDX] * pv, wi[fx.PIDX] * pv, (-(slope * k)) & M32, True)
        sr, si = int(x.sum()), int(y.sum())
        return fx.angle_of(sr, si)

    def rotate(self, wr, wi, ph, slope):
        """Rotate the 48 data W (DATA_K order) by -(ph + slope k): K-scaled (x, y)."""
        k = np.asarray(fx.DATA_K, np.int64)
        phi = (ph + slope * k) & M32
        if self.cfg.rotator == "mult":
            return rot_table(wr[fx.DIDX], wi[fx.DIDX], (-phi) & M32)
        x, y, _ = cordic_vec(wr[fx.DIDX], wi[fx.DIDX], (-phi) & M32, True)
        return x, y

    def demap(self, x, y, bpsc):
        """Soft values (8-bit, >0 = bit 0) in received order: per subcarrier n, bpsc values (I bits then Q bits)."""
        w = self.fr["w"][fx.DIDX]
        ssm = max(0, self.fr["ss"] - SOFT_ADJ[bpsc])
        if bpsc == 1:
            cols = [-x]
        elif bpsc == 2:
            cols = [-x, -y]
        elif bpsc == 4:
            t2 = (w * C16) >> 4
            cols = [-x, np.abs(x) - t2, -y, np.abs(y) - t2]
        else:
            t4 = (w * C64) >> 4
            t2 = t4 >> 1
            cols = [-x, np.abs(x) - t4, np.abs(np.abs(x) - t4) - t2, -y, np.abs(y) - t4, np.abs(np.abs(y) - t4) - t2]
        v = np.stack(cols, axis=1).reshape(-1)
        return np.clip(v >> ssm, -128, 127)

    def deint(self, soft, bpsc):
        ncbps = 48 * bpsc
        out = np.zeros(ncbps, np.int64)
        out[INV[(ncbps, bpsc)]] = soft
        return out

    def process(self, t, c64re, c64im):
        cfg = self.cfg
        if t + 400 + 160 > self.n:
            return None
        r = Frame(t=t)
        d = r.dbg
        # ---- coarse CFO
        inc_c = fx.s32(fx.angle_of(c64re, c64im)) >> 4
        d["inc_c"] = inc_c
        # ---- three-level LTF correlation over XC0 .. XC0 + XCN - 1
        zr, zi = self.fetch(t, 0, ZN, inc_c)
        ar = (np.correlate(zr, LTF_QR, "valid") - np.correlate(zi, LTF_QI, "valid"))[XC0:XC0 + XCN]
        ai = (np.correlate(zr, LTF_QI, "valid") + np.correlate(zi, LTF_QR, "valid"))[XC0:XC0 + XCN]
        if cfg.rotator == "mult":
            xc = mag_approx(ar, ai)
        else:
            xc, _, _ = cordic_vec(ar, ai, 0, False)
        pair = xc[:XCN - 64] + xc[64:]
        i1 = XC0 + int(np.argmax(pair))
        r.i1 = i1
        d["xc"] = xc; d["i1"] = i1
        # ---- fine CFO: GI2 + LTF1 against LTF2
        a_r, a_i = zr[i1 - 32:i1 + 64], zi[i1 - 32:i1 + 64]
        b_r, b_i = zr[i1 + 32:i1 + 128], zi[i1 + 32:i1 + 128]
        fr_ = int(np.dot(a_r, b_r) + np.dot(a_i, b_i))
        fi_ = int(np.dot(a_i, b_r) - np.dot(a_r, b_i))
        inc = (inc_c + (fx.s32(fx.angle_of(fr_, fi_)) >> 6)) & M32
        r.inc = inc
        d["inc"] = inc
        r.cfo20 = fx.sat(-((fx.s32(inc) * 1_000_000 + (1 << 31)) >> 32), 16)
        # ---- LTF: S = LTF1 + LTF2, D = LTF1 - LTF2 through the FFT
        t1 = i1 - BACKOFF
        lr, li = self.fetch(t, t1, 128, inc)
        YSr, YSi = fx.fft64(lr[:64] + lr[64:], li[:64] + li[64:])
        YDr, YDi = fx.fft64(lr[:64] - lr[64:], li[:64] - li[64:])
        u = fx.USED_K % 64
        Hr, Hi = YSr[u] * fx.LTF_USED, YSi[u] * fx.LTF_USED
        s2 = int(np.sum(YSr[u] ** 2 + YSi[u] ** 2))
        d2 = int(np.sum(YDr[u] ** 2 + YDi[u] ** 2))
        if d2 == 0:
            r.snr_q = 127
        else:
            dl = fx.log2_fix(s2) - fx.log2_fix(2 * d2)
            r.snr_q = fx.sat((dl * 12330 + (1 << 19)) >> 20, 8)
        r.rssi = min(0xFFFF, fx.log2_fix(s2) >> 2)
        nb = max(max(fx.nbits_signed(v) for v in Hr), max(fx.nbits_signed(v) for v in Hi))
        r.t_ltf = t + t1
        r.H = np.stack([Hr, Hi], 1)
        r.csi_exp = max(0, nb - 11)
        if cfg.rotator == "mult":
            msum, moff = int(mag_approx(Hr, Hi).sum()), MEANLOG_OFF_MAG
        else:
            msum, moff = int(cordic_vec(Hr, Hi, 0, False)[0].sum()), fx.MEANLOG_OFF
        r.mean_log = max(0, min(0xFFFF, (fx.log2_fix(msum) >> 2) - moff)) if msum > 0 else 0
        eh = max(0, nb - (fx.H18 - 1))
        h18r, h18i = Hr >> eh, Hi >> eh
        w = (h18r * h18r + h18i * h18i) >> 16
        self.fr = dict(h18r=h18r, h18i=h18i, w=w, sw=eh + 6, ss=bitlen(int(w.max())) + 4)
        d.update(s2=s2, d2=d2, eh=eh, ss=self.fr["ss"])
        clip = self.railhit(t + t1, t + t1 + 128)
        if r.snr_q < cfg.acq_min:
            r.status, r.busy = "weak", t + 400
            return r
        # candidate gate: plausibility before L-SIG (the FCS cannot be known yet); a failing candidate never commits
        g8 = cfg.gate_snr & 0xFF
        if g8 and r.snr_q < (g8 - 256 if g8 & 0x80 else g8):
            r.status, r.busy = "snr_gated", t + 400
            return r
        if cfg.gate_cfo & 0xFF and abs(r.cfo20) > ((cfg.gate_cfo & 0xFF) << 7):
            r.status, r.busy = "cfo_gated", t + 400
            return r
        # ---- SFO slope per symbol: slope_s = e (7 + 5 s)
        e = (-(fx.s32(inc) * cfg.sfo_k) + (1 << (SFO_SH - 1))) >> SFO_SH
        d["e"] = e
        # ---- L-SIG
        s0 = t1 + 144
        wr, wi = self.wsym(t, s0, inc)
        sl = (7 * e) & M32
        sl_s = fx.s32(sl)
        ph = self.phase(wr, wi, fx.PILOT_POL[0], sl_s)
        x, y = self.rotate(wr, wi, ph, sl_s)
        clip |= self.railhit(t + s0, t + s0 + 64)
        r.clip_hdr = clip
        soft = self.demap(x, y, 1)
        d["ph"] = [ph]; d["soft"] = [soft]
        bits = np.array(viterbi(self.deint(soft, 1)), np.uint8)
        r.sig_bits = bits
        ok, pok, rate, length = fm.parse_signal(bits)
        d["sig"] = (ok, pok, rate, length)
        if not ok:
            r.status, r.busy, r.clip = "sig", t + 400, clip
            return r
        r.status, r.rate, r.length = "ok", rate, length
        bpsc, cr, ncbps, ndbps = RATE_PARAMS[rate]
        r.nsym = -(-(16 + 8 * length + 6) // ndbps)
        r.end = t + i1 + 208 + 80 * r.nsym
        r.busy = r.end
        if rate > cfg.max_rate:                      # above the build's cap: reported, busy for the air time
            r.over_cap, r.clip = True, clip
            return r
        nsteps = 16 + 8 * length + 6
        # ---- DATA symbols (symbol 1 also carries the HT format test when RATE is 6)
        allsoft = []
        for s in range(1, r.nsym + 1):
            st = s0 + 80 * s
            wr, wi = self.wsym(t, st, inc)
            sl_s = fx.s32((e * (7 + 5 * s)) & M32)
            ph = self.phase(wr, wi, fx.PILOT_POL[s % 127], sl_s)
            x, y = self.rotate(wr, wi, ph, sl_s)
            clip |= self.railhit(t + st, t + st + 64)
            if s == 1 and rate == 6:
                ire = int(np.sum((x >> 14) ** 2)); iim = int(np.sum((y >> 14) ** 2))
                d.update(ire=ire, iim=iim)
                if iim > 2 * ire:
                    r.ht = True
                    break
            sv = self.demap(x, y, bpsc)
            d["ph"].append(ph); d["soft"].append(sv)
            allsoft.append(self.deint(sv, bpsc))
        if r.ht and cfg.htsig:
            # HT-SIG: symbols 1 and 2 on the quadrature axis, one terminated Viterbi pass of 48 steps, CRC-8
            soft = []
            for s in (1, 2):
                st = s0 + 80 * s
                wr, wi = self.wsym(t, st, inc)
                sl_s = fx.s32((e * (7 + 5 * s)) & M32)
                ph = self.phase(wr, wi, fx.PILOT_POL[s], sl_s)
                x, y = self.rotate(wr, wi, ph, sl_s)
                clip |= self.railhit(t + st, t + st + 64)
                soft.append(self.deint(self.demap(y, x, 1), 1))
            d["ht_soft"] = soft
            r.ht_sig = htsig_fields(np.array(viterbi(np.concatenate(soft)), np.uint8))
        r.clip = clip
        if r.ht:
            return r
        pairs = depuncture(np.concatenate(allsoft), cr)[:2 * nsteps]
        r.soft = pairs
        bits = np.array(viterbi(pairs), np.uint8)
        nbits = 16 + 8 * length
        sc = np.zeros(nbits, np.uint8)
        sc[:7] = bits[:7]
        for i in range(7, nbits):
            sc[i] = sc[i - 4] ^ sc[i - 7]
        dbits = bits[:nbits] ^ sc
        psdu = fm.bits_to_bytes(dbits[16:])
        r.psdu = psdu
        crc = 0xFFFFFFFF
        for b in dbits[16:]:
            crc = (crc >> 1) ^ 0xEDB88320 if (crc ^ int(b)) & 1 else crc >> 1
        r.fcs_ok = length >= 4 and crc == fx.CRC_MAGIC
        r.to_us, r.match, r.group, r.ack_req, r.ra = mac_rules(psdu, r.fcs_ok, cfg.addrs)
        return r


# ------------------------------------------------------------------------------------------------- HT-SIG
def htsig_fields(bits):
    """The fields of the 48 decoded HT-SIG bits (IEEE Std 802.11-2024 19.3.9.4.3: HT-SIG1 bits 0-23, HT-SIG2 24-47;
    CRC-8 over bits 0-33 in bits 34-41)."""
    b = [int(v) for v in bits[:48]]
    num = lambda lo, n: sum(b[lo + i] << i for i in range(n))
    return {"mcs": num(0, 7), "cbw40": b[7], "length": num(8, 16), "smoothing": b[24], "not_sounding": b[25],
            "aggregation": b[27], "stbc": num(28, 2), "fec": b[30], "sgi": b[31], "ness": num(32, 2),
            "crc_ok": bool(np.array_equal(fm.crc8_htsig(np.array(b[:34], np.uint8)), np.array(b[34:42], np.uint8))),
            "bits": b}


def htsig_word(h):
    """The report's word 3 payload for HT-SIG fields `h` (fixed.record_words: [23:17] MCS, [16] CBW 40, [15:14] STBC,
    [13] short GI, [12] CRC ok; this receiver adds [11] aggregation, [10] FEC coding (1 = LDPC), [9] not sounding,
    [8] smoothing, [7:6] Ness)."""
    return ((h["mcs"] << 17) | (h["cbw40"] << 16) | (h["stbc"] << 14) | (h["sgi"] << 13) | (int(h["crc_ok"]) << 12)
            | (h.get("aggregation", 0) << 11) | (h.get("fec", 0) << 10) | (h.get("not_sounding", 0) << 9)
            | (h.get("smoothing", 0) << 8) | (h.get("ness", 0) << 6))


# ------------------------------------------------------------------------------------------------- fast Viterbi
from amaranth_dsp.viterbi import OUTS as _OUTS
_O = np.array(_OUTS, np.int64)                      # [state][input] -> (o0, o1)
_J = np.arange(32)
_PE, _PO = 2 * _J, 2 * _J + 1


def _wrapv(v, w=16):
    v = v & ((1 << w) - 1)
    return np.where(v & (1 << (w - 1)), v - (1 << w), v)


def viterbi(soft, terminated=True, metric_width=16, init=4096, window=VIT_W, out_len=VIT_L):
    """viterbi_golden, vectorised over the 64 states (same wrapping, ties, chunked tracebacks)."""
    w = metric_width
    soft = np.asarray(soft, np.int64)
    ns = len(soft) // 2
    pm = np.full(64, _wrapv(np.int64(-init), w)); pm[0] = 0
    dec = np.zeros((ns, 64), np.int64)
    oe = [(_O[_PE, inp, 0], _O[_PE, inp, 1], _O[_PO, inp, 0], _O[_PO, inp, 1]) for inp in (0, 1)]
    out = []
    done = 0

    def traceback(st, n, skip, nout):
        bits = []
        for k in range(n - 1, n - 1 - skip - nout, -1):
            if k < n - skip:
                bits.append(st >> 5)
            st = 2 * (st & 31) + int(dec[k, st])
        out.extend(reversed(bits))
        return nout

    for i in range(ns):
        a, b = soft[2 * i], soft[2 * i + 1]
        new = np.zeros(64, np.int64)
        for inp in (0, 1):
            e0, e1, o0, o1 = oe[inp]
            c0 = _wrapv(pm[_PE] + a * e0 + b * e1, w)
            c1 = _wrapv(pm[_PO] + a * o0 + b * o1, w)
            sel = _wrapv(c1 - c0, w) > 0
            new[_J + 32 * inp] = np.where(sel, c1, c0)
            dec[i, _J + 32 * inp] = sel
        pm = new
        if i + 1 - done == window + out_len:
            done += traceback(0, i + 1, window, out_len)
    st = 0
    if not terminated:
        d = _wrapv(pm - pm[0], w)
        st = int(np.argmax(d))
    traceback(st, ns, 0, ns - done)
    return out


def depuncture(soft, cr):
    """Pairs (a0, b0, a1, b1, ...) from the kept coded values (clause 17.3.5.6), 0 at punctured positions."""
    s = list(int(v) for v in soft)
    out = []
    if cr == (1, 2):
        out = s[:len(s) // 2 * 2]
    elif cr == (2, 3):                     # A0 B0 A1 kept of A0 B0 A1 B1
        for q in range(0, len(s) - 2, 3):
            out += [s[q], s[q + 1], s[q + 2], 0]
    else:                                  # A0 B0 A1 B2 kept of A0 B0 A1 B1 A2 B2
        for q in range(0, len(s) - 3, 4):
            out += [s[q], s[q + 1], s[q + 2], 0, 0, s[q + 3]]
    return np.array(out, np.int64)


# ------------------------------------------------------------------------------------------------- whole receiver
def front(i12, q12, cfg: Cfg):
    mi, mq = fx.mix(i12, q12, cfg.inc)
    yr, yi = fx.decimate(mi), fx.decimate(mq)
    rail = fx.rails(i12, q12)[:len(yr)]
    det, cands = detector(yr, yi, cfg.floor_k, cfg.thr_sh, cfg.block, cfg.nblk)
    return dict(yr=yr, yi=yi, rail=rail, det=det, cands=cands)


def receiver(i12, q12, cfg: Cfg | None = None, fr=None):
    """Run the model over a 60 MS/s stream from reset. Returns (frames, front): every processed candidate."""
    cfg = cfg or Cfg()
    fr = fr or front(i12, q12, cfg)
    proc = Processor(fr["yr"], fr["yi"], fr["rail"], cfg)
    out, busy = [], None
    for t, cr, ci in fr["cands"]:
        if busy is not None and t < busy:
            continue
        r = proc.process(t, cr, ci)
        if r is None:
            continue
        busy = r.busy
        out.append(r)
    return out, fr


def cfo_hz(r):
    """The header's CFO field in Hz: cfo20 counts 20 Hz steps (cycles per 20 MS/s sample x 10^6)."""
    return r.cfo20 * 20.0


# ------------------------------------------------------------------------------------------------- words
def word(kind, payload):
    return (SRC_AP << 26) | (kind << 24) | (payload & 0xFFFFFF)


def frame_words(r: Frame, ts_base=0, gain=0):
    """The source-52 words of a frame whose L-SIG passed (APRX_NOTES "Words")."""
    assert r.emit
    w = [word(0, 3 * (r.t + r.i1 - 192) + ts_base),
         word(1, (fx.RATE_NIBBLE[r.rate] << 20) | ((r.length & 0xFFF) << 8) | (int(r.ht) << 6) | (int(r.clip_hdr) << 5)),
         word(1, ((r.cfo20 & 0xFFFF) << 8) | (r.snr_q & 0xFF)),
         word(1, ((gain & 0xFF) << 16) | (r.rssi & 0xFFFF))]
    nb = 0
    if not r.ht and not r.over_cap:
        b = bytes(r.psdu)
        nb = len(b)
        for q in range(0, nb, 3):
            c = b[q:q + 3].ljust(3, b"\0")
            w.append(word(1, c[0] | (c[1] << 8) | (c[2] << 16)))
    w.append(word(1, 3 * r.end + ts_base))
    w.append(word(2, (int(r.fcs_ok) << 23) | (int(r.to_us) << 22) | (int(r.ack_req) << 21) | (int(r.group) << 20)
                  | (int(r.ht) << 18) | (int(r.clip) << 17) | ((r.match & 3) << 14) | (int(r.over_cap) << 12)
                  | (nb & 0xFFF)))
    return w


def emitted_words(frames, ts_base=0, gain=0):
    return [x for r in frames if r.emit for x in frame_words(r, ts_base, gain)]


def status_words(counts):
    return [word(3, ((k & 7) << 21) | ((k >> 3) << 20) | (counts.get(n, 0) & 0xFFFF)) for k, n in enumerate(STAT_NAMES)]


def status_index(payload):
    """Index into STAT_NAMES of a kind-3 status word's 24-bit payload."""
    return ((payload >> 21) & 7) | (8 if payload & (1 << 20) else 0)


# ------------------------------------------------------------------------------------------------- channel-state reports
CSI_SRC = fx.SRC_WIFI                 # default 6-bit source of the reports (WifiApRx(csi_source=)), the CSI receiver's
CSI_OPCODE = 0x40                     # default opcode of their configuration (WifiApRx(csi_opcode=)), the CSI receiver's
CSI_STAT_NAMES = fx.STAT_NAMES + ("full",)    # index 6: records lost to a full report FIFO (the receiver never waits)
CSI_MAX_WORDS = 66                    # longest record: 57 words + 8 PSDU words + EOF


def csi_rec(r: Frame) -> fx.Rec:
    """The CSI receiver's record (fixed.Rec) of a frame whose L-SIG passed, from this receiver's arithmetic.

    Same fields, same word format; where the values come from differs:
      * t_ltf is this receiver's LTF1 window (i1 from the three-level correlation, BACKOFF 4); H is the FFT of that
        window, so H and the SOF timestamp agree with each other exactly as in the CSI receiver;
      * H, csi_exp, mean_log, SNR and CFO use fixed.py's formulas on that window (bit for bit the same steps);
      * format is 1 (HT) when the QBPSK test on symbol 1 says HT, else 0 (legacy): there is no HE test (fixed.py:
        format 1 needs a good HT-SIG CRC; 2 = HE); word 3 is 0 unless Cfg(htsig=True) (WifiApRx(htsig=True)) decoded
        HT-SIG, then htsig_word (fields reported whether or not the CRC passed: bit 12 says) and an HT frame's byte
        count is HT-SIG LENGTH when the CRC passed;
      * clipped_ltf is the rail flag of the LTF and L-SIG FFT windows (header bit 5 of the frame words), clipped
        that of every FFT window fetched (EOF bit 17), where fixed.py scans [t_ltf - 32, t_ltf + 128) and the whole
        frame;
      * every rate is decoded, so PSDU bytes 0-23 come with every FCS-good legacy frame (fixed.py: 6 and 9 Mbit/s
        only) and nbytes is LENGTH for every legacy frame (0 for HT)."""
    rec = fx.Rec(t=r.t, t_ltf=r.t_ltf, i1=r.i1, inc=r.inc, cfo20=r.cfo20, snr_q=r.snr_q, rate=r.rate, length=r.length,
                 parity_ok=True, sig_ok=True, fmt="ht" if r.ht else "legacy", ht=r.ht_sig, H=r.H, csi_exp=r.csi_exp,
                 mean_log=r.mean_log, clipped_ltf=r.clip_hdr, clipped=r.clip,
                 psdu=None if r.ht or r.over_cap else r.psdu, fcs_ok=r.fcs_ok,
                 nbytes=(r.ht_sig["length"] if r.ht_sig and r.ht_sig["crc_ok"] else 0) if r.ht else r.length)
    return rec


def csi_select(frames, min_snr=fx.MIN_SNR_Q, max_cfo=fx.MAX_CFO_Q, lim_n=fx.LIM_N, lim_w=fx.LIM_W):
    """fixed.Rec for every frame whose L-SIG passed, through fixed.py's record gate and rate limiter (`emit`, `drop`
    as in fixed.receiver)."""
    lim = fx.Limiter(lim_n, lim_w)
    out = []
    for r in frames:
        if not r.emit:
            continue
        rec = csi_rec(r)
        rec.drop = fx.gate_drop(rec, min_snr, max_cfo)
        if not rec.drop and not lim.take(rec.t_ltf):
            rec.drop = "limit"
        rec.emit = not rec.drop
        out.append(rec)
    return out


def csi_words(frames, chan=0, ts_base=0, source=CSI_SRC, **gate):
    """The report words WifiApRx(csi=True) sends for `frames` (status records excluded, as fixed.emitted_words)."""
    tag = (source & 0x3F) << 26
    return [(w & 0x03FFFFFF) | tag for rec in csi_select(frames, **gate) if rec.emit
            for w in fx.record_words(rec, chan=chan, ts_base=ts_base)]


def csi_status_words(counts, source=CSI_SRC):
    """A report status record: one kind-3 word per CSI_STAT_NAMES counter ([23:21] index, [15:0] counter)."""
    return [(source << 26) | (3 << 24) | (k << 21) | (counts.get(n, 0) & 0xFFFF) for k, n in enumerate(CSI_STAT_NAMES)]
