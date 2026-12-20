"""Bit-exact fixed-point model of the streaming DSSS receiver gateware (dsssrx.py) and the DSSS
transmitter (dssstx.py) of the access point. IEEE 802.11-2024 clause 15 (DSSS 1 and 2 Mbit/s) and the
PHY header of clause 16 (HR/DSSS: short PPDU, CCK rates 5.5 / 11 Mbit/s as header only). DSSS_NOTES.md has the
design, the numbers and the reasons; this file is the specification the RTL is tested against, sample for sample.

Receiver signal path (20 MS/s, one sample every 6 clocks of 120 MHz):

  y[n]: 16-bit complex from the AP's own mixer + third-band /3 decimator (fixed.mix + fixed.decimate, the OFDM
        receiver's front end, shared). 1 us = 20 samples exactly, so the 1 us DSSS symbol needs no fractional
        resampler: chip timing is never recovered, only symbol timing (which of 20 sample phases).
  z[n] = (sum_j b_j y[n-19+j]) >> 3               Barker-11 correlator over one symbol, b_j in {-1,+1} (the chip
                                                  under the centre of sample j); 18-bit, no multipliers
  a[n] = |Re z| + |Im z|                          18-bit magnitude
  E[n] = sum_{k<16} a[n-20k]                      per-phase boxcar over 16 symbols (22 bits)
  S[n] = sum_{k<20} E[n-k]                        all phases (27 bits)
  idle: hit[n] = 160 E[n] >= DET_R S[n] and S[n] >= S_MIN and n >= 320 (phase energy >= DET_R/8 x the mean over
        phases; no hits until the boxcar has filled after reset)
        blocks of 20 samples on the absolute index; a run of DET_RUN blocks with a hit -> acquire at the block's
        argmax of E (the strongest phase). Noise, OFDM and narrowband interferers are flat over phases.
  frame: one window of samples per symbol, (wend_prev, wend], wend = t + WPOST, t = the tracked peak.
        prod[n] = z[n] conj(z[n-20]) >> sh                   differential product of each phase
        d = sum over the window of prod[n] where 2^RAKE (E[n] - Emin) >= (Emax - Emin)
            (Emax/Emin of the previous window): a differential rake over the strong phases (multipath, e.g.
            an AP's two-antenna transmit path, adds up without a channel estimate)
        t_next = t + 20 + delta: delta = window argmax - t (clamped) before the SFD, -1/0/+1 after it
        u = d conj(R >> 8); decision on u (DBPSK sign / DQPSK quadrant); R <- R - R>>4 + d conj(a_hat)
            (decision-directed phase reference: removes the carrier offset's per-symbol rotation, +-25 deg at
            70 kHz, which DQPSK would not survive)
        descrambler (15.3.4) -> SFD search (8 ones + 0xF3A0 long, 8 zeros + 0x05CF short)
        -> PHY header 48 bits (DBPSK long / DQPSK short), CRC-16 (15.3.3.7) -> RXSTART
        -> 1/2 Mbit PSDU bytes, CRC-32 residue, RA match, ACK decision -> RXEND (+ "ack me")
        -> CCK 5.5/11: header only, the medium is held busy for LENGTH us, then RXEND(cck).

Transmitter: shaped Barker symbol ROM W (180 samples at 60 MS/s = the 1 us symbol with 1 us each side; the
pulse filter's support is +-PULSE_HALF samples) and symbols a_m in {1, j, -1, -j}:
  s[60(m+1) + r - 60] ... out[n] = sum over the three symbols overlapping n of a W[.] (adds and sign swaps only),
  then x scale (WifiTx convention, per-axis RMS 512 codes) and the NCO to the channel.

Implemented from IEEE Std 802.11-2024 (clause numbers refer to it; no text is copied from it).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import fixed as fx
from .model import fcs as fcs32

# ---------------------------------------------------------------------------------------------------- constants
BARKER = (1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1)            # clause 15.4.4.4, leftmost chip first in time
SPS = 20                                                   # samples per 1 us symbol at 20 MS/s
CHIP_OF = tuple((2 * j + 1) * 11 // (2 * SPS) for j in range(SPS))   # chip under the centre of sample j
COEF = tuple(BARKER[c] for c in CHIP_OF)
Z_SHIFT = 3
Z_W = 18
A_W = 18
NB = 16                                                    # boxcar length, symbols
E_W = 22
S_W = 27
DET_MUL = 160                                              # 20 phases x 8: DET_R is the max/mean ratio in 1/8
DET_R = 16                                                 # 2.0 x the mean
DET_RUN = 3                                                # blocks (us) in a row with a hit
S_MIN = 1 << 12                                            # absolute floor on S (S_MIN_REG << 8 in the gateware)
WPOST = 7                                                  # window = (t - 13, t + 7]
DMAX_ACQ_LO, DMAX_ACQ_HI = -12, 7                          # delta range before the SFD (= the window)
RAKE = 1                                                   # mask: 2 (E - Emin) >= Emax - Emin
SH_K = 20                                                  # sh = max(0, 2 bitlen(Emax at acquisition) - SH_K)
D_W = 20
R_W = 26
R_LEAK = 4
R_DROP = 8                                                 # u = d conj(R >> 8): 18-bit R into the multiplier
R_INIT = 1 << 17                                           # R starts real (angle 0): the true reference angle is the
                                                           # carrier offset's rotation per symbol, |.| < 45 deg up to
                                                           # 125 kHz; a decision-directed start from the first
                                                           # (often garbled) symbol can lock DBPSK upside down
IDLE_GAP = NB * SPS                                         # idle again 16 us after a frame ends: the boxcar has forgotten it
LOST_SH = 3                                                # after the SFD: a symbol is weak when |d| < |R| / 2^(4+3)
LOST_N = 8                                                 # (18 dB under the running reference); 8 weak in a row = lost
NOSYNC_AT = 48                                             # abort at symbol 48 unless 16 equal descrambled bits
SYNC_RUN = 16                                              # were seen (a SYNC field is all ones / all zeros)
SYNC_MAX = 170                                            # symbols from acquisition to the SFD (long: 144)
MAX_BYTES = 4095
CRC_MAGIC = fx.CRC_MAGIC
SFD_LONG = 0xF3A0
SFD_SHORT = 0x05CF
SIG_RATES = {0x0A: 0, 0x14: 1, 0x37: 2, 0x6E: 3}            # rate code 0..3 = 1, 2, 5.5, 11 Mbit/s
RATE_MBPS = (1, 2, 5.5, 11)
SIFS_US = 10
ACK_US_LONG = 192 + 112                                    # 1 Mbit/s ACK with the long preamble

# counters (index into DsssRxModel.cnt and DsssRx.counters)
CNT = ("acq", "sync_timeout", "no_sync", "hdr_crc", "hdr_bad", "lost", "frames", "fcs_ok", "cck", "ack_req")


def _bits(v, n):
    return [(v >> i) & 1 for i in range(n)]


SFD_LONG_PAT = [1] * 8 + _bits(SFD_LONG, 16)               # time order, LSB of the SFD first (15.3.3.3)
SFD_SHORT_PAT = [0] * 8 + _bits(SFD_SHORT, 16)
PAT_LONG = sum(b << i for i, b in enumerate(SFD_LONG_PAT))  # bit i = i-th oldest of the last 24
PAT_SHORT = sum(b << i for i, b in enumerate(SFD_SHORT_PAT))


def bitlen(v):
    return int(v).bit_length()


def sat(v, w):
    hi = (1 << (w - 1)) - 1
    return max(-hi - 1, min(hi, v))


def crc16_bits(bits):
    """CRC-16 of 15.3.3.7 over a bit sequence: preset ones, x^16 + x^12 + x^5 + 1, ones complement; returns the 16
    bits in transmission order (x^15 first)."""
    crc = 0xFFFF
    for b in bits:
        fb = ((crc >> 15) & 1) ^ int(b)
        crc = (crc << 1) & 0xFFFF
        if fb:
            crc ^= 0x1021
    crc ^= 0xFFFF
    return [(crc >> (15 - i)) & 1 for i in range(16)]


def crc32_step(crc, bit):
    """Reflected CRC-32 (802.3 / 802.11 FCS) one bit at a time, register not inverted at the end."""
    fb = (crc ^ bit) & 1
    crc >>= 1
    if fb:
        crc ^= 0xEDB88320
    return crc


def psdu_bytes(rate, length_us, service):
    """Octets from the PLCP LENGTH (microseconds) per 15.3.3.6 / 16.2.3.5. None if inconsistent."""
    if rate == 0:
        return length_us // 8 if length_us % 8 == 0 else None
    if rate == 1:
        return length_us // 4 if length_us % 4 == 0 else None
    if rate == 2:
        return (length_us * 11) // 16
    return (length_us * 11) // 8 - ((service >> 7) & 1)


# ---------------------------------------------------------------------------------------------------- front end
def front60(i12, q12, inc):
    """60 MS/s 12-bit -> y at 20 MS/s, exactly as the OFDM receiver's front end (fixed.mix + fixed.decimate)."""
    mi, mq = fx.mix(i12, q12, inc)
    return fx.decimate(mi), fx.decimate(mq)


def front60_chunks(raw, inc, chunk=1_000_000):
    """front60 over a long (n, 2) int16 array in pieces of `chunk` outputs; the concatenation equals
    front60(raw[:, 0], raw[:, 1], inc) exactly. Yields (yr, yi)."""
    n = len(raw)
    nout = max(0, (n - 1 - fx.DEC_C) // 3 + 1)
    h = fx.DEC_H
    for m0 in range(0, nout, chunk):
        m1 = min(nout, m0 + chunk)
        x0, x1 = 3 * m0 - fx.DEC_C, 3 * (m1 - 1) + fx.DEC_C + 1     # inputs needed, [x0, x1)
        lo = max(0, x0)
        seg = np.asarray(raw[lo:x1])
        nn = np.arange(lo, lo + len(seg), dtype=np.int64)
        cos, sin = fx.nco((nn * (int(inc) & 0xFFFFFFFF)) & 0xFFFFFFFF)
        i = seg[:, 0].astype(np.int64); q = seg[:, 1].astype(np.int64)
        mi = (i * cos + q * sin) >> fx.MIX_DROP
        mq = (q * cos - i * sin) >> fx.MIX_DROP
        if x0 < 0:
            mi = np.concatenate([np.zeros(-x0, np.int64), mi]); mq = np.concatenate([np.zeros(-x0, np.int64), mq])
        out = []
        for x in (mi, mq):
            full = np.convolve(x, h)                     # full[k] = sum_j h[j] x[k - j]; x index 0 = x0
            idx = 3 * np.arange(m1 - m0) + 2 * fx.DEC_C   # x0-relative index of input 3m + 33
            y = (full[idx] + (1 << (fx.DEC_SCALE - 1))) >> fx.DEC_SCALE
            out.append(np.clip(y, -(1 << 15), (1 << 15) - 1))
        yield out[0], out[1]


def correlate(yr, yi):
    """z[n] = (sum_j b_j y[n-19+j]) >> 3 for n = 0 .. len-1, y = 0 before the first sample."""
    c = np.array(COEF[::-1], dtype=np.int64)               # z[n] = sum_k c[k] y[n-k], c[k] = b_{19-k}
    zr = np.convolve(np.asarray(yr, np.int64), c)[:len(yr)] >> Z_SHIFT
    zi = np.convolve(np.asarray(yi, np.int64), c)[:len(yi)] >> Z_SHIFT
    return zr, zi


# ---------------------------------------------------------------------------------------------------- receiver
@dataclass
class Frame:
    n_acq: int                       # sample index of the acquisition (block end)
    n_sfd: int = -1                  # window end of the symbol completing the SFD
    preamble: str = ""               # long | short
    signal: int = 0
    service: int = 0
    length_us: int = 0
    rate: int = -1                   # 0..3 = 1, 2, 5.5, 11 Mbit/s
    nbytes: int = 0
    n_start: int = -1                # RXSTART: window end of the last header symbol
    psdu: bytes = b""
    n_end: int = -1                  # RXEND
    fcs_ok: bool = False
    ra_match: bool = False
    ack: bool = False                # "ack me"
    ack_ra: bytes = b""
    ack_dur: int = 0
    cck: bool = False
    end_reason: str = ""             # ok | sync_timeout | hdr_crc | hdr_bad | cck
    cfo_hz: float = 0.0              # from R at RXSTART (diagnostic, not in the gateware)
    t_hist: list = field(default_factory=list)


class DsssRxModel:
    """Streaming model. feed(yr, yi) any number of times; frames (completed and aborted) collect in .frames;
    .events is the gateware's event stream: ("start", n, rate, preamble, length_us, nbytes, service),
    ("byte", n, value), ("end", n, fcs_ok, ra_match, ack, cck, lost), ("ack", n, ra_int, dur)."""

    HIST = 400

    def __init__(self, det_r=DET_R, det_run=DET_RUN, s_min=S_MIN, rake=RAKE, mac=b"\x02\x6d\x67\x00\x00\x01",
                 dq_conj=False, keep_t=False):
        self.det_r, self.det_run, self.s_min, self.rake = det_r, det_run, s_min, rake
        self.mac = bytes(mac)
        self.dq_conj = dq_conj
        self.keep_t = keep_t
        self.n_in = 0                                       # samples fed so far
        self.base = 0                                       # absolute index of buffer element 0
        self.yr = np.zeros(0, np.int64); self.yi = np.zeros(0, np.int64)
        self.zr = np.zeros(0, np.int64); self.zi = np.zeros(0, np.int64)
        self.a = np.zeros(0, np.int64); self.E = np.zeros(0, np.int64); self.S = np.zeros(0, np.int64)
        self.hit = np.zeros(0, bool)
        self.Slast = 0
        self.pos = 0                                        # next absolute sample the FSM has not consumed
        self.state = "idle"
        self.run = 0
        self.frames: list[Frame] = []
        self.events: list[tuple] = []
        self.cnt = {k: 0 for k in CNT}
        self.blank_until = -1

    # ------------------------------------------------------------------ vectorised front (incremental)
    def feed(self, yr, yi):
        yr = np.asarray(yr, np.int64); yi = np.asarray(yi, np.int64)
        if len(yr) == 0:
            return
        n0 = self.n_in
        # correlator with history
        hy_r = self.yr[-19:] if len(self.yr) else np.zeros(0, np.int64)
        hy_i = self.yi[-19:] if len(self.yi) else np.zeros(0, np.int64)
        pad = 19 - len(hy_r)
        cr = np.concatenate([np.zeros(pad, np.int64), hy_r, yr])
        ci = np.concatenate([np.zeros(pad, np.int64), hy_i, yi])
        c = np.array(COEF[::-1], dtype=np.int64)
        zr = np.convolve(cr, c)[19:19 + len(yr)] >> Z_SHIFT
        zi = np.convolve(ci, c)[19:19 + len(yi)] >> Z_SHIFT
        a = np.abs(zr) + np.abs(zi)
        # boxcar per phase: E[n] = E[n-20] + a[n] - a[n-320]
        ha = self.a
        aa = np.concatenate([np.zeros(max(0, NB * SPS - len(ha)), np.int64), ha[-NB * SPS:], a])
        k = len(aa) - len(a)                                # index of a[0] in aa
        # E[n] = sum_{j<16} a[n - 20 j]
        E = np.zeros(len(a), np.int64)
        for j in range(NB):
            E += aa[k - SPS * j:k - SPS * j + len(a)]
        hE = self.E
        EE = np.concatenate([np.zeros(max(0, SPS - len(hE)), np.int64), hE[-SPS:], E])
        cs = np.cumsum(EE)
        # S[n] = sum_{k<20} E[n-k]
        S = cs[SPS:] - cs[:-SPS]                          # S[n] = E[n-19] + ... + E[n]
        hit = (DET_MUL * E >= self.det_r * S) & (S >= self.s_min)
        hit &= np.arange(n0, n0 + len(E)) >= NB * SPS     # boxcar full (warm-up after reset)
        self.yr = np.concatenate([self.yr, yr]); self.yi = np.concatenate([self.yi, yi])
        self.zr = np.concatenate([self.zr, zr]); self.zi = np.concatenate([self.zi, zi])
        self.a = np.concatenate([self.a, a]); self.E = np.concatenate([self.E, E]); self.S = np.concatenate([self.S, S])
        self.hit = np.concatenate([self.hit, hit])
        self.n_in += len(yr)
        self._run_fsm()
        # trim
        keep_from = min(self.pos, self.n_in) - self.HIST
        if keep_from > self.base:
            d = keep_from - self.base
            for nm in ("yr", "yi", "zr", "zi", "a", "E", "S", "hit"):
                setattr(self, nm, getattr(self, nm)[d:])
            self.base = keep_from

    def blank(self, n_until):
        """Hold the receiver in idle (own transmission) up to and including sample n_until."""
        self.blank_until = n_until

    def _g(self, arr, n):
        return arr[n - self.base]

    # ------------------------------------------------------------------ FSM
    def _run_fsm(self):
        while True:
            if self.state == "idle":
                if not self._idle_scan():
                    return
            else:
                if not self._frame_step():
                    return

    def _idle_scan(self):
        """Advance over complete blocks; on DET_RUN blocks in a row with a hit, acquire. False when data runs out."""
        while True:
            b = self.pos // SPS
            bend = b * SPS + SPS - 1
            if bend >= self.n_in:
                return False
            lo = max(b * SPS, self.base)
            if bend <= self.blank_until:
                self.run = 0
                self.pos = bend + 1
                continue
            h = self.hit[lo - self.base:bend + 1 - self.base]
            if h.any():
                self.run += 1
            else:
                self.run = 0
            self.pos = bend + 1
            if self.run >= self.det_run:
                Eb = self.E[b * SPS - self.base:bend + 1 - self.base]
                ia = int(np.argmax(Eb))                     # first maximum
                emax, emin = int(Eb.max()), int(Eb.min())
                self._acquire(bend, b * SPS + ia, emax, emin)
                return True

    def _acquire(self, nb, npk, emax, emin):
        self.cnt["acq"] += 1
        self.run = 0
        f = Frame(n_acq=nb)
        self.f = f
        t = npk
        while t + WPOST - (SPS - 1) <= nb:
            t += SPS
        self.t = t
        self.wend = t + WPOST
        self.wstart = nb + 1                                # first sample of the first window
        self.emax, self.emin = emax, emin
        self.sh = max(0, 2 * bitlen(emax) - SH_K)
        self.R = (R_INIT, 0)
        self.desc = 0                                       # last 7 raw bits, bit 0 newest
        self.sr24 = 0                                       # last 24 descrambled bits, bit 23 newest
        self.nsym = 0
        self.locked = False
        self.lastb, self.rl, self.seen = -1, 0, False
        self.weak = 0
        self.state = "sync"
        self.mode = None
        self.bits = []
        self.pos = nb + 1

    def _frame_step(self):
        """Process one whole window if available (or a CCK countdown). False when data runs out."""
        if self.state == "cck":
            if self.cck_end >= self.n_in:
                return False
            self._finish(self.cck_end, "cck")
            return True
        lo, hi = self.wstart, self.wend
        if hi >= self.n_in:
            return False
        if hi <= self.blank_until:
            self._abort(hi, "blank")
            return True
        s = slice(lo - self.base, hi + 1 - self.base)
        E = self.E[s]
        zr, zi = self.zr[s], self.zi[s]
        s20 = slice(lo - SPS - self.base, hi + 1 - SPS - self.base)
        pr_r = zr * self.zr[s20] + zi * self.zi[s20]
        pr_i = zi * self.zr[s20] - zr * self.zi[s20]
        pr_r >>= self.sh
        pr_i >>= self.sh
        mask = ((E - self.emin) << self.rake) >= (self.emax - self.emin)
        dr = sat(int(pr_r[mask].sum()), D_W)
        di = sat(int(pr_i[mask].sum()), D_W)
        ia = int(np.argmax(E))
        cur_arg = lo + ia
        self.emax, self.emin = int(E.max()), int(E.min())
        o = cur_arg - self.t
        if self.locked:
            delta = (o > 0) - (o < 0)
        else:
            delta = min(DMAX_ACQ_HI, max(DMAX_ACQ_LO, o))
        n_sym_end = hi
        if self.keep_t:
            self.f.t_hist.append((self.t, dr, di))
        self.t = self.t + SPS + delta
        self.wstart = hi + 1
        self.wend = self.t + WPOST
        self.pos = hi + 1
        self._symbol(dr, di, n_sym_end)
        return True

    # ------------------------------------------------------------------ per symbol
    def _decide(self, dr, di, dq):
        rr, ri = self.R[0] >> R_DROP, self.R[1] >> R_DROP
        ur, ui = dr * rr + di * ri, di * rr - dr * ri
        if not dq:
            q = 2 if ur < 0 else 0
        else:
            if abs(ur) >= abs(ui):
                q = 0 if ur >= 0 else 2
            else:
                q = 1 if ui >= 0 else 3
        # d conj(a_hat), a_hat = j^q
        if q == 0:
            cr, ci = dr, di
        elif q == 1:
            cr, ci = di, -dr
        elif q == 2:
            cr, ci = -dr, -di
        else:
            cr, ci = -di, dr
        Rr, Ri = self.R
        self.R = (sat(Rr - (Rr >> R_LEAK) + cr, R_W), sat(Ri - (Ri >> R_LEAK) + ci, R_W))
        if not dq:
            return [1 if q == 2 else 0]
        if self.dq_conj:
            q = (-q) % 4
        return {0: [0, 0], 1: [0, 1], 2: [1, 1], 3: [1, 0]}[q]

    def _descr(self, r):
        d = r ^ ((self.desc >> 3) & 1) ^ ((self.desc >> 6) & 1)
        self.desc = ((self.desc << 1) | r) & 0x7F
        return d

    def _symbol(self, dr, di, n):
        st = self.state
        dq = (st == "hdr" and self.mode == "short") or (st == "psdu" and self.f.rate == 1)
        if st != "sync":
            # carrier lost: a false header, or a frame cut short, must not hold the receiver
            weak = abs(dr) + abs(di) < (abs(self.R[0]) + abs(self.R[1])) >> (R_LEAK + LOST_SH)
            self.weak = self.weak + 1 if weak else 0
            if self.weak == LOST_N:
                if st == "psdu":
                    self.events.append(("end", n, 0, int(self.ra_ok and len(self.buf) >= 10), 0, 0, 1))
                self._abort(n, "lost")
                return
        raw = self._decide(dr, di, dq)
        self.nsym += 1
        for r in raw:
            b = self._descr(r)
            if self.state == "sync":
                self.rl = min(self.rl + 1, 31) if b == self.lastb else 1
                self.lastb = b
                self.seen = self.seen or self.rl >= SYNC_RUN
                self.sr24 = ((self.sr24 >> 1) | (b << 23)) & 0xFFFFFF
                if self.sr24 == PAT_LONG or self.sr24 == PAT_SHORT:
                    self.mode = "long" if self.sr24 == PAT_LONG else "short"
                    self.f.preamble = self.mode
                    self.f.n_sfd = n
                    self.state = "hdr"
                    self.locked = True
                    self.bits = []
            elif self.state == "hdr":
                self.bits.append(b)
                if len(self.bits) == 48:
                    self._header(n)
                    if self.state != "psdu":
                        return
            elif self.state == "psdu":
                self._psdu_bit(b, n)
                if self.state != "psdu":
                    return
        if self.state == "sync" and self.nsym >= SYNC_MAX:
            self._abort(n, "sync_timeout")
        elif self.state == "sync" and self.nsym == NOSYNC_AT and not self.seen:
            self._abort(n, "no_sync")

    def _header(self, n):
        h = self.bits
        f = self.f
        if crc16_bits(h[:32]) != h[32:48]:
            self._abort(n, "hdr_crc")
            return
        sig = sum(b << i for i, b in enumerate(h[:8]))
        svc = sum(b << i for i, b in enumerate(h[8:16]))
        ln = sum(b << i for i, b in enumerate(h[16:32]))
        f.signal, f.service, f.length_us = sig, svc, ln
        rate = SIG_RATES.get(sig, -1)
        nb = psdu_bytes(rate, ln, svc) if rate >= 0 else None
        if rate < 0 or nb is None or nb < 14 or nb > MAX_BYTES:
            self._abort(n, "hdr_bad")
            return
        f.rate, f.nbytes, f.n_start = rate, nb, n
        Rr, Ri = self.R
        f.cfo_hz = math.atan2(Ri, Rr) / (2 * math.pi * 1e-6) if (Rr or Ri) else 0.0
        self.events.append(("start", n, rate, f.preamble, ln, nb, svc))
        if rate >= 2:
            self.cnt["cck"] += 1
            self.state = "cck"
            self.cck_end = n + SPS * ln                      # LENGTH us after the header ends
            return
        self.state = "psdu"
        self.nbit = 0
        self.byte = 0
        self.crc = 0xFFFFFFFF
        self.buf = bytearray()
        self.ra_ok = True

    def _psdu_bit(self, b, n):
        f = self.f
        self.crc = crc32_step(self.crc, b)
        self.byte |= b << (self.nbit & 7)
        self.nbit += 1
        if self.nbit & 7 == 0:
            k = len(self.buf)
            v = self.byte
            self.buf.append(v)
            self.byte = 0
            self.events.append(("byte", n, v))
            if 4 <= k < 10 and v != self.mac[k - 4]:
                self.ra_ok = False
            if len(self.buf) == f.nbytes:
                self._rxend(n)

    def _rxend(self, n):
        f = self.f
        p = bytes(self.buf)
        f.psdu = p
        f.fcs_ok = self.crc == CRC_MAGIC
        f.ra_match = self.ra_ok
        fc0, fc1 = p[0], p[1]
        ftype = (fc0 >> 2) & 3
        sub = (fc0 >> 4) & 15
        need = ftype in (0, 2)
        if ftype == 2 and (sub & 8) and not (fc1 & 3 == 3) and len(p) >= 26 + 4:
            need = need and ((p[24] >> 5) & 3) == 0           # QoS Ack Policy: Normal Ack only
        f.ack = f.fcs_ok and f.ra_match and need
        dur = p[2] | (p[3] << 8)
        mf = (fc1 >> 2) & 1
        f.ack_ra = p[10:16]
        f.ack_dur = max(0, dur - SIFS_US - ACK_US_LONG) if (mf and not (dur & 0x8000)) else 0
        self.cnt["frames"] += 1
        self.cnt["fcs_ok"] += int(f.fcs_ok)
        self.events.append(("end", n, int(f.fcs_ok), int(f.ra_match), int(f.ack), 0, 0))
        if f.ack:
            self.cnt["ack_req"] += 1
            self.events.append(("ack", n, int.from_bytes(f.ack_ra, "little"), f.ack_dur))
        f.n_end = n
        f.end_reason = "ok"
        self.frames.append(f)
        self._to_idle(n)

    def _finish(self, n, why):
        f = self.f
        f.cck = True
        f.n_end = n
        f.end_reason = why
        self.events.append(("end", n, 0, 0, 0, 1, 0))
        self.frames.append(f)
        self._to_idle(n)

    def _abort(self, n, why):
        f = self.f
        f.end_reason = why
        f.n_end = n
        if why in self.cnt:
            self.cnt[why] += 1
        self.frames.append(f)
        self._to_idle(n)

    def _to_idle(self, n):
        self.state = "idle"
        self.run = 0
        self.pos = n + IDLE_GAP


def receive(yr, yi, **kw):
    rx = DsssRxModel(**kw)
    rx.feed(yr, yi)
    return rx


def receive60(i12, q12, inc, **kw):
    yr, yi = front60(i12, q12, inc)
    return receive(yr, yi, **kw)


# ---------------------------------------------------------------------------------------------------- transmitter
FS_TX = 60
PULSE_HALF = 24                    # pulse filter support +-24 samples at 60 MS/s (0.4 us)
PULSE_FC = 7.5e6                   # cutoff
PULSE_BETA = 5.0                   # Kaiser
W_BITS = 15                        # ROM: 16-bit signed, peak ~ 2^14
TX_SCALE_SHIFT = 20
SEED_LONG = 0x1B                   # Z1..Z7 = 1101100 (16.2.4: [1101100]; bit 0 = Z1 = the newest output)
SEED_SHORT = 0x6C                  # Z1..Z7 = 0011011
SERVICE_DEFAULT = 0x04             # locked clocks (16.2.3.5): carrier and symbol clock from one reference


def pulse_taps():
    """Kaiser-windowed sinc at 660 MS/s (11 x 60), half length 11 x PULSE_HALF."""
    L = 2 * 11 * PULSE_HALF + 1
    t = (np.arange(L) - (L - 1) / 2) / 660e6
    h = 2 * PULSE_FC / 660e6 * np.sinc(2 * PULSE_FC * t)
    h *= np.kaiser(L, PULSE_BETA)
    return h / h.sum()


def symbol_waveform():
    """Float W: the Barker symbol (chips exact at 660 MS/s, 60 samples per chip) through the pulse filter, sampled
    at 60 MS/s, 180 samples: [0, 60) before the symbol, [60, 120) the symbol, [120, 180) after."""
    up = np.repeat(np.array(BARKER, float), 60)            # 660 samples = 1 us
    pad = np.zeros(660)
    x = np.concatenate([pad, up, pad])
    y = np.convolve(x, pulse_taps(), mode="same")
    return y[::11]


def _rom():
    w = symbol_waveform()
    q = np.round(w * (1 << (W_BITS - 1))).astype(np.int64)
    q[:60 - PULSE_HALF] = 0
    q[120 + PULSE_HALF:] = 0
    return q


W_ROM = _rom()
assert np.abs(W_ROM).max() < (1 << W_BITS)


def _scale_default():
    """Per-axis RMS 512 DAC codes for random DQPSK data (WifiTx convention)."""
    rng = np.random.default_rng(0)
    q = np.cumsum(rng.integers(0, 4, 4000)) % 4
    a = np.array([1, 1j, -1, -1j])[q]
    x = np.zeros(60 * (len(a) + 2), complex)
    for m, v in enumerate(a):
        x[60 * m:60 * m + 180] += v * W_ROM
    rms = np.sqrt(np.mean(x[180:-180].real ** 2))
    return int(round(512 / rms * (1 << TX_SCALE_SHIFT)))


TX_SCALE_DEFAULT = _scale_default()


def scramble(bits, seed):
    """15.3.4 scrambler: out[n] = in[n] ^ out[n-4] ^ out[n-7]; seed bit 0 = out[n-1]."""
    reg = seed & 0x7F
    out = []
    for b in bits:
        o = int(b) ^ ((reg >> 3) & 1) ^ ((reg >> 6) & 1)
        out.append(o)
        reg = ((reg << 1) | o) & 0x7F
    return out


def ppdu_bits(psdu, rate, short=False, service=SERVICE_DEFAULT):
    """Unscrambled PPDU bits (preamble, header, PSDU) and the number of preamble+header bits sent as DBPSK.
    rate 0 = 1 Mbit/s, 1 = 2 Mbit/s (short requires rate 1)."""
    nb = len(psdu)
    length = 8 * nb if rate == 0 else 4 * nb
    sig = 0x0A if rate == 0 else 0x14
    hdr = _bits(sig, 8) + _bits(service, 8) + _bits(length, 16)
    hdr = hdr + crc16_bits(hdr)
    if short:
        pre = [0] * 56 + _bits(SFD_SHORT, 16)
    else:
        pre = [1] * 128 + _bits(SFD_LONG, 16)
    data = [(byte >> i) & 1 for byte in psdu for i in range(8)]
    return pre, hdr, data


def symbols(psdu, rate, short=False, service=SERVICE_DEFAULT, seed=None):
    """Quadrant indices q_m (a_m = j^q_m) of the whole PPDU: phase accumulator from 0."""
    pre, hdr, data = ppdu_bits(psdu, rate, short, service)
    if seed is None:
        seed = SEED_SHORT if short else SEED_LONG
    sc = scramble(pre + hdr + data, seed)
    q = 0
    out = []
    i = 0

    def dq(b0, b1):
        return {(0, 0): 0, (0, 1): 1, (1, 1): 2, (1, 0): 3}[(b0, b1)]
    npre = len(pre)
    for _ in range(npre):
        q = (q + 2 * sc[i]) % 4; i += 1; out.append(q)
    for _ in range(24 if short else 48):
        if short:
            q = (q + dq(sc[i], sc[i + 1])) % 4; i += 2
        else:
            q = (q + 2 * sc[i]) % 4; i += 1
        out.append(q)
    while i < len(sc):
        if rate == 1:
            q = (q + dq(sc[i], sc[i + 1])) % 4; i += 2
        else:
            q = (q + 2 * sc[i]) % 4; i += 1
        out.append(q)
    return out


def ack_psdu(ra: bytes, dur: int):
    body = bytes([0xD4, 0x00, dur & 0xFF, (dur >> 8) & 0xFF]) + bytes(ra)
    return body + fcs32(body)


def golden_tx(q_list, scale=TX_SCALE_DEFAULT, inc=None):
    """60 MS/s 12-bit output samples of DsssTx for symbol quadrants q_list, from the first emitted sample
    (n = 60 - PULSE_HALF of the symbol-0 block) to the last nonzero tail sample. Bit-exact.

    v[n] = sum_k a_{m+1-k} W[r + 60 k] (n = 60 m + r, a outside the frame = 0), complex; out = sat12((v scale +
    2^19) >> 20) per axis, then (if inc) the NCO (NcoMix +1, drop 16, round, sat 12, phase 0 at the first sample).
    """
    N = len(q_list)
    re_of = (1, 0, -1, 0); im_of = (0, 1, 0, -1)
    ar = np.array([re_of[q] for q in q_list], np.int64)
    ai = np.array([im_of[q] for q in q_list], np.int64)
    total = 60 * (N + 2)
    vr = np.zeros(total, np.int64); vi = np.zeros(total, np.int64)
    for m in range(N):
        vr[60 * m:60 * m + 180] += ar[m] * W_ROM
        vi[60 * m:60 * m + 180] += ai[m] * W_ROM
    n0 = 60 - PULSE_HALF
    n1 = 60 * (N + 1) + PULSE_HALF
    vr, vi = vr[n0:n1], vi[n0:n1]
    half = 1 << (TX_SCALE_SHIFT - 1)
    lim = 1 << 11
    oi = np.clip((vr * scale + half) >> TX_SCALE_SHIFT, -lim, lim - 1)
    oq = np.clip((vi * scale + half) >> TX_SCALE_SHIFT, -lim, lim - 1)
    if inc is not None:
        from amaranth_dsp.nco import ncomix_golden
        oi, oq = ncomix_golden(oi, oq, inc, 0, +1, 16, True, 12, True)
    return oi, oq


def tx_frame(psdu, rate=0, short=False, service=SERVICE_DEFAULT, seed=None, scale=TX_SCALE_DEFAULT, inc=None):
    return golden_tx(symbols(psdu, rate, short, service, seed), scale, inc)


def first_chip_offset():
    """Samples from the first emitted sample to the first chip of the first symbol (60 MS/s)."""
    return PULSE_HALF


def mask_check(oi, oq, nfft=4096):
    """Welch PSD of a transmitted waveform (60 MS/s, at baseband) against the clause 15.4.5.5 interim mask
    (0 dBr inside +-11 MHz, -30 dBr 11-22 MHz, -50 dBr beyond 22 MHz; relative to the sinx/x peak). Returns
    (worst margin dB in the -30 band, worst margin in the -50 band, f, psd_dBr). The reference is the PSD peak
    (the sinx/x main lobe after shaping). 100 kHz RBW ~ the Welch resolution at nfft 4096 (14.6 kHz bins, then
    averaged over 7 bins)."""
    from scipy import signal as sps
    x = np.asarray(oi, float) + 1j * np.asarray(oq, float)
    f, p = sps.welch(x, fs=60e6, nperseg=nfft, return_onesided=False, window="hann")
    f = np.fft.fftshift(f); p = np.fft.fftshift(p)
    k = 7
    p = np.convolve(p, np.ones(k) / k, mode="same")
    db = 10 * np.log10(p / p.max() + 1e-30)
    af = np.abs(f)
    m30 = (af > 11e6) & (af <= 22e6)
    m50 = af > 22e6
    return float(-30 - db[m30].max()), float(-50 - db[m50].max()), f, db
