# SPDX-License-Identifier: MIT
"""Bit-exact integer model of the LoRa gateware (``gateware/lorarx.py``, ``gateware/loratx.py``).

Every number the hardware computes is computed here with the same integer operations, so a test can compare the
two value for value (chirp ids, estimates, payload bytes, transmit samples). The bit chain both ways is
``model.encode`` / ``model.decode`` unchanged (it is integer already); this file adds the signal path.

Receiver input contract: complex int16 samples at exactly 2 samples per chip (fs = 2 BW), centred on the
channel. Everything below works on that stream; see ``docs/GATEWARE_NOTES.md`` for the design and how it differs from
the float receiver ``rx.py``.

Signal path per symbol window (2N samples from absolute sample index w):

1. dechirp + derotate: y[n] = x[w+n] * exp(j 2 pi phi[n]), phi from an exact 24-bit phase accumulator
   (up-dechirp: -q(n), down-dechirp: +q(n), q(n) = n^2/(8N) - n/4 cycles; derotation -e n/(2N) cycles with e in
   1/256 bins), 1024-entry Q15 cos/sin table, products rounded half up to int16 with saturation;
2. the even and the odd samples each through an N-point radix-2 decimation-in-frequency FFT (25-bit data,
   Q16 twiddles rounded half up, the first SF-8 stages halved with rounding), power |X_E[k]|^2 + |X_O[k]|^2
   (= half the 2N-point spectrum's bins k and k+N folded);
3. argmax (bins visited in the FFT's bit-reversed output order, first strict maximum wins), the total power,
   and the fractional peak from the two neighbours' magnitudes (integer square roots, 8 fraction bits).
"""

import math

import numpy as np

from . import model

__all__ = ["OS", "PHASE_BITS", "TABLE_BITS", "FRAC", "DW", "COS", "SIN", "TW_C", "TW_S", "bitrev", "phase_index",
           "dechirp", "fft_dif", "window_power", "peak", "RxConfig", "RxFrame", "receive", "tx_samples",
           "tx_symbols", "quantise"]

OS = 2              # receiver input: samples per chip
PHASE_BITS = 24     # phase accumulator, units of 2^-24 cycle
TABLE_BITS = 10     # cos/sin table address
AMP = 32767         # table amplitude (Q15)
FRAC = 8            # fraction bits of bin / chip estimates
DW = 25             # FFT data width
TW_F = 16           # twiddle fraction bits
TW_LOG = 12         # twiddle table built for 4096 points (one quarter-free half table of 2048 entries)
GROWTH = 8          # unscaled FFT stages; the first SF-8 stages halve
DETECT_K = 4
WALK_GAP = 6        # walk gives up this many windows after the last preamble-like one
WALK_MAX = 68       # ... and after this many windows in all (a carrier would hold it forever; bounds usum/ucnt)
HIST = 4            # walk history depth (2 sync + 2 down-chirps)
DET_SHIFT = 2       # detection: peak power >= 2^DET_SHIFT x the mean bin power in every window
WALK_SHIFT = 3      # SFD walk: the same test, stricter, for preamble-like and down-chirp windows


def _q(x, f):
    return int(math.floor(x * (1 << f) + 0.5))


COS = [_q(math.cos(2 * math.pi * i / (1 << TABLE_BITS)), 15) for i in range(1 << TABLE_BITS)]
SIN = [_q(math.sin(2 * math.pi * i / (1 << TABLE_BITS)), 15) for i in range(1 << TABLE_BITS)]
COS = [min(c, AMP) for c in COS]
SIN = [min(s, AMP) for s in SIN]
TW_C = [_q(math.cos(2 * math.pi * i / (1 << TW_LOG)), TW_F) for i in range(1 << (TW_LOG - 1))]
TW_S = [_q(math.sin(2 * math.pi * i / (1 << TW_LOG)), TW_F) for i in range(1 << (TW_LOG - 1))]

_COS = np.array(COS, dtype=np.int64)
_SIN = np.array(SIN, dtype=np.int64)
_TWC = np.array(TW_C, dtype=np.int64)
_TWS = np.array(TW_S, dtype=np.int64)


def bitrev(x, bits):
    r = 0
    for _ in range(bits):
        r = (r << 1) | (x & 1)
        x >>= 1
    return r


def phase_index(phi):
    """24-bit phase -> table address (rounded)."""
    return ((phi + (1 << (PHASE_BITS - TABLE_BITS - 1))) >> (PHASE_BITS - TABLE_BITS)) & ((1 << TABLE_BITS) - 1)


def _sat16(v):
    return np.clip(v, -32768, 32767)


def dechirp_phase(sf, n, down, e_fx):
    """phi[n] (24-bit) of the reference for window sample n (numpy int64 array)."""
    n = np.asarray(n, dtype=np.int64)
    q = (n * n << (PHASE_BITS - sf - 3)) - (n << (PHASE_BITS - 2))
    lin = -(e_fx * n) << (PHASE_BITS - FRAC - sf - 1)
    phi = (q if down else -q) + lin
    return phi & ((1 << PHASE_BITS) - 1)


def dechirp(xi, xq, sf, down, e_fx):
    """int16 window (2N samples) -> dechirped, derotated int16 (yi, yq)."""
    xi = np.asarray(xi, dtype=np.int64)
    xq = np.asarray(xq, dtype=np.int64)
    idx = phase_index(dechirp_phase(sf, np.arange(len(xi)), down, e_fx))
    c, s = _COS[idx], _SIN[idx]
    yi = _sat16((xi * c - xq * s + (1 << 14)) >> 15)
    yq = _sat16((xi * s + xq * c + (1 << 14)) >> 15)
    return yi, yq


def fft_dif(xi, xq, sf):
    """N-point DIF FFT with the gateware's rounding. Returns (re, im) in BIT-REVERSED order (position p holds
    bin bitrev(p)), as the streaming hardware emits it."""
    N = 1 << sf
    re = np.asarray(xi, dtype=np.int64).copy()
    im = np.asarray(xq, dtype=np.int64).copy()
    assert len(re) == N
    lim = 1 << (DW - 1)
    for t in range(sf):
        D = N >> (t + 1)
        r = re.reshape(-1, 2, D)
        i = im.reshape(-1, 2, D)
        ar, br, ai, bi = r[:, 0, :], r[:, 1, :], i[:, 0, :], i[:, 1, :]
        sr, si, dr, di = ar + br, ai + bi, ar - br, ai - bi
        if t < sf - GROWTH:
            sr, si, dr, di = (sr + 1) >> 1, (si + 1) >> 1, (dr + 1) >> 1, (di + 1) >> 1
        m = np.arange(D) * ((1 << TW_LOG) // (2 * D))
        c, s = _TWC[m], _TWS[m]
        tr = (dr * c + di * s + (1 << (TW_F - 1))) >> TW_F
        ti = (di * c - dr * s + (1 << (TW_F - 1))) >> TW_F
        r = np.stack([sr, tr], axis=1)
        i = np.stack([si, ti], axis=1)
        re, im = r.reshape(-1), i.reshape(-1)
        assert np.all((re >= -lim) & (re < lim) & (im >= -lim) & (im < lim)), "FFT width bound"
    return re, im


_BR = {}


def _bitrev_table(sf):
    if sf not in _BR:
        _BR[sf] = np.array([bitrev(p, sf) for p in range(1 << sf)], dtype=np.int64)
    return _BR[sf]


def window_power(xi, xq, sf, down, e_fx):
    """Folded power in bit-reversed order (position p = bin bitrev(p)) for one 2N-sample window."""
    yi, yq = dechirp(xi, xq, sf, down, e_fx)
    er, ei = fft_dif(yi[0::2], yq[0::2], sf)
    orr, oi = fft_dif(yi[1::2], yq[1::2], sf)
    return er * er + ei * ei + orr * orr + oi * oi


def _frac(a, b, c):
    """Fractional offset (1/256 bin) of the peak b from its neighbours' magnitudes."""
    if c > a:
        num, den = math.isqrt(int(c)), math.isqrt(int(b)) + math.isqrt(int(c))
        return (num << FRAC) // den if den else 0
    num, den = math.isqrt(int(a)), math.isqrt(int(a)) + math.isqrt(int(b))
    return -((num << FRAC) // den) if den else 0


def peak(pbr, sf):
    """(argmax bin, peak power, total power, peak position in 1/256 bins) from a bit-reversed power array."""
    N = 1 << sf
    p = int(np.argmax(pbr))            # first maximum in stream (bit-reversed) order
    m = int(_bitrev_table(sf)[p])
    nat = np.empty(N, dtype=np.int64)
    nat[_bitrev_table(sf)] = pbr
    a, b, c = int(nat[(m - 1) % N]), int(nat[m]), int(nat[(m + 1) % N])
    return m, b, int(pbr.sum()), (m << FRAC) + _frac(a, b, c)


def wrap(v, sf):
    """v (1/256 bins) into [-N/2, N/2) bins."""
    M = (1 << sf) << FRAC
    v %= M
    return v - M if v >= M >> 1 else v


def _tdiv(a, b):
    """Integer division truncating toward zero (the hardware divides magnitudes)."""
    q = abs(a) // b
    return -q if a < 0 else q


class RxConfig:
    def __init__(self, sf, ldro=False, implicit=None, li_ldro="reduced"):
        self.sf, self.ldro, self.implicit, self.li_ldro = sf, bool(ldro), implicit, li_ldro


class RxFrame:
    """What the gateware reports for one acquired frame."""

    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __repr__(self):
        return "RxFrame(%s)" % ", ".join("%s=%r" % kv for kv in sorted(self.__dict__.items()) if kv[0] != "decoded")


def _win(xi, xq, w, sf):
    W = 2 << sf
    if w < 0 or w + W > len(xi):
        return None
    return xi[w:w + W], xq[w:w + W]


def _pair(xi, xq, w, cfg, down, e_fx):
    x = _win(xi, xq, w, cfg.sf)
    if x is None:
        return None
    return peak(window_power(x[0], x[1], cfg.sf, down, e_fx), cfg.sf)


def receive(xi, xq, cfg, trace=None):
    """Run the gateware's receive algorithm over a whole int16 capture (2 samples per chip).

    Returns a list of ``RxFrame`` (header failures included, ``hdr_ok`` False). ``trace``: optional list that
    receives (state, window position, argmax, power) tuples for debugging."""
    sf = cfg.sf
    N = 1 << sf
    W = 2 * N
    xi = np.asarray(xi, dtype=np.int64)
    xq = np.asarray(xq, dtype=np.int64)
    frames = []
    base = 0
    while True:
        # ---- detection on the grid base + i W
        hist = []
        hit = None
        w = base
        while True:
            r = _pair(xi, xq, w, cfg, False, 0)
            if r is None:
                return frames
            k, pk, tot, f = r
            ok = (pk << sf) >= (tot << DET_SHIFT)
            hist.append((w, k, ok, f))
            if trace is not None:
                trace.append(("det", w, k, pk))
            hist = hist[-DETECT_K:]
            if len(hist) == DETECT_K and all(h[2] for h in hist):
                k0 = hist[0][1]
                if all(min((h[1] - k0) % N, (k0 - h[1]) % N) <= 1 for h in hist[1:]):
                    hit = hist
                    break
            w += W
        ref = hit[0][3]
        s = 0
        for h in hit:
            s += wrap(h[3] - ref, sf)
        u0 = wrap(ref + (s >> 2), sf)
        rg = (u0 + (1 << (FRAC - 1))) >> FRAC
        g = hit[0][0] - 2 * rg
        # ---- SFD walk on the regridded grid g + m W, from m = DETECT_K
        m, last, prev, kdp = DETECT_K, DETECT_K - 1, False, 0
        wh = []                         # newest last: (f, pre_like, k, fd)
        usum = ucnt = 0
        sfd = None
        while True:
            p = g + m * W
            ru = _pair(xi, xq, p, cfg, False, 0)
            rd = _pair(xi, xq, p, cfg, True, 0)
            if ru is None or rd is None:
                return frames
            k, pk, tu, f = ru
            kd, pd, td, fd = rd
            if trace is not None:
                trace.append(("walk", p, k, pk, kd, pd))
            pre = min(k, N - k) <= 1 and pk > pd and (pk << sf) >= (tu << WALK_SHIFT)
            if pre:
                last = m
            down = pd > pk and (pd << sf) >= (td << WALK_SHIFT)
            wh.append((f, pre, k, fd))
            if len(wh) > HIST:
                old = wh.pop(0)
                if old[1]:
                    usum += wrap(old[0], sf)
                    ucnt += 1
            if down and prev and min((kd - kdp) % N, (kdp - kd) % N) <= 1:
                sfd = m - 1
                break
            prev, kdp = down, kd
            if m - last > WALK_GAP or m >= WALK_MAX:
                break
            m += 1
        if sfd is None:
            base = g + (m + 1) * W
            continue
        u = _tdiv(usum, ucnt) if ucnt else wrap(u0 - (rg << FRAC), sf)
        d1 = wrap(wh[-2][3], sf)
        d2 = d1 + wrap(wh[-1][3] - wh[-2][3], sf)
        d = (d1 + d2) >> 1
        t2 = wrap(d - u, sf)                       # 2 tau, 1/256 chips
        sh = (t2 + (1 << (FRAC - 1))) >> FRAC      # timing shift in samples (half chips)
        e = u + (sh << (FRAC - 1))
        cfo = u + (t2 >> 1)
        ur = (u + (1 << (FRAC - 1))) >> FRAC
        sync = ((wh[-4][2] - ur) % N, (wh[-3][2] - ur) % N) if len(wh) >= 4 else (0, 0)
        p0 = g + sfd * W + (9 * N) // 2 + sh
        # ---- header block and payload
        ids, pks = [], []
        for i in range(8):
            r = _pair(xi, xq, p0 + i * W, cfg, False, e)
            if r is None:
                return frames
            ids.append(r[0])
            pks.append(r[1])
        fr = RxFrame(sfd_pos=g + sfd * W, payload_pos=p0, u=u, d=d, e=e, cfo=cfo, shift=sh, sync=sync,
                     n_pre=ucnt)
        if cfg.implicit is None:
            hdr, _, _ = model.decode_header(ids, sf)
            fr.hdr_ok = hdr.valid
            fr.header = hdr
            if not hdr.valid:
                fr.ids, fr.pks, fr.decoded, fr.ok = ids, pks, None, False
                frames.append(fr)
                base = p0 + 8 * W
                continue
            n_sym = model.n_payload_symbols(sf, hdr.length, hdr.cr, hdr.crc, cfg.ldro, False,
                                            hdr.long_interleaving, cfg.li_ldro)
        else:
            length, cr, crc = cfg.implicit
            fr.hdr_ok = True
            fr.header = None
            n_sym = model.n_payload_symbols(sf, length, cr, crc, cfg.ldro, True)
        for i in range(8, n_sym):
            r = _pair(xi, xq, p0 + i * W, cfg, False, e)
            if r is None:
                return frames
            ids.append(r[0])
            pks.append(r[1])
        fr.ids, fr.pks, fr.n_sym = ids, pks, n_sym
        fr.decoded = model.decode(ids, sf, cfg.ldro, cfg.implicit, cfg.li_ldro)
        fr.ok = fr.decoded.ok
        frames.append(fr)
        base = p0 + n_sym * W


# --- transmitter -----------------------------------------------------------------------------------------------

def tx_symbols(ids, sf, preamble=8, sync_word=0x12, signed_sync=False):
    """Frame as (kind, id, chips) with kind 0 = up, 1 = down (same layout as ``tx.frame_symbols``)."""
    N = 1 << sf
    hi, lo = (sync_word >> 4) & 0xF, sync_word & 0xF
    if signed_sync:
        hi = hi - 16 if hi >= 8 else hi
        lo = lo - 16 if lo >= 8 else lo
    syms = [(0, 0, N)] * preamble + [(0, (8 * hi) % N, N), (0, (8 * lo) % N, N)]
    syms += [(1, 0, N), (1, 0, N), (1, 0, N // 4)]
    syms += [(0, int(k) % N, N) for k in ids]
    return syms


def chirp_phase(sf, k, n, os_log):
    """24-bit phase of up-chirp id k at sample n (os = 2^os_log samples per chip), exact."""
    N = 1 << sf
    n = np.asarray(n, dtype=np.int64)
    P, o = PHASE_BITS, os_log
    ph = (n * n << (P - sf - 1 - 2 * o)) + ((k * n) << (P - sf - o)) - (n << (P - 1 - o))
    nw = (N - k) << o
    ph = ph - np.where(n >= nw, (n - nw) << (P - o), 0)
    return ph & ((1 << P) - 1)


def tx_samples(ids, sf, os_log=1, preamble=8, sync_word=0x12, signed_sync=False):
    """The transmitter's int16 (i, q) for one frame at 2^os_log samples per chip."""
    out_i, out_q = [], []
    for kind, k, chips in tx_symbols(ids, sf, preamble, sync_word, signed_sync):
        n = np.arange(chips << os_log)
        ph = chirp_phase(sf, 0 if kind else k, n, os_log)
        if kind:
            ph = (-ph) & ((1 << PHASE_BITS) - 1)
        idx = phase_index(ph)
        out_i.append(_COS[idx])
        out_q.append(_SIN[idx])
    return np.concatenate(out_i), np.concatenate(out_q)


def quantise(z, peak=24000.0, rms=None):
    """Complex float -> int16 (i, q): scaled so the largest component is ``peak`` (or the RMS is ``rms``)."""
    z = np.asarray(z)
    if rms is not None:
        g = rms / max(np.sqrt(np.mean(np.abs(z) ** 2)), 1e-30)
    else:
        g = peak / max(np.max(np.abs(np.concatenate([z.real, z.imag]))), 1e-30)
    i = np.clip(np.round(z.real * g), -32768, 32767).astype(np.int64)
    q = np.clip(np.round(z.imag * g), -32768, 32767).astype(np.int64)
    return i, q
