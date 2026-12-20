"""DSSS 1/2 Mbit/s receiver (IEEE 802.11-2020 clause 15) for reading 2.4 GHz beacons.

The OFDM front end (model.py) cannot see beacons an access point sends at a DSSS basic rate.
This receiver exists to identify transmitters (BSSID, SSID, beacon spacing) so the OFDM CSI
records can be attributed. Long PLCP preamble only (clause 15.2.3), DBPSK (1 Mbit/s) and DQPSK
(2 Mbit/s) PSDUs; CCK (clause 16) and short-preamble frames give headers at most.

Finding on air recordings: a fixed Barker-11 correlator does NOT work on one consumer access
point's DSSS beacons (best normalised match 0.65 even after a timing and frequency
search). Each 1 us symbol is nevertheless an exact copy (|rho| > 0.99) of one waveform with a
per-symbol sign, i.e. Barker chips through a strongly frequency-selective transmit path
(probably the same DSSS signal sent from more than one antenna with a delay). So the receiver
estimates the channel-matched symbol waveform blind: at 60 MS/s a 1 us symbol is exactly 60
samples, and after mixing to 2412 MHz (17 MHz x 1 us = 17 whole cycles) the symbol matrix of the
SYNC field is rank one; its principal right singular vector is the matched filter.

Path: 60 MS/s -> mix to channel centre -> squared-signal lag-60 detector (DBPSK-blind) ->
symbol offset + matched filter by SVD over 60 SYNC symbols -> per-block timing re-search ->
differential detection -> descrambler x^7 + x^4 + 1, self-synchronising (15.2.4) -> SFD 0xF3A0
-> PLCP header with CRC-16 (15.2.3.7) -> PSDU and FCS.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy import signal as sps

from .model import fcs, parse_mac_header, bits_to_bytes, nco60

BARKER = np.array([1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1], float)
SPC = 2                         # samples per chip at 22 MS/s
SPS = 11 * SPC                  # samples per symbol
SFD_BITS = np.array([(0xF3A0 >> i) & 1 for i in range(16)], np.uint8)   # LSB first
RATE_SIGNAL = {0x0A: 1, 0x14: 2, 0x37: 5.5, 0x6E: 11}


@dataclass
class DsssFrame:
    t: int                      # start (SFD end) at 20 MS/s
    rate: float = 0
    service: int = 0
    length_us: int = 0
    hdr_ok: bool = False
    psdu: bytes | None = None
    fcs_ok: bool = False
    header: dict | None = None
    end: int = 0
    clipped: bool = False
    w: np.ndarray | None = None     # channel-matched symbol waveform (60 samples, unit norm)
    sym_power: float = 0.0
    rank1: float = 0.0


def _to22_unused(x60, f_off_hz, n0=0):
    n = n0 + np.arange(len(x60))
    lo = np.exp(-2j * np.pi * (f_off_hz / 60e6) * (n % 60000000)).astype(np.complex64)
    return sps.resample_poly(x60.astype(np.complex64) * lo, 11, 30)


def crc16_plcp(bits):
    """CRC-16 CCITT (x^16 + x^12 + x^5 + 1), preset ones, ones complement, sent x^15 first."""
    crc = 0xFFFF
    for b in bits:
        fb = ((crc >> 15) & 1) ^ int(b)
        crc = (crc << 1) & 0xFFFF
        if fb:
            crc ^= 0x1021
    crc ^= 0xFFFF
    return np.array([(crc >> (15 - i)) & 1 for i in range(16)], np.uint8)


def descramble(b):
    """Self-synchronising descrambler: d[n] = r[n] ^ r[n-4] ^ r[n-7]."""
    b = np.asarray(b, np.uint8)
    d = b.copy()
    d[4:] ^= b[:-4]
    d[7:] ^= b[:-7]
    return d


def _ints(bits):
    return int(sum(int(v) << i for i, v in enumerate(bits)))


class DsssReceiver:
    """Blind channel-matched DSSS receiver on 60 MS/s samples already mixed to the channel centre."""

    def __init__(self, det_thr=0.4, det_us=40, pwr_k=6.0):
        # det_thr: |sum y^2[n] y^2*[n+60]| / sum |y^2||y^2| over 8 us. Noise and OFDM give ~0.1; a
        # clean DSSS symbol stream ~1; a two-path transmit path with 0.35 us spread ~0.5.
        self.det_thr = det_thr
        self.det_us = det_us
        self.pwr_k = pwr_k

    def detect(self, y):
        q = y * y
        prod = q[:-60] * np.conj(q[60:])
        pw = np.abs(q[:-60]) * np.abs(q[60:])
        W = 60 * 8
        cs = np.concatenate([[0], np.cumsum(prod[::4])])        # 15 MS/s resolution is plenty
        ps = np.concatenate([[0], np.cumsum(pw[::4])])
        w4 = W // 4
        mtr = np.abs(cs[w4:] - cs[:-w4]) / np.maximum(ps[w4:] - ps[:-w4], 1e-30)
        e = np.abs(y[::4]) ** 2
        es = np.concatenate([[0], np.cumsum(e)])
        epow = (es[w4:] - es[:-w4]) / w4
        noise = np.percentile(epow, 10)
        n = min(len(mtr), len(epow))
        good = (mtr[:n] > self.det_thr) & (epow[:n] > self.pwr_k * noise)
        d = np.diff(np.concatenate([[0], good.astype(np.int8), [0]]))
        st = np.where(d == 1)[0]
        en = np.where(d == -1)[0]
        hold = self.det_us * 15
        return [4 * a for a, b in zip(st, en) if b - a >= hold]

    def run(self, y, lo=0, hi=None):
        hi = len(y) if hi is None else hi
        out = []
        busy = -1
        for t in self.detect(y):
            if t < busy or not (lo <= t < hi):
                continue
            fr = self._decode(y, t)
            if fr is None:
                busy = t + 60 * 50
                continue
            out.append(fr)
            busy = fr.end
            # back-to-back frames (multi-BSSID beacon bursts ~10 us apart) merge into one detection
            while fr.fcs_ok and fr.end + 60 * 200 < len(y):
                nxt = self._decode(y, fr.end + 60 * 2)
                if nxt is None or not nxt.hdr_ok:
                    break
                out.append(nxt)
                fr = nxt
                busy = fr.end
        return out

    @staticmethod
    def _matched(y, st, nsym=60, top=4, skip_below=0.69):
        """Best symbol offset (0..59) by the rank-one ratio S0^2 / sum S^2 of the nsym x 60 symbol matrix,
        with the matched filter V[0]* of that offset.

        Speed (20 Dec 2026): the ratio of every offset comes from the 60 Gram matrices (diagonal blocks of one Gram of overlapping 119-sample rows)
        (float64, power iteration), then only the `top` best offsets get the original per-offset SVD, and the winner is chosen by
        the SVD ratio exactly as before (first maximum). Same (r, a, w) as the 60-SVD loop unless the true best
        offset is not among the top 4 of that ranking (never seen). 60 SVDs per call were 90 % of airmac's runtime."""
        if st < 0 or st + 59 + 60 * nsym > len(y):
            return None                      # the loop version returned None as soon as an offset ran past the end
        # all 60 offsets' Gram matrices are 60 x 60 blocks on the diagonal of one 119 x 119 Gram of overlapping rows
        R = np.lib.stride_tricks.sliding_window_view(y[st:st + 59 + 60 * nsym], 119)[::60][:nsym]
        R = R.astype(np.complex128)
        B = np.conj(R.T) @ R
        ii = np.arange(60)
        G = B[ii[:, None, None] + ii[None, :, None], ii[:, None, None] + ii[None, None, :]]     # (60, 60, 60)
        tr = np.real(np.trace(G, axis1=1, axis2=2))
        # lambda1 <= ||G||_F for a PSD Hermitian matrix: noise (ratio ~ 1/sqrt(60)) is rejected without iterating
        fb = np.sqrt(np.sum(np.abs(G) ** 2, axis=(1, 2))) / np.maximum(tr, 1e-300)
        if fb.max() < skip_below:
            k = int(np.argmax(fb))
            return (float(fb[k]), st + k, None)
        # largest eigenvalue by power iteration (Rayleigh quotient); only the ranking matters, the winner's ratio
        # comes from its SVD below. Where it matters (ratio near the 0.7 threshold) lambda1/lambda2 >= 2.3.
        v = np.ones((60, 60), np.complex128) + 1j * np.linspace(0, 1, 60)[None, :]
        for _ in range(24):
            v = (G @ v[:, :, None])[:, :, 0]
            v /= np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-300)
        lam = np.real(np.einsum("bi,bij,bj->b", np.conj(v), G, v))
        rf = lam / np.maximum(tr, 1e-300)
        if rf.max() < skip_below:
            # every caller rejects a ratio below 0.7; the Rayleigh quotient never exceeds lambda1, and near 0.7 it
            # has converged, so no offset can reach 0.7: skip the SVDs (w is not used on this path)
            k = int(np.argmax(rf))
            return (float(rf[k]), st + k, None)
        cand = np.sort(np.argsort(-rf, kind="stable")[:top])
        best = None
        for off in cand:
            a = st + int(off)
            seg = y[a:a + 60 * nsym].reshape(nsym, 60)
            _, S, V = np.linalg.svd(seg, full_matrices=False)
            r = S[0] ** 2 / np.sum(S ** 2)
            if best is None or r > best[0]:
                best = (r, a, V[0].conj())
        return best

    @staticmethod
    def _matched_ref(y, st, nsym=60):
        """The original 60-SVD scan (reference for tests)."""
        best = None
        for off in range(60):
            a = st + off
            if a + 60 * nsym > len(y):
                return None
            seg = y[a:a + 60 * nsym].reshape(nsym, 60)
            _, S, V = np.linalg.svd(seg, full_matrices=False)
            r = S[0] ** 2 / np.sum(S ** 2)
            if best is None or r > best[0]:
                best = (r, a, V[0].conj())
        return best

    @staticmethod
    def _symbols(y, a, w, nsym, block=64):
        """Symbol values with the window re-searched (+-2 samples) every block symbols."""
        out = []
        got = 0
        pos = a
        while got < nsym:
            nb = min(block, nsym - got)
            best = None
            for d in (-2, -1, 0, 1, 2):
                p = pos + d
                if p < 0 or p + 60 * nb > len(y):
                    continue
                v = y[p:p + 60 * nb].reshape(nb, 60) @ np.conj(w)
                e = np.sum(np.abs(v) ** 2)
                if best is None or e > best[0]:
                    best = (e, p, v)
            if best is None:
                break
            out.append(best[2])
            got += nb
            pos = best[1] + 60 * nb
        return (np.concatenate(out) if out else np.zeros(0, complex)), pos

    def _decode(self, y, t):
        m0 = self._matched(y, t + 60 * 8)
        if m0 is None or m0[0] < 0.7:
            return None
        rank1, a, w = m0
        v, _ = self._symbols(y, a, w, 300)
        if len(v) < 120:
            return None
        bits = (np.real(v[1:] * np.conj(v[:-1])) < 0).astype(np.uint8)
        d = descramble(bits)
        k = None
        for i in range(16, len(d) - 64):
            if np.array_equal(d[i:i + 16], SFD_BITS) and d[i - 8:i].all():
                k = i
                break
        if k is None:
            return None
        h = d[k + 16:k + 64]
        fr = DsssFrame(t=int((a + 60 * (k + 1)) / 3))        # SFD start, 20 MS/s index
        fr.w = w
        fr.rank1 = float(rank1)
        fr.sym_power = float(np.mean(np.abs(v[:k]) ** 2))
        fr.hdr_ok = bool(np.array_equal(crc16_plcp(h[:32]), h[32:48]))
        fr.rate = RATE_SIGNAL.get(_ints(h[:8]), 0)
        fr.service = _ints(h[8:16])
        fr.length_us = _ints(h[16:32])
        p0 = k + 64                                           # first PSDU bit index (bits[i] <- v[i+1])
        fr.end = a + 60 * (p0 + 1 + max(fr.length_us, 0))
        if not fr.hdr_ok or fr.rate not in (1, 2) or fr.length_us <= 0:
            fr.end = a + 60 * (p0 + 1)
            return fr
        nsym = p0 + 1 + fr.length_us
        v, endpos = self._symbols(y, a, w, nsym)
        if len(v) < nsym:
            return fr
        dv = v[1:] * np.conj(v[:-1])
        hb = (np.real(dv[:p0]) < 0).astype(np.uint8)
        if fr.rate == 1:
            pb = (np.real(dv[p0:p0 + fr.length_us]) < 0).astype(np.uint8)
        else:
            # DQPSK (15.4.6.5): dibit d0 d1: 00 -> 0, 01 -> +pi/2, 11 -> pi, 10 -> -pi/2
            q = np.round(np.angle(dv[p0:p0 + fr.length_us]) / (np.pi / 2)).astype(int) % 4
            tbl = {0: (0, 0), 1: (0, 1), 2: (1, 1), 3: (1, 0)}
            pb = np.array([b for x in q for b in tbl[x]], np.uint8)
        dd = descramble(np.concatenate([hb, pb]))[len(hb):]
        psdu = bits_to_bytes(dd)
        fr.psdu = psdu
        fr.fcs_ok = len(psdu) >= 4 and fcs(psdu[:-4]) == psdu[-4:]
        if fr.fcs_ok:
            fr.header = parse_mac_header(psdu)
        fr.end = int(endpos)
        return fr


def mix(x60, f_off_hz, n0=0):
    """x60 mixed by -f_off (complex64); the same product model.channelise() filters (model.nco60)."""
    return x60.astype(np.complex64) * nco60(len(x60), f_off_hz, n0)


def frames_in_file(path, fc=2412e6, lo=2429e6, secs=None, chunk=6_000_000):
    a = np.load(path, mmap_mode="r")
    n = len(a) if secs is None else min(len(a), int(secs * 60e6))
    rx = DsssReceiver()
    post = 660_000                         # 11 ms tail: a 400-byte beacon at 1 Mbit/s is 3.4 ms
    out = []
    for s0 in range(0, n, chunk):
        a1 = min(n, s0 + chunk + post)
        raw = np.asarray(a[s0:a1])
        y = mix(raw[:, 0].astype(np.float32) + 1j * raw[:, 1].astype(np.float32), fc - lo, n0=s0)
        for f in rx.run(y, 0, min(chunk, n - s0)):
            r0 = max(0, 3 * f.t - 60 * 144)
            f.clipped = bool((np.abs(raw[r0:f.end]) >= 2047).any())
            f.t += s0 // 3
            f.end += s0
            if any(abs(f.t - g.t) < 2000 for g in out[-8:]):   # chained decode ran into the next chunk
                continue
            out.append(f)
    return out


def dsss_profile(w):
    """|W(f)| of the channel-matched symbol waveform at 1 MHz bins, -8..+8 MHz (17 values).

    W = (Barker chips) x (transmit path) x (channel); the Barker part is the same every frame, so
    across frames of one transmitter the variation of |W| is the channel's (DSSS-derived CSI at
    1 MHz resolution). A circular time shift of w changes only the phase, not |W|.
    """
    W = np.fft.fft(w)
    return np.abs(W[np.arange(-8, 9) % 60])


def tx_frame(psdu: bytes, scr_state=0x1B, n0_phase=0.0):
    """Long-preamble 1 Mbit/s DSSS PPDU at 60 MS/s (for tests): SYNC 128 ones, SFD, header, PSDU.

    Scrambler (15.2.4): out[n] = in[n] ^ out[n-4] ^ out[n-7]; DBPSK: a 1 flips the phase.
    """
    length_us = 8 * len(psdu)
    hdr = np.array([(0x0A >> i) & 1 for i in range(8)] + [(0x04 >> i) & 1 for i in range(8)]
                   + [(length_us >> i) & 1 for i in range(16)], np.uint8)
    hdr = np.concatenate([hdr, crc16_plcp(hdr)])
    from .model import bytes_to_bits
    bits = np.concatenate([np.ones(128, np.uint8), SFD_BITS, hdr, bytes_to_bits(psdu)])
    reg = [(scr_state >> i) & 1 for i in range(7)]          # reg[0] = out[n-1] ... reg[6] = out[n-7]
    sc = np.empty_like(bits)
    for i, b in enumerate(bits):
        o = int(b) ^ reg[3] ^ reg[6]
        sc[i] = o
        reg = [o] + reg[:6]
    ph = n0_phase + np.pi * np.cumsum(sc)
    chip = (np.arange(60) * 11) // 60
    sym = BARKER[chip]
    return (np.exp(1j * ph)[:, None] * sym[None, :]).ravel()
