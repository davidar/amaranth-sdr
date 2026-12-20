"""802.11 frame census and SIFS/ACK timing from air recordings (int16 I/Q at 60 MS/s).

    python -m amaranth_wifi.airmac AIR.npy [AIR2.npy ...] --out DIR [--fc 2412e6] [--jobs N | --workers N]
    (--jobs: files in parallel; --workers: chunks of one file in parallel. BLAS is limited to one thread per process.
    Inner loops run in C (fastdsp.py, gcc at first import, bit-identical; AMARANTH_WIFI_NO_C=1 for the numpy path).)
    python -m amaranth_wifi.airmac --report DIR          # tables over every DIR/*.airmac.json

One pass per file decodes every frame on one 20 MHz channel with both PHYs:
- OFDM (model.Receiver with all eight legacy rates decoded; HT-mixed frames from HT-SIG only, payload not
  decoded; HE recognised from RL-SIG only).
- DSSS (dsss.DsssReceiver extended here: long AND short PLCP preamble, 1 and 2 Mbit/s PSDUs decoded, CCK
  5.5/11 Mbit/s PLCP header only, carrier offset per frame, chained decode of back-to-back frames such as a
  DSSS ACK 10 us after a DSSS data frame).

Timing definitions (all in us from the first sample of the file, from raw 60 MS/s sample indices; the
channeliser's group delay is removed, so OFDM and DSSS times share one origin):
- OFDM PPDU start t0 = LTF1 cross-correlation peak - 192 samples at 20 MS/s (STF 8 us + GI2 1.6 us). The
  peak is the strongest path; LTF timing precision is one 20 MS/s sample (50 ns).
- OFDM end t1 = t0 + 20 us (preamble + L-SIG) + 4 us x N_SYM from L-SIG rate and LENGTH (legacy), or the HT
  TXTIME from HT-SIG (MCS, length, STBC, short GI) for HT-mixed. This is the last sample of the last symbol.
  The 6 us ERP signal extension is NOT part of t1: on air it is silence.
- DSSS t0 = first SFD symbol - 128 us (long) or - 56 us (short); t1 = PSDU start + LENGTH us. Symbol
  boundaries come from the blind matched filter's alignment (the offset whose 60-sample blocks are rank
  one); a transmit path with delay spread shifts that by up to a few hundred ns.
- Energy edges e0/e1 (PHY-independent cross-check): -3 dB crossing of the in-frame median power, power
  smoothed with a centred 0.4 us boxcar on the channelised 20 MS/s stream (unbiased for a step edge).
- gap = response t0 - eliciting frame t1 (nominal), egap = response e0 - eliciting e1 (energy).
  For an ERP-OFDM eliciting frame the standard gap is aSIFSTime 10 + signal extension 6 = 16 us; for a DSSS
  eliciting frame it is 10 us (no extension). Both receive paths through our radio cancel in the difference.
"""
from __future__ import annotations

import argparse
import collections
import glob
import json
import os
import sys
import time
from dataclasses import asdict, dataclass, field

import numpy as np

from . import dsss
from . import model as m

RAIL = 2047
FS60 = 60e6
SFD_SHORT = np.array([(0x05CF >> i) & 1 for i in range(16)], np.uint8)     # time-reversed long SFD (15.2.3.3)
HT_NDBPS = {0: 26, 1: 52, 2: 78, 3: 104, 4: 156, 5: 208, 6: 234, 7: 260}  # one stream, 20 MHz (19.5)

MGMT = {0: "assoc-req", 1: "assoc-resp", 2: "reassoc-req", 3: "reassoc-resp", 4: "probe-req", 5: "probe-resp",
        8: "beacon", 9: "atim", 10: "disassoc", 11: "auth", 12: "deauth", 13: "action", 14: "action-noack"}
CTRL = {4: "beamforming-poll", 5: "ndp-announce", 7: "ctrl-wrapper", 8: "block-ack-req", 9: "block-ack",
        10: "ps-poll", 11: "rts", 12: "cts", 13: "ack", 14: "cf-end"}
DATA = {0: "data", 4: "null", 8: "qos-data", 12: "qos-null"}
RESPONSES = ("ack", "cts", "block-ack")
# Census thresholds, lower than the sensing defaults (0.8 / 4 / 6) so weak stations (one measured station arrived
# ~40 dB below its AP) are found; false candidates die at L-SIG parity/rate or the PLCP CRC.
OFDM_DET_THR, OFDM_PWR_K, DSSS_PWR_K = 0.6, 2.0, 3.0


def kind_name(ftype, sub):
    if ftype == 0:
        return MGMT.get(sub, f"mgmt{sub}")
    if ftype == 1:
        return CTRL.get(sub, f"ctrl{sub}")
    if ftype == 2:
        return DATA.get(sub, f"data{sub}")
    return f"type{ftype}/{sub}"


# ---------------------------------------------------------------------------------------------------- records
@dataclass
class Rec:
    t0: float                   # PPDU start, us (nominal, from the PHY's own timing)
    t1: float                   # PPDU end, us (last sample, signal extension excluded)
    phy: str                    # ofdm | ht | he | dsss-long | dsss-short
    rate: str                   # "6".."54", "1", "2", "5.5", "11", "mcs3", "?"
    length: int = 0             # PSDU bytes (DSSS CCK: from LENGTH us, approximate)
    hdr_ok: bool = False        # L-SIG (+ HT-SIG CRC) or PLCP header CRC passed
    fcs_ok: bool = False
    kind: str = ""              # frame kind name when FCS ok
    ftype: int = -1
    sub: int = -1
    retry: int = 0
    pwrmgt: int = 0
    dur: int = -1
    addr1: str = ""
    addr2: str = ""
    addr3: str = ""
    seq: int = -1
    snr_db: float = 0.0
    cfo_hz: float = float("nan")
    peak: int = 0               # max |I|,|Q| of the raw ADC samples over the PPDU (other channels included)
    rails: int = 0              # raw samples at the rails over the PPDU
    pwr_db: float = 0.0         # in-frame median power on the channel, dB re 1 LSB^2 (20 MS/s stream)
    e0: float = float("nan")    # energy start, us
    e1: float = float("nan")    # energy end, us
    ssid: str | None = None
    extra: dict = field(default_factory=dict)


def ht_txtime_us(ht):
    """TXTIME of an HT-mixed PPDU from HT-SIG (19.4.3): L-part 20 + HT-SIG 8 + HT-STF 4 + 4 per HT-LTF + data."""
    ndbps = HT_NDBPS.get(ht["mcs"] & 7)
    if ndbps is None or ht.get("cbw40"):
        return None
    nss = (ht["mcs"] >> 3) + 1
    nsts = nss + ht["stbc"]
    nltf = {1: 1, 2: 2, 3: 4, 4: 4}[min(nsts, 4)]
    nd = ndbps * nss
    nsym = -(-(8 * ht["length"] + 16 + 6) // nd)
    if ht["stbc"]:
        nsym += nsym & 1
    tsym = 3.6 if ht["sgi"] else 4.0
    data = tsym * nsym                       # exact SGI symbol time (the L-SIG duration rounds this up to 4 us)
    return 20 + 8 + 4 + 4 * nltf + data


# ---------------------------------------------------------------------------------------------------- DSSS
@dataclass
class DsssX(dsss.DsssFrame):
    preamble: str = "long"
    t0_60: int = 0              # PPDU start, 60 MS/s sample index
    psdu0_60: int = 0           # first PSDU symbol
    cfo_hz: float = float("nan")
    dqpsk_conj: bool = False


class DsssRx(dsss.DsssReceiver):
    """DsssReceiver plus short preamble, CCK headers, carrier offset, and chained decode after any header."""

    def __init__(self, **kw):
        kw.setdefault("det_us", 30)            # short SYNC is 56 us
        super().__init__(**kw)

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
            # a response (ACK) SIFS after a DSSS frame, or a multi-BSSID beacon burst, merges into one detection
            while fr.hdr_ok and fr.end + 60 * 200 < len(y):
                nxt = None
                for d in (2, 12, 30):
                    nxt = self._decode(y, fr.end + 60 * d)
                    if nxt is not None and nxt.hdr_ok:
                        break
                if nxt is None or not nxt.hdr_ok:
                    break
                out.append(nxt)
                fr = nxt
                busy = fr.end
        return out

    def _decode(self, y, t):
        m0 = self._matched(y, t + 60 * 8)
        if m0 is None or m0[0] < 0.7:
            return None
        rank1, a, w = m0
        v, _ = self._symbols(y, a, w, 300)
        if len(v) < 120:
            return None
        dv = v[1:] * np.conj(v[:-1])
        bits = (np.real(dv) < 0).astype(np.uint8)
        d = dsss.descramble(bits)
        k = None
        pre = None
        for i in range(16, len(d) - 64):
            if d[i - 8:i].all() and np.array_equal(d[i:i + 16], dsss.SFD_BITS):
                k, pre = i, "long"
                break
            if not d[i - 8:i].any() and np.array_equal(d[i:i + 16], SFD_SHORT):
                k, pre = i, "short"
                break
        if k is None:
            return None
        fr = DsssX(t=int((a + 60 * (k + 1)) / 3))
        fr.preamble = pre
        fr.w = w
        fr.rank1 = float(rank1)
        fr.sym_power = float(np.mean(np.abs(v[:k]) ** 2))
        z = np.sum(dv[:k] ** 2)
        fr.cfo_hz = float(np.angle(z) / 2 / (2 * np.pi * 1e-6))
        fr.t0_60 = a + 60 * (k + 1 - (128 if pre == "long" else 56))
        if pre == "long":
            h = d[k + 16:k + 64]
            p0 = k + 64                        # dv index of the first PSDU symbol transition
            hb_bits = bits[:p0]
            fr.hdr_ok = bool(np.array_equal(dsss.crc16_plcp(h[:32]), h[32:48]))
        else:
            # short PLCP header: 48 bits as 24 DQPSK symbols; try both rotation senses (I/Q convention)
            p0 = k + 16 + 24
            if p0 + 1 > len(dv):
                return None
            hb_bits = None
            for conj in (False, True):
                q = self._dq(dv[k + 16:p0], conj)
                cand = np.concatenate([bits[:k + 16], q])
                dd = dsss.descramble(cand)
                h = dd[k + 16:k + 64]
                if np.array_equal(dsss.crc16_plcp(h[:32]), h[32:48]):
                    fr.hdr_ok, fr.dqpsk_conj, hb_bits = True, conj, cand
                    break
            if hb_bits is None:
                hb_bits = np.concatenate([bits[:k + 16], self._dq(dv[k + 16:p0], False)])
                h = dsss.descramble(hb_bits)[k + 16:k + 64]
        fr.rate = dsss.RATE_SIGNAL.get(dsss._ints(h[:8]), 0)
        fr.service = dsss._ints(h[8:16])
        fr.length_us = dsss._ints(h[16:32])
        fr.psdu0_60 = a + 60 * (p0 + 1)
        fr.end = fr.psdu0_60 + 60 * max(fr.length_us, 0)
        if not fr.hdr_ok or fr.length_us <= 0 or fr.length_us > 20000:
            fr.end = fr.psdu0_60
            fr.hdr_ok = False if fr.length_us > 20000 else fr.hdr_ok
            return fr
        if fr.rate not in (1, 2):
            return fr                          # CCK: header (rate, length, end time) only
        nb = fr.length_us if fr.rate == 1 else fr.length_us     # one symbol per us at both rates
        nsym = p0 + 1 + nb
        v, endpos = self._symbols(y, a, w, nsym)
        if len(v) < nsym:
            return fr
        dv = v[1:] * np.conj(v[:-1])
        if fr.rate == 1:
            pb = (np.real(dv[p0:p0 + nb]) < 0).astype(np.uint8)
        else:
            pb = self._dq(dv[p0:p0 + nb], fr.dqpsk_conj)
        dd = dsss.descramble(np.concatenate([hb_bits, pb]))[len(hb_bits):]
        psdu = m.bits_to_bytes(dd)
        fr.psdu = psdu
        fr.fcs_ok = len(psdu) >= 4 and m.fcs(psdu[:-4]) == psdu[-4:]
        if not fr.fcs_ok and fr.rate == 2 and pre == "long":
            dd = dsss.descramble(np.concatenate([hb_bits, self._dq(dv[p0:p0 + nb], True)]))[len(hb_bits):]
            p2 = m.bits_to_bytes(dd)
            if len(p2) >= 4 and m.fcs(p2[:-4]) == p2[-4:]:
                fr.psdu, fr.fcs_ok, fr.dqpsk_conj = p2, True, True
        if fr.fcs_ok:
            fr.header = m.parse_mac_header(fr.psdu)
        return fr

    @staticmethod
    def _dq(dv, conj):
        """DQPSK dibits (15.4.6.5): 00 -> 0, 01 -> +pi/2, 11 -> pi, 10 -> -pi/2."""
        ang = np.angle(np.conj(dv) if conj else dv)
        q = np.round(ang / (np.pi / 2)).astype(int) % 4
        tbl = np.array([[0, 0], [0, 1], [1, 1], [1, 0]], np.uint8)
        return tbl[q].ravel()


def tx_dsss(psdu: bytes, rate=1, short=False, scr_state=None):
    """DSSS PPDU at 60 MS/s for tests: long (SYNC 128 ones, SFD F3A0, header at 1M) or short preamble (SYNC 56
    zeros, SFD 05CF, header at 2M DQPSK); PSDU at 1 (DBPSK) or 2 Mbit/s (DQPSK). Ideal Barker chips."""
    length_us = 8 * len(psdu) // rate
    sig = {1: 0x0A, 2: 0x14}[rate]
    hdr = np.array([(sig >> i) & 1 for i in range(8)] + [(0x04 >> i) & 1 for i in range(8)]
                   + [(length_us >> i) & 1 for i in range(16)], np.uint8)
    hdr = np.concatenate([hdr, dsss.crc16_plcp(hdr)])
    if short:
        pre = np.concatenate([np.zeros(56, np.uint8), SFD_SHORT])
        seed = 0x6C if scr_state is None else scr_state
    else:
        pre = np.concatenate([np.ones(128, np.uint8), dsss.SFD_BITS])
        seed = 0x1B if scr_state is None else scr_state
    bits = np.concatenate([pre, hdr, m.bytes_to_bits(psdu)])
    reg = [(seed >> i) & 1 for i in range(7)]
    sc = np.empty_like(bits)
    for i, b in enumerate(bits):
        o = int(b) ^ reg[3] ^ reg[6]
        sc[i] = o
        reg = [o] + reg[:6]
    # symbol phases: DBPSK for the preamble (and the long header), DQPSK for everything sent at 2 Mbit/s
    if short and rate == 1:
        raise ValueError("short preamble needs a 2 Mbit/s PSDU here")
    n1 = len(pre) + (0 if short else 48)
    inc = list(np.pi * sc[:n1])
    rest = sc[n1:]
    if rate == 2 or short:
        tbl = {(0, 0): 0, (0, 1): np.pi / 2, (1, 1): np.pi, (1, 0): -np.pi / 2}
        inc += [tbl[(int(rest[2 * i]), int(rest[2 * i + 1]))] for i in range(len(rest) // 2)]
    else:
        inc += list(np.pi * rest)
    ph = np.cumsum(inc)
    chip = (np.arange(60) * 11) // 60
    return (np.exp(1j * ph)[:, None] * dsss.BARKER[chip][None, :]).ravel()


# ---------------------------------------------------------------------------------------------------- file pass
def _edges(ps, i0, i1, a=40, b=60):
    """Energy start/end (20 MS/s indices) near nominal i0/i1: -3 dB of the in-frame median power."""
    n = len(ps)
    lo, hi = max(0, i0 + 8), min(n, i1 - 8)
    if hi - lo < 8:
        lo, hi = max(0, i0), min(n, i1)
    if hi <= lo:
        return float("nan"), float("nan"), 0.0
    med = float(np.median(ps[lo:hi]))
    lev = 0.5 * med
    s0, s1 = max(0, i0 - a), min(n, i0 + b)
    w = np.where(ps[s0:s1] > lev)[0]
    e0 = s0 + w[0] if len(w) else float("nan")
    s0, s1 = max(0, i1 - b), min(n, i1 + a)
    w = np.where(ps[s0:s1] > lev)[0]
    e1 = s0 + w[-1] + 1 if len(w) else float("nan")
    return e0, e1, med


def _fill_header(r, h):
    r.ftype, r.sub = h["type"], h["subtype"]
    r.kind = kind_name(r.ftype, r.sub)
    r.retry = (h["fc"] >> 11) & 1
    r.pwrmgt = (h["fc"] >> 12) & 1
    r.dur = h["dur"]
    r.addr1 = h.get("addr1", "")
    r.addr2 = h.get("addr2", "")
    r.addr3 = h.get("addr3", "")
    r.seq = h.get("seq", -1)
    r.ssid = h.get("ssid")
    if "timestamp_us" in h:                         # beacon / probe response: the transmitter's TSF field
        r.extra["timestamp_us"] = h["timestamp_us"]; r.extra["beacon_interval_tu"] = h["beacon_interval_tu"]


PRE, POST = 600, 720_000                           # 12 ms tail: a 1500-byte frame at 1 Mbit/s is 12.2 ms


def _census_chunk(path, s0, n, fc, lo, chunk):
    """Decode one chunk [s0, s0 + chunk) (with PRE/POST context): (OFDM records, DSSS candidates as (key, record)).
    Independent of every other chunk; census_file merges them in order and applies the cross-chunk DSSS
    de-duplication there, so the result does not depend on how chunks are scheduled."""
    a = np.load(path, mmap_mode="r")
    orx = m.Receiver(data_rates=tuple(m.RATE_BITS), det_thr=OFDM_DET_THR, pwr_k=OFDM_PWR_K)
    drx = DsssRx(pwr_k=DSSS_PWR_K)
    W = 8                                          # 0.4 us boxcar at 20 MS/s
    a0 = max(0, s0 - PRE)
    a0 -= a0 % 3
    a1 = min(n, s0 + chunk + POST)
    raw = np.ascontiguousarray(a[a0:a1])
    if m._fast is not None and m._fast.lib is not None and m._fast.mix_ok:
        # one C pass: int16 -> complex64, NCO mix, max(|I|,|Q|); bit-identical to the numpy lines below
        yd, absraw = m._fast.mix_raw(raw, -2 * np.pi * ((fc - lo) / 60e6), a0)
    else:
        x = raw[:, 0].astype(np.float32) + 1j * raw[:, 1].astype(np.float32)
        yd = dsss.mix(x, fc - lo, n0=a0)          # one mix for both PHYs (channelise() mixes identically)
        absraw = np.maximum(np.abs(raw[:, 0]), np.abs(raw[:, 1]))
    y = m.decimate3(yd)
    pw = np.abs(y.astype(np.complex128)) ** 2
    cs = np.concatenate([[0], np.cumsum(pw)])
    ps = np.full(len(pw), np.nan)
    ps[W // 2:len(pw) - W // 2] = (cs[W:] - cs[:-W])[:len(pw) - W] / W
    ps = np.nan_to_num(ps)
    lo20 = (s0 - a0) // 3
    hi20 = (min(n, s0 + chunk) - a0) // 3
    ofdm, cands = [], []

    def finish(r, i0_20, i1_20):
        r0, r1 = max(0, 3 * i0_20), min(len(raw), 3 * i1_20)
        if r1 > r0:
            r.peak = int(absraw[r0:r1].max())
            r.rails = int(np.sum(absraw[r0:r1] >= RAIL))
        e0, e1, med = _edges(ps, i0_20, i1_20)
        r.pwr_db = float(10 * np.log10(max(med, 1e-30)))
        r.e0 = (e0 * 3 + a0) / FS60 * 1e6
        r.e1 = (e1 * 3 + a0) / FS60 * 1e6
        return r

    for f in orx.run(y, lo20, hi20):
        if not f.sig_ok:
            continue
        st = f.t_ltf + orx.backoff - 192          # STF start, local 20 MS/s
        if f.fmt == "ht" and f.ht:
            tt = ht_txtime_us(f.ht)
            dur_us = tt if tt is not None else 20 + 4 * orx._nsym(f)
            rate = f"mcs{f.ht['mcs']}"
            ln = f.ht["length"]
        else:
            dur_us = 20 + 4 * orx._nsym(f)
            rate = str(f.rate) if f.fmt == "legacy" else "?"
            ln = f.length
        i1 = st + int(round(dur_us * 20))
        r = Rec(t0=(3 * st + a0) / FS60 * 1e6, t1=(3 * i1 + a0) / FS60 * 1e6,
                phy={"legacy": "ofdm", "ht": "ht", "he": "he"}.get(f.fmt, "ofdm?"), rate=rate, length=ln,
                hdr_ok=True, fcs_ok=bool(f.fcs_ok), snr_db=float(f.snr_db), cfo_hz=float(f.cfo_hz))
        if f.fmt == "ht" and f.ht:
            r.extra = {"stbc": f.ht["stbc"], "sgi": f.ht["sgi"], "lsig_len": f.length}
        if f.fcs_ok and f.header:
            _fill_header(r, f.header)
        ofdm.append(finish(r, st, i1))

    for f in drx.run(yd, s0 - a0, min(n, s0 + chunk) - a0):
        key = f.t0_60 + a0
        t1_60 = f.end if f.hdr_ok else f.psdu0_60
        r = Rec(t0=(f.t0_60 + a0) / FS60 * 1e6, t1=(t1_60 + a0) / FS60 * 1e6,
                phy=f"dsss-{f.preamble}", rate=(str(f.rate) if f.rate != 5.5 else "5.5") if f.hdr_ok else "?",
                length=int(f.length_us * (f.rate or 0) / 8) if f.hdr_ok else 0, hdr_ok=bool(f.hdr_ok),
                fcs_ok=bool(f.fcs_ok), cfo_hz=f.cfo_hz,
                snr_db=float("nan"))
        r.extra = {"t0_60": int(f.t0_60 + a0), "rank1": round(f.rank1, 3), "service": f.service,
                   "length_us": f.length_us, "dqpsk_conj": f.dqpsk_conj}
        if f.fcs_ok and f.header:
            _fill_header(r, f.header)
            if f.rate in (1, 2):
                r.length = len(f.psdu)
        cands.append((key, finish(r, f.t0_60 // 3, t1_60 // 3)))
    return ofdm, cands


def census_file(path, fc=2412e6, lo=2429e6, secs=None, chunk=6_000_000, workers=1):
    """Every frame in one file. workers > 1 decodes chunks in parallel processes (same records, merged in order)."""
    a = np.load(path, mmap_mode="r")
    n = len(a) if secs is None else min(len(a), int(secs * FS60))
    starts = list(range(0, n, chunk))
    if workers > 1 and len(starts) > 1:
        from concurrent.futures import ProcessPoolExecutor
        import multiprocessing as mp
        with ProcessPoolExecutor(min(workers, len(starts)), mp_context=mp.get_context("spawn"),
                                 initializer=_init_worker) as ex:
            parts = list(ex.map(_census_chunk, *zip(*[(path, s0, n, fc, lo, chunk) for s0 in starts])))
    else:
        parts = (_census_chunk(path, s0, n, fc, lo, chunk) for s0 in starts)
    recs = []
    for ofdm, cands in parts:
        recs.extend(ofdm)
        seen = set()
        for key, r in cands:
            # a DSSS frame already recorded (chained decode, or the previous chunk's tail) is skipped
            if key in seen or any(abs(key - int(rr.extra.get("t0_60", -10 ** 9))) < 600 for rr in recs[-30:]):
                continue
            seen.add(key)
            recs.append(r)
    recs.sort(key=lambda r: r.t0)
    return recs


# ---------------------------------------------------------------------------------------------------- analysis
def classify(recs, tol_hz=2500.0):
    """Transmitter label per frame: 'AP' (a beacon's BSSID, or the AP's CFO for frames without a TA),
    'sta:<addr2>' for decoded stations, 'cfo:<kHz>' otherwise. Returns (labels, AP addr set, AP CFO)."""
    ap = {r.addr2 for r in recs if r.kind == "beacon" and r.addr2}
    ap_cfo = [r.cfo_hz for r in recs if r.addr2 in ap and np.isfinite(r.cfo_hz)]
    ap_c = float(np.median(ap_cfo)) if ap_cfo else float("nan")
    # CFO of each decoded station
    sta = collections.defaultdict(list)
    for r in recs:
        if r.addr2 and r.addr2 not in ap and np.isfinite(r.cfo_hz):
            sta[r.addr2].append(r.cfo_hz)
    sta_c = {k: float(np.median(v)) for k, v in sta.items()}
    labels = []
    for r in recs:
        if r.addr2 in ap:
            labels.append("AP")
        elif r.addr2:
            labels.append(f"sta:{r.addr2}")
        elif np.isfinite(r.cfo_hz) and np.isfinite(ap_c) and abs(r.cfo_hz - ap_c) < tol_hz:
            labels.append("AP?")                  # by CFO (ACK/CTS carry no TA)
        elif np.isfinite(r.cfo_hz):
            best = min(sta_c.items(), key=lambda kv: abs(kv[1] - r.cfo_hz), default=None)
            if best and abs(best[1] - r.cfo_hz) < tol_hz:
                labels.append(f"sta?:{best[0]}")
            else:
                labels.append(f"cfo:{r.cfo_hz / 1e3:+.1f}k")
        else:
            labels.append("?")
    return labels, ap, ap_c


def pair_responses(recs, labels, max_gap_us=60.0, ap_addrs=()):
    """Pair each ACK / CTS / BlockAck with the frame that ended just before it. Returns dicts."""
    out = []
    for i, r in enumerate(recs):
        if r.kind not in RESPONSES:
            continue
        prev = None
        for j in range(i - 1, max(-1, i - 40), -1):
            q = recs[j]
            if q.t1 <= r.t0 + 2.0 and q.t0 < r.t0 - 5:
                if prev is None or q.t1 > prev[1].t1:
                    prev = (j, q)
            if q.t1 < r.t0 - 3000:
                break
        if prev is None:
            continue
        j, q = prev
        gap = r.t0 - q.t1
        if not (-2.0 <= gap <= max_gap_us):
            continue
        match = None
        if q.addr2:
            match = (q.addr2 == r.addr1)
        # the responder is the eliciting frame's RA (an ACK carries no TA; CFO alone is ambiguous here because
        # several stations sit within 1-3 kHz of the AP's -14.5 kHz)
        by = labels[i]
        if q.fcs_ok and q.addr1:
            by = "AP" if q.addr1 in ap_addrs else f"sta:{q.addr1}"
        out.append({"t": round(r.t0, 3), "resp": r.kind, "resp_phy": r.phy, "resp_rate": r.rate,
                    "resp_by": by, "resp_by_cfo": labels[i], "elicit": q.kind or f"({q.phy} {q.rate}M len{q.length})",
                    "elicit_phy": q.phy, "elicit_rate": q.rate, "elicit_by": labels[j], "ra_match": match,
                    "gap_us": round(gap, 3), "egap_us": round(r.e0 - q.e1, 3) if np.isfinite(r.e0 - q.e1) else None,
                    "resp_dur": r.dur, "elicit_dur": q.dur, "elicit_len": q.length,
                    "dur_check_us": (q.dur - (r.t1 - r.t0) - gap) if q.dur >= 0 else None,
                    "resp_cfo": round(r.cfo_hz, 0), "elicit_cfo": round(q.cfo_hz, 0)})
    return out


def retries(recs, acks):
    """Retransmissions: same TA, same seq, Retry=1, earlier copy seen. Gap from the copy's end to the retry."""
    acked = {round(p["t"], 3) for p in acks}
    by = collections.defaultdict(list)
    for r in recs:
        if r.fcs_ok and r.addr2 and r.seq >= 0 and r.ftype in (0, 2) and r.addr1 != "ff:ff:ff:ff:ff:ff":
            by[(r.addr2, r.seq, r.ftype, r.sub)].append(r)
    out = []
    for k, rl in by.items():
        for a_, b_ in zip(rl, rl[1:]):
            if b_.retry:
                out.append({"ta": k[0], "seq": k[1], "kind": a_.kind, "rate1": a_.rate, "rate2": b_.rate,
                            "phy1": a_.phy, "phy2": b_.phy, "gap_us": round(b_.t0 - a_.t1, 2), "t": round(a_.t0, 1)})
    return out


def analyse(recs, path=""):
    labels, ap, ap_c = classify(recs)
    acks = pair_responses(recs, labels, ap_addrs=ap)
    rt = retries(recs, acks)
    return {"file": path, "n": len(recs), "ap_addrs": sorted(ap), "ap_cfo_hz": ap_c,
            "records": [dict(asdict(r), label=l) for r, l in zip(recs, labels)], "responses": acks, "retries": rt}


def _job(args):
    path, out, fc, lo, secs = args[:5]
    workers = args[5] if len(args) > 5 else 1
    t0 = time.time()
    print(f"start {path}", file=sys.stderr, flush=True)
    recs = census_file(path, fc, lo, secs, workers=workers)
    A = analyse(recs, path)
    A["runtime_s"] = round(time.time() - t0, 1)
    meta = path[:-4] + ".json"
    if os.path.exists(meta):
        A["meta"] = json.load(open(meta))
    fn = os.path.join(out, os.path.basename(path)[:-4] + ".airmac.json")
    json.dump(A, open(fn, "w"), default=lambda o: None if isinstance(o, float) and not np.isfinite(o) else str(o))
    return fn, len(recs), A["runtime_s"]


# ---------------------------------------------------------------------------------------------------- report
def _stats(v):
    v = np.asarray([x for x in v if x is not None and np.isfinite(x)], float)
    if not len(v):
        return "n=0"
    return (f"n={len(v)} median {np.median(v):.2f} mean {v.mean():.2f} sd {v.std():.2f} "
            f"p5 {np.percentile(v, 5):.2f} p95 {np.percentile(v, 95):.2f} min {v.min():.2f} max {v.max():.2f}")


def report(d):
    files = sorted(glob.glob(os.path.join(d, "*.airmac.json")))
    A = []
    for f in files:
        a = json.load(open(f))
        recs = [Rec(**{k: (float("nan") if v is None and k in ("cfo_hz", "e0", "e1") else v)
                       for k, v in r.items() if k in Rec.__dataclass_fields__}) for r in a["records"]]
        b = analyse(recs, a["file"])          # current analysis code over the stored decode
        b["meta"] = a.get("meta")
        A.append(b)
    print(f"# airmac report over {len(A)} files in {d}\n")
    allrec, allresp, allrt = [], [], []
    for a in A:
        g = (a.get("meta") or {}).get("gain")
        for r in a["records"]:
            r["file"] = os.path.basename(a["file"])
            r["gain"] = g
        allrec += a["records"]
        for p in a["responses"]:
            p["file"] = os.path.basename(a["file"])
        allresp += a["responses"]
        allrt += a["retries"]
    ap = set().union(*[set(a["ap_addrs"]) for a in A]) if A else set()
    print("AP addresses (beacon BSSIDs):", sorted(ap))
    print("AP CFO per file (kHz):", [round((a["ap_cfo_hz"] or 0) / 1e3, 2) for a in A])
    print()
    # census by phy/rate
    print("## Frames by PHY and rate (header ok)")
    c = collections.Counter((r["phy"], r["rate"]) for r in allrec if r["hdr_ok"])
    for k, v in sorted(c.items()):
        print(f"  {k[0]:10s} {k[1]:>6s}  {v}")
    fo = sum(1 for r in allrec if r["phy"] in ("ofdm", "ht", "he"))
    ht = sum(1 for r in allrec if r["phy"] == "ht")
    he = sum(1 for r in allrec if r["phy"] == "he")
    ofdm_fcs = [r for r in allrec if r["phy"] == "ofdm"]
    print(f"  OFDM frames (L-SIG ok): {fo}; HT {ht} ({100 * ht / max(fo, 1):.1f}%), HE {he}; legacy FCS ok "
          f"{sum(r['fcs_ok'] for r in ofdm_fcs)}/{len(ofdm_fcs)}")
    ds = [r for r in allrec if r["phy"].startswith("dsss")]
    print(f"  DSSS frames: {len(ds)}; header ok {sum(r['hdr_ok'] for r in ds)}; FCS ok {sum(r['fcs_ok'] for r in ds)}")
    print()
    print("## Decoded frames: kind x PHY/rate x transmitter class")
    def cls(r):
        lab = r["label"]
        return "AP" if lab.startswith("AP") else ("STA" if lab.startswith("sta") else "unknown")
    c = collections.Counter((r["kind"], cls(r), f"{r['phy']}/{r['rate']}") for r in allrec if r["fcs_ok"])
    for k, v in sorted(c.items()):
        print(f"  {k[0]:14s} {k[1]:7s} {k[2]:14s} {v}")
    print()
    print("## Stations (decoded TA): kinds and PHY/rates, CFO")
    st = collections.defaultdict(list)
    for r in allrec:
        if r["fcs_ok"] and r["addr2"] and r["addr2"] not in ap:
            st[r["addr2"]].append(r)
    for s, rl in sorted(st.items(), key=lambda kv: -len(kv[1])):
        kinds = collections.Counter(f"{r['kind']}@{r['phy']}/{r['rate']}" for r in rl)
        cf = [r["cfo_hz"] for r in rl if r["cfo_hz"] is not None]
        la = int(s.split(":")[0], 16) & 2
        pk = [r["peak"] for r in rl]
        print(f"  {s} ({'local/random' if la else 'global'}) n={len(rl)} cfo {np.median(cf) / 1e3 if cf else float('nan'):+.2f} kHz "
              f"(sd {np.std(cf) / 1e3 if cf else 0:.2f}) peak median {int(np.median(pk))} ra={collections.Counter(r['addr1'] for r in rl).most_common(2)}")
        print(f"      {dict(kinds)}")
    print()
    print("## SIFS responses (gap = response PPDU start - eliciting PPDU end, us)")
    groups = collections.defaultdict(list)
    for p in allresp:
        rb = "AP" if p["resp_by"].startswith("AP") else ("STA" if p["resp_by"].startswith("sta") else p["resp_by"])
        ep = "OFDM" if p["elicit_phy"] in ("ofdm", "ht", "he") else "DSSS"
        rp = "OFDM" if p["resp_phy"] in ("ofdm", "ht", "he") else "DSSS"
        groups[(p["resp"], rb, f"{ep}->{rp}")].append(p)
    for k, pl in sorted(groups.items(), key=lambda kv: -len(kv[1])):
        print(f"  {k}: nominal {_stats([p['gap_us'] for p in pl])}")
        print(f"  {' ' * len(str(k))}  energy  {_stats([p['egap_us'] for p in pl])}")
        rm = collections.Counter(p["ra_match"] for p in pl)
        print(f"  {' ' * len(str(k))}  RA==TA: {dict(rm)}; rates {dict(collections.Counter(p['resp_rate'] for p in pl))}"
              f"; elicit rates {dict(collections.Counter(p['elicit_phy'] + '/' + p['elicit_rate'] for p in pl))}")
    print()
    print("## Retransmissions (Retry=1 after a copy with the same TA/seq)")
    for r in allrt[:40]:
        print("  ", r)
    print(f"  total {len(allrt)}; gap {_stats([r['gap_us'] for r in allrt])}")
    print()
    print("## Clipping: frames with ADC rail samples, by file gain and transmitter class")
    c = collections.Counter((r["gain"], cls(r), r["rails"] > 0) for r in allrec if r["hdr_ok"])
    for g in sorted({k[0] for k in c if k[0] is not None}):
        for cl in ("AP", "STA", "unknown"):
            tot = c[(g, cl, True)] + c[(g, cl, False)]
            if tot:
                print(f"  gain {g:g} {cl:7s}: {c[(g, cl, True)]}/{tot} clipped")
    for cl in ("AP", "STA", "unknown"):
        pk = [r["peak"] for r in allrec if r["hdr_ok"] and r["gain"] == 30 and cls(r) == cl]
        if pk:
            pk = np.array(pk)
            print(f"  gain 30 {cl}: peak median {np.median(pk):.0f}; would clip at gain 40 (peak x 3.16 >= 2047): "
                  f"{np.sum(pk * 10 ** 0.5 >= RAIL)}/{len(pk)}")
    print()
    print("## Carrier offset per transmitter label (median kHz, sd, n)")
    cf = collections.defaultdict(list)
    for r in allrec:
        if r["cfo_hz"] is not None and r["hdr_ok"] and r["label"] != "?":
            cf[(r["label"], "OFDM" if r["phy"] in ("ofdm", "ht", "he") else "DSSS")].append(r["cfo_hz"])
    for k, v in sorted(cf.items(), key=lambda kv: -len(kv[1]))[:30]:
        print(f"  {k[0]:28s} {k[1]}: {np.median(v) / 1e3:+7.2f} kHz sd {np.std(v) / 1e3:5.2f} n={len(v)}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*")
    ap.add_argument("--out", default="airmac")
    ap.add_argument("--fc", type=float, default=2412e6)
    ap.add_argument("--lo", type=float, default=2429e6)
    ap.add_argument("--secs", type=float)
    ap.add_argument("--jobs", type=int, default=1, help="files in parallel")
    ap.add_argument("--workers", type=int, default=1,
                    help="chunk processes per file (serial file loop only; use --jobs for many files)")
    ap.add_argument("--report")
    a = ap.parse_args(argv)
    if a.report:
        report(a.report)
        return
    os.makedirs(a.out, exist_ok=True)
    jobs = [(p, a.out, a.fc, a.lo, a.secs, a.workers if a.jobs <= 1 else 1) for p in a.files]
    if a.jobs > 1:
        # ProcessPoolExecutor, not multiprocessing.Pool: a worker that dies (OOM kill, segfault) raises
        # BrokenProcessPool here instead of leaving imap_unordered waiting forever, and a worker exception is
        # re-raised with its traceback. Each worker limits BLAS/OpenMP to one thread (_init_worker).
        from concurrent.futures import ProcessPoolExecutor, as_completed
        import multiprocessing as mp
        failed = 0
        with ProcessPoolExecutor(a.jobs, mp_context=mp.get_context("spawn"), initializer=_init_worker) as ex:
            futs = {ex.submit(_job, j): j[0] for j in jobs}
            for fu in as_completed(futs):
                try:
                    print(*fu.result(), flush=True)
                except Exception as e:                     # noqa: BLE001  report, keep the other files going
                    failed += 1
                    print(f"FAILED {futs[fu]}: {type(e).__name__}: {e}", file=sys.stderr, flush=True)
                    if type(e).__name__ == "BrokenProcessPool":
                        raise
        if failed:
            return 1
    else:
        _init_worker()
        for j in jobs:
            print(*_job(j), flush=True)


def _init_worker():
    """One BLAS/OpenMP thread per process. The DSSS matched filter does thousands of tiny (60 x 60) LAPACK calls;
    with OpenBLAS's default of one thread per core each call pays thread start-up and the machine thrashes: on
    20 Dec 2026 one process ran >7x slower than with one thread, and --jobs 10 (10 x 16 threads) sat 47 min
    without finishing a 3 s file. Called in every pool worker and in the serial path."""
    for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ.setdefault(k, "1")
    try:
        from threadpoolctl import threadpool_limits
        threadpool_limits(1)
    except ImportError:
        pass

if __name__ == "__main__":
    sys.exit(main())
