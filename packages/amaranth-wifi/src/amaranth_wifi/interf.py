"""Non-Wi-Fi bursts in the Wi-Fi channel-1 window, for the false-trigger study (WIFI_NOTES "Record gate").

    python -m amaranth_wifi.interf [--secs S] [--jobs N] [--k 52,64,80] [--min-snr 0,6] [--max-cfo 0,125]

60 MS/s 12-bit streams at the LO 2429 MHz window: noise at the night level (|x| median ~10 ADC units) plus
  BLE advertising   1 Mbit/s GFSK (BT 0.5, h 0.5), 376 us, at 2402 MHz (channel 37: -10 MHz from Wi-Fi channel 1)
                    and 2426 MHz (channel 38: +14 MHz, outside the 20 MHz channel, through the decimator's skirt)
  IEEE 802.15.4     O-QPSK, half-sine 2 Mchip/s, 1-4 ms, at 2415 MHz (channel 13: +3 MHz)
at random levels 5-30 dB over the noise in a 2 MHz band, rates typical of a home (BLE ~15/s per channel,
Thread ~3/s). Then fixed.receiver over each chunk: records per minute against the power gate K and the record gate
(SNR half x CFO half), and per interferer type (the burst under each L-SIG-ok candidate).
"""
from __future__ import annotations

import argparse, concurrent.futures as cf
import numpy as np

from . import fixed as fx

FS = 60e6
LO = 2429e6


def _gauss_taps(bt=0.5, sps=60, span=3):
    t = np.arange(-span * sps, span * sps + 1) / sps
    a = np.sqrt(np.log(2) / 2) / bt
    h = np.sqrt(np.pi) / a * np.exp(-(np.pi * t / a) ** 2)
    return h / h.sum()


def ble_burst(rng, nbits=376):
    """Complex baseband GFSK at 60 MS/s (unit amplitude), random bits."""
    sps = 60
    b = rng.integers(0, 2, nbits) * 2 - 1
    f = np.convolve(np.repeat(b, sps), _gauss_taps(), "same") * 250e3
    return np.exp(2j * np.pi * np.cumsum(f) / FS)


def oqpsk_burst(rng, nchips):
    """802.15.4 O-QPSK with half-sine pulses, 2 Mchip/s (I and Q at 1 Mchip/s each, Q delayed half a chip pair)."""
    spc = 30                                      # samples per chip at 60 MS/s
    c = rng.integers(0, 2, nchips + (nchips & 1)) * 2 - 1
    ci, cq = c[0::2], c[1::2]
    p = np.sin(np.pi * np.arange(2 * spc) / (2 * spc))
    i = (ci[:, None] * p[None, :]).ravel()
    q = (cq[:, None] * p[None, :]).ravel()
    q = np.concatenate([np.zeros(spc), q])[:len(i)]
    return i + 1j * q


TYPES = {2402e6: "ble37", 2426e6: "ble38", 2415e6: "thread"}


def stream(n, seed, noise=8.0, ble_rate=15.0, thread_rate=3.0, snr_db=(5, 30), bursts_out=None):
    """n samples at 60 MS/s: noise (per-rail std `noise` ADC units) plus the bursts above. Returns int I, Q.
    bursts_out: a list to receive (start, end, type) of every burst (60 MS/s sample indices)."""
    rng = np.random.default_rng(seed)
    x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * noise
    tt = np.arange(n) / FS
    bursts = []
    for f_hz, rate in ((2402e6, ble_rate), (2426e6, ble_rate)):
        for s in np.flatnonzero(rng.random(int(n / FS * 1000)) < rate / 1000):
            bursts.append((int(s * FS / 1000 + rng.integers(0, 60000)), f_hz, ble_burst(rng)))
    for s in np.flatnonzero(rng.random(int(n / FS * 1000)) < thread_rate / 1000):
        bursts.append((int(s * FS / 1000 + rng.integers(0, 60000)), 2415e6, oqpsk_burst(rng, int(rng.integers(2000, 8000)))))
    for s, f_hz, b in bursts:
        e = min(n, s + len(b))
        if e <= s:
            continue
        if bursts_out is not None:
            bursts_out.append((s, e, TYPES[f_hz]))
        # noise in a 2 MHz band is 2/60 of the total; the burst's level is set against that
        a = noise * np.sqrt(2 * 2 / 60) * 10 ** (rng.uniform(*snr_db) / 20)
        x[s:e] += a * b[:e - s] * np.exp(2j * np.pi * (f_hz - LO) * tt[s:e] + 1j * rng.uniform(0, 2 * np.pi))
    i = np.clip(np.round(x.real), -2047, 2047).astype(np.int64)
    q = np.clip(np.round(x.imag), -2047, 2047).astype(np.int64)
    return i, q


def burst_type(bursts, t20):
    """The interferer under a candidate at 20 MS/s index t20 (latest burst start at or before it), or "noise"."""
    x = 3 * t20; best = None
    for s, e, ty in bursts:
        if s - 600 <= x <= e + 600 and (best is None or s > best[0]):
            best = (s, ty)
    return best[1] if best else "noise"


def _chunk(args):
    seed, n, ks, snrs, cfos = args
    bursts = []
    i, q = stream(n, seed, bursts_out=bursts)
    inc = fx.inc_for(2412e6 - LO)
    mi, mq = fx.mix(i, q, inc); yr, yi = fx.decimate(mi), fx.decimate(mq)
    rail = fx.rails(i, q)[:len(yr)]
    warm = (fx.FLOOR_NBLK + 1) * fx.FLOOR_BLOCK
    out = {}
    for k in ks:
        det, cands = fx.detector(yr, yi, k)
        front = dict(yr=yr, yi=yi, rail=rail, det=det, cands=cands)
        # gates off: the gate does not change the processor's timing, so each setting's records are a subset
        recs, _ = fx.receiver(None, None, inc, front=front, min_snr=0, max_cfo=0, lim_n=0)
        recs = [r for r in recs if r.t >= warm]
        sig = [r for r in recs if r.sig_ok]
        types = [burst_type(bursts, r.t) for r in sig]
        for ms in snrs:
            for mc in cfos:
                mq_ = int(round(mc * 1e3 / fx.CFO_UNIT_HZ))
                drops = [fx.gate_drop(r, int(round(ms * 4)), mq_) for r in sig]
                by = {}
                for ty, d in zip(types, drops):
                    a = by.setdefault(ty, dict(sig=0, emit=0, gate=0, cfo=0))
                    a["sig"] += 1; a[d or "emit"] += 1
                out[(k, ms, mc)] = dict(cands=sum(c[0] >= warm for c in cands), proc=len(recs), sig=len(sig),
                                        emit=sum(d == "" for d in drops), gate=sum(d == "gate" for d in drops),
                                        cfo=sum(d == "cfo" for d in drops), by=by,
                                        snr=[r.snr_q / 4 for r in sig],
                                        cfo_khz=[(r.cfo20 * 20e-3, r.snr_q / 4, ty) for r, ty in zip(sig, types)])
    return (n / 3 - warm) / 20e6, out


def study(secs=2.0, jobs=8, ks=(52, 64, 80, 120), snrs=(0.0, 6.0), cfos=(0.0, 125.0), chunk=0.25):
    n = int((chunk + (fx.FLOOR_NBLK + 1) * fx.FLOOR_BLOCK / 20e6) * FS) // 3 * 3
    tasks = [(s, n, ks, snrs, cfos) for s in range(int(round(secs / chunk)))]
    tot = {}; T = 0.0
    with cf.ProcessPoolExecutor(jobs) as ex:
        for dt, o in ex.map(_chunk, tasks):
            T += dt
            for key, v in o.items():
                a = tot.setdefault(key, dict(cands=0, proc=0, sig=0, emit=0, gate=0, cfo=0, by={}, snr=[], cfo_khz=[]))
                for f in v:
                    if f == "by":
                        for ty, c in v["by"].items():
                            b = a["by"].setdefault(ty, dict(sig=0, emit=0, gate=0, cfo=0))
                            for g in c: b[g] += c[g]
                    else:
                        a[f] += v[f]
    return T, tot


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=2.0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--k", default="52,64,80,120")
    ap.add_argument("--min-snr", default="0,6", help="dB list (0 = SNR half off)")
    ap.add_argument("--max-cfo", default="0,125", help="kHz list (0 = CFO half off)")
    a = ap.parse_args()
    ks = [int(v) for v in a.k.split(",")]; snrs = [float(v) for v in a.min_snr.split(",")]
    cfos = [float(v) for v in a.max_cfo.split(",")]
    T, tot = study(a.secs, a.jobs, ks, snrs, cfos)
    print(f"{T:.2f} s of synthetic air (noise + BLE 37/38 + 802.15.4 ch13)")
    for (k, ms, mc), v in sorted(tot.items()):
        sn = np.array(v["snr"])
        by = ", ".join(f"{ty} {c['sig']}/{c['gate']}/{c['cfo']}/{c['emit']}" for ty, c in sorted(v["by"].items()))
        print(f"K {k:3d} min_snr {ms:4.1f} dB max_cfo {mc:5.1f} kHz: candidates/s {v['cands'] / T:6.1f}, "
              f"processed/s {v['proc'] / T:5.1f}, L-SIG ok/min {60 * v['sig'] / T:5.0f} "
              f"(SNR max {sn.max() if len(sn) else 0:.2f} dB), records/min {60 * v['emit'] / T:5.0f}; "
              f"by type L-SIG ok/SNR-gated/CFO-gated/sent: {by}")
    k0 = ks[0]; v = tot[(k0, snrs[0], cfos[0])]
    c = np.array([abs(x[0]) for x in v["cfo_khz"]])
    if len(c):
        print(f"K {k0}: |CFO| of L-SIG-ok false candidates: median {np.median(c):.0f} kHz, "
              f"{100 * np.mean(c > 100):.0f}% > 100 kHz, {100 * np.mean(c > 125):.0f}% > 125 kHz")
