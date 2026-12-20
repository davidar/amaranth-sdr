"""AWGN packet-error sweep of txmodel -> model.Receiver acquisition -> ofdmdemod, all 8 legacy rates.

    python -m amaranth_wifi.txsweep [--frames 100] [--length 1000] [--jobs 16]

SNR is mean frame power over noise power in the whole 20 MHz sampled band (the in-band SNR over the
52 used subcarriers is 10 log10(64/52) = 0.90 dB higher). Each frame gets a random CFO within +-100 kHz,
a random scrambler seed and a random start offset; the receiver acquires it blind (detection, CFO, timing,
channel estimate from the LTF), so the result includes estimation losses. A frame passes when L-SIG is
right and the FCS checks.

model.Receiver's default STF threshold (|c|/p > 0.8) needs about 6 dB SNR by itself (|c|/p ~ SNR/(SNR+1));
its power gate (48-sample power > 4 x floor) needs 4.8 dB. --det-thr 0.4 --pwr-k 1.5 shows the data path's own
limit at the low rates, and --no-slope drops the receiver's per-symbol pilot slope fit, which with four pilots
costs about 1.5 dB at 4-5 dB SNR (the channel here has no timing drift to track).
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import model as m
from . import ofdmdemod as od
from . import txmodel as t

GRID = {6: (-1, 8), 9: (1, 10), 12: (2, 11), 18: (5, 14), 24: (8, 17), 36: (12, 21), 48: (16, 25), 54: (17, 26)}


def one_point(args):
    rate, snr_db, nframes, length, seed, det_thr, pwr_k, slope = args
    rx = m.Receiver(det_thr=det_thr, pwr_k=pwr_k, decode_data=False)
    rng = np.random.default_rng(seed)
    ok = 0
    for _ in range(nframes):
        psdu = t.with_fcs(rng.integers(0, 256, length - 4, dtype=np.uint8).tobytes())
        x = t.ofdm_frame(psdu, rate, scrambler_init=int(rng.integers(1, 128))).astype(complex)
        p = np.mean(np.abs(x) ** 2)
        pre = int(rng.integers(150, 250))
        y = np.concatenate([np.zeros(pre), x, np.zeros(300)])
        y = y * np.exp(2j * np.pi * rng.uniform(-100e3, 100e3) / t.FS * np.arange(len(y)) + 2j * np.pi * rng.random())
        nv = p / 10 ** (snr_db / 10)
        y = y + np.sqrt(nv / 2) * (rng.standard_normal(len(y)) + 1j * rng.standard_normal(len(y)))
        f, got, fcs_ok = od.decode(y, receiver=rx, noise_var=nv, track_slope=slope)
        ok += bool(fcs_ok and got == psdu and f.rate == rate)
    return rate, snr_db, ok, nframes


def snr_at(points, target=0.9):
    """Linear interpolation of the pass rate between grid points; first crossing of target."""
    pts = sorted(points)
    for (s0, p0), (s1, p1) in zip(pts, pts[1:]):
        if p0 < target <= p1:
            return s0 + (target - p0) / (p1 - p0) * (s1 - s0)
    return None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=100)
    ap.add_argument("--length", type=int, default=1000)
    ap.add_argument("--jobs", type=int, default=16)
    ap.add_argument("--step", type=float, default=1.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--det-thr", type=float, default=0.8, help="model.Receiver STF metric threshold")
    ap.add_argument("--pwr-k", type=float, default=4.0, help="model.Receiver power gate (x noise floor)")
    ap.add_argument("--no-slope", action="store_true", help="no per-symbol pilot slope correction")
    ap.add_argument("--rates", default=",".join(map(str, GRID)))
    a = ap.parse_args(argv)
    work = []
    for r in map(int, a.rates.split(",")):
        lo, hi = GRID[r]
        lo -= 4 if a.det_thr < 0.8 else 0
        for s in np.arange(lo, hi + 1e-9, a.step):
            work.append((r, float(s), a.frames, a.length, hash((r, float(s))) & 0xFFFFFFFF, a.det_thr, a.pwr_k, not a.no_slope))
    res = {}
    with ProcessPoolExecutor(a.jobs) as ex:
        for r, s, ok, n in ex.map(one_point, work):
            res.setdefault(r, []).append((s, ok / n))
    table = {}
    for r in sorted(res):
        table[r] = snr_at(res[r])
        print(f"{r:2d} Mbit/s: 90% at {table[r] if table[r] is None else round(table[r], 2)} dB   "
              + " ".join(f"{s:g}:{p:.2f}" for s, p in sorted(res[r])))
    if a.out:
        json.dump({"det_thr": a.det_thr, "pwr_k": a.pwr_k, "slope": not a.no_slope, "frames": a.frames, "length": a.length, "points": res, "snr90": table}, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
