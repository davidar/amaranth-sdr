"""AWGN sensitivity of the AP receiver's bit-exact model (aprx_fixed.receiver), all 8 legacy rates.

    python -m amaranth_wifi.aprxsweep [--frames 50] [--length 1000] [--jobs 16] [--json out.json] [--rotator mult]

Like txsweep.py (txmodel frames, SNR = frame power over noise in 20 MHz, random scrambler seed), but through the
whole fixed-point receiver: 60 MS/s 12-bit stream at Wi-Fi channel 1 (aprx_sim.stream), mixer, /3, detector, the
streaming acquisition, and each frame carries a random oscillator error within +-25 ppm (CFO +-60 kHz with the
matching sample-clock offset). A frame passes when its PSDU and FCS come out right. 90 % points are interpolated.
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import aprx_fixed as ax
from . import aprx_sim as sim
from .txsweep import GRID, snr_at


def one_point(args):
    rate, snr_db, nframes, length, seed, rotator = args
    rng = np.random.default_rng(seed)
    frames = [(sim.rand_psdu(rng, length), rate, float(rng.uniform(-25, 25))) for _ in range(nframes)]
    # pre: the detector floor needs (nblk + 1) blocks of 16384 before its first candidate
    i, q, _ = sim.stream(frames, snr_db=snr_db, seed=seed, gap=1000, pre=100000)
    out, _ = ax.receiver(i, q, ax.Cfg(block=16384, nblk=4, rotator=rotator))
    want = {f[0] for f in frames}
    ok = sum(1 for r in out if r.fcs_ok and bytes(r.psdu) in want)
    return rate, snr_db, min(ok, nframes), nframes


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=50)
    ap.add_argument("--length", type=int, default=1000)
    ap.add_argument("--jobs", type=int, default=16)
    ap.add_argument("--rates", default="6,9,12,18,24,36,48,54")
    ap.add_argument("--step", type=float, default=1.0)
    ap.add_argument("--rotator", default="cordic", choices=ax.ROTATORS, help="build option WifiApRx(rotator=)")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    rates = [int(r) for r in a.rates.split(",")]
    jobs = []
    for r in rates:
        lo, hi = GRID[r]
        for k, s in enumerate(np.arange(lo, hi + 1e-9, a.step)):
            jobs.append((r, float(s), a.frames, a.length, 1000 * r + k, a.rotator))
    res = {}
    with ProcessPoolExecutor(a.jobs) as ex:
        for rate, s, ok, n in ex.map(one_point, jobs):
            res.setdefault(rate, []).append((s, ok / n))
            print(f"{rate:2d} Mbit/s {s:5.1f} dB: {ok}/{n}", flush=True)
    table = {r: snr_at(res[r]) for r in rates}
    for r in rates:
        print(f"{r:2d} Mbit/s: 90 % at {table[r]}")
    if a.json:
        with open(a.json, "w") as f:
            json.dump({"points": {str(r): res[r] for r in rates}, "snr90": {str(r): table[r] for r in rates},
                       "frames": a.frames, "length": a.length, "rotator": a.rotator}, f, indent=1)


if __name__ == "__main__":
    main()
