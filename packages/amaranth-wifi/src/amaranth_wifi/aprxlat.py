"""Latency of the AP receiver RTL: last OFDM sample in -> rx_end strobe (Verilated WifiApRx, amaranth_wifi/vaprx).

    python -m amaranth_wifi.aprxlat [--lengths 40,200,1500] [--snr 30] [--json out.json] [--rotator mult] [--max-rate N]

The stream is aprx_sim's (60 MS/s, 2 clocks per sample at 120 MHz). For each frame the last sample carrying the
frame is start + 3 (400 + 80 nsym) - 1 at 60 MS/s; the driver feeds sample k at clock 5 + 2k, so the latency in
clocks is clock(rx_end) - (5 + 2 last), and in 20 MS/s samples that divided by 6. The ACK budget is 16 us = 1920
clocks = 320 samples (ERP: aSIFSTime 10 us + aSignalExtension 6 us, IEEE 802.11-2024 19.4.4, Table 19-25).
"""
from __future__ import annotations

import argparse
import json

import numpy as np

from . import aprx_fixed as ax
from . import aprx_sim as sim
from . import fixed as fx

RATES = (6, 9, 12, 18, 24, 36, 48, 54)
NDBPS = {6: 24, 9: 36, 12: 48, 18: 72, 24: 96, 36: 144, 48: 192, 54: 216}


def measure(lengths=(40, 200, 1500), snr=30.0, seed=1, block=1024, nblk=6, rotator="cordic", max_rate=54):
    """Rows per (length, rate); with max_rate (a build option) only the rates up to it are measured."""
    from .vaprx.run import run_array
    rng = np.random.default_rng(seed)
    frames = [(sim.rand_psdu(rng, n), r, 0) for n in lengths for r in RATES if r <= max_rate]
    i, q, starts = sim.stream(frames, snr_db=snr, seed=seed)
    _, ev, _ = run_array(np.stack([i, q], 1), block=block, nblk=nblk, rotator=rotator, max_rate=max_rate)
    rows = []
    evs = list(ev)
    for (psdu, rate, _), s in zip(frames, starts):
        nsym = -(-(16 + 8 * len(psdu) + 6) // NDBPS[rate])
        last = s + 3 * (400 + 80 * nsym) - 1
        mine = [e for e in evs if 0 < e[0] - (5 + 2 * last) < 20000]
        if not mine:
            rows.append(dict(rate=rate, length=len(psdu), clocks=None))
            continue
        e = mine[0]
        clocks = int(e[0] - (5 + 2 * last))
        rows.append(dict(rate=rate, length=len(psdu), nsym=nsym, clocks=clocks, samples20=round(clocks / 6, 1),
                         us=round(clocks / 120, 2), fcs_ok=bool(e[1] & 1),
                         end_ts_err=int(e[2]) - ((last + 1) & 0xFFFFFF)))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--lengths", default="40,200,1500")
    ap.add_argument("--snr", type=float, default=30.0)
    ap.add_argument("--json")
    ap.add_argument("--rotator", default="cordic", help="build option WifiApRx(rotator=)")
    ap.add_argument("--max-rate", type=int, default=54, help="build option WifiApRx(max_rate=)")
    a = ap.parse_args(argv)
    rows = measure(tuple(int(x) for x in a.lengths.split(",")), a.snr, rotator=a.rotator, max_rate=a.max_rate)
    for r in rows:
        print(r)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(rows, f, indent=1)


if __name__ == "__main__":
    main()
