"""Run the bit-exact DSSS receiver model on an air recording and compare with airmac's float DSSS decode.

    OMP_NUM_THREADS=1 python -m amaranth_wifi.dsss_air AIR.npy --fc 2447e6 [--ref AIRMAC.json] [--secs S] [--out J]
                                                         [--cck] [--capture]

--cck runs the model with CCK decode (DsssRxModel(cck=True)), --capture with capture (DsssRxModel(capture=True));
the summary counts the frames per rate.

The reference is airmac's DsssRx (dsss.py's blind channel-matched receiver extended with the short preamble and
CCK headers), whose per-file results airmac.py writes as <name>.airmac.json. A reference frame is
"found" when the model reports a header-valid PPDU whose SFD end lies within 3 us of the reference's
(t0_60 + 144 us long / + 72 us short).
"""
from __future__ import annotations

import argparse
import json
import time

import numpy as np

from . import dsss_fixed as D
from . import fixed as fx


def run_file(path, fc, lo=2429e6, secs=None, chunk=1_000_000, cck=False, capture=False):
    a = np.load(path, mmap_mode="r")
    n = len(a) if secs is None else min(len(a), int(secs * 60e6))
    rx = D.DsssRxModel(cck=cck, capture=capture)
    for yr, yi in D.front60_chunks(a[:n], fx.inc_for(fc - lo), chunk):
        rx.feed(yr, yi)
    return rx


def compare(rx, ref_path, secs=None):
    ref = json.load(open(ref_path))
    rr = [r for r in ref["records"] if r["phy"].startswith("dsss") and r["hdr_ok"]]
    if secs is not None:
        rr = [r for r in rr if r["extra"]["t0_60"] < secs * 60e6 - 60 * 400]
    mine = [f for f in rx.frames if f.n_start >= 0]
    found, fcs_both, fcs_ref, fcs_mine = 0, 0, 0, 0
    unmatched = []
    used = set()
    for r in rr:
        sfd_end = r["extra"]["t0_60"] + 60 * (144 if r["phy"] == "dsss-long" else 72)
        best = None
        for k, f in enumerate(mine):
            if k in used:
                continue
            d = 3 * f.n_sfd - sfd_end
            if abs(d) <= 180 and (best is None or abs(d) < abs(best[1])):
                best = (k, d)
        fcs_ref += int(r["fcs_ok"])
        if best is None:
            unmatched.append((round(r["t0"]), r["phy"], r["rate"], r["extra"]["length_us"], round(r["cfo_hz"])))
            continue
        used.add(best[0])
        found += 1
        f = mine[best[0]]
        fcs_mine += int(f.fcs_ok)
        fcs_both += int(f.fcs_ok and r["fcs_ok"])
    extra = [(f.n_sfd, f.preamble, D.RATE_MBPS[f.rate], f.length_us, f.fcs_ok)
             for k, f in enumerate(mine) if k not in used]
    return {"ref_hdr_ok": len(rr), "found": found, "ref_fcs_ok": fcs_ref, "fcs_ok_of_found": fcs_mine,
            "fcs_ok_both": fcs_both, "model_hdr_ok": len(mine), "model_fcs_ok": sum(f.fcs_ok for f in mine),
            "model_only": extra[:40], "missed": unmatched[:40], "counters": dict(rx.cnt)}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--fc", type=float, default=2412e6)
    ap.add_argument("--lo", type=float, default=2429e6)
    ap.add_argument("--secs", type=float, default=None)
    ap.add_argument("--ref")
    ap.add_argument("--out")
    ap.add_argument("--cck", action="store_true", help="CCK decode (DsssRxModel(cck=True))")
    ap.add_argument("--capture", action="store_true", help="capture (DsssRxModel(capture=True))")
    a = ap.parse_args(argv)
    t0 = time.time()
    rx = run_file(a.path, a.fc, a.lo, a.secs, cck=a.cck, capture=a.capture)
    res = {"file": a.path, "runtime_s": round(time.time() - t0, 1)}
    if a.ref:
        res.update(compare(rx, a.ref, a.secs))
    else:
        res["counters"] = dict(rx.cnt)
    hdr = [f for f in rx.frames if f.n_start >= 0]
    res["by_rate"] = {str(D.RATE_MBPS[r]): {"hdr_ok": sum(f.rate == r for f in hdr),
                                            "fcs_ok": sum(f.rate == r and f.fcs_ok for f in hdr)} for r in range(4)}
    res["frames"] = [(f.n_sfd, f.preamble, D.RATE_MBPS[f.rate], f.length_us, f.nbytes, f.fcs_ok,
                      f.psdu[:16].hex() if f.fcs_ok else "", round(f.cfo_hz)) for f in rx.frames if f.n_start >= 0]
    s = json.dumps(res, indent=1)
    if a.out:
        open(a.out, "w").write(s)
    print(s if len(s) < 4000 else s[:4000])


if __name__ == "__main__":
    main()
