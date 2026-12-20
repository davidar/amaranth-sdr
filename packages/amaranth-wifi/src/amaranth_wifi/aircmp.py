"""Fixed-point gateware model (or Verilator source-53 words) against model.py on an air recording, chunked.

    python -m amaranth_wifi.aircmp AIR.npy [--secs S] [--start S] [--chunk S] [--jobs N] [--json out.json]

Each chunk is run from reset over [a - WARM, b + TAIL) and keeps the frames detected inside [a, b): the gateware's
noise floor needs nine 16384-sample blocks (7.4 ms) after reset, and a frame may run 5.5 ms past its start. Runs
the same chunks through fixed.py and model.py (gateware mode; and as published, for the deviation count) and
prints the comparison table of WIFI_NOTES "Gateware vs model".
"""
from __future__ import annotations

import argparse, concurrent.futures as cf, json, os, sys
import numpy as np

from . import fixed as fx
from . import compare as cmp

FS60 = 60e6
WARM = 540_000                      # 9 ms: the noise floor needs blocks 1-8 (7.4 ms)
TAIL = 360_000                      # 6 ms: longer than any L-SIG duration (5.46 ms)
LO = 2429e6


def run_chunk(args):
    path, a, b, n_total, inc, published = args
    arr = np.load(path, mmap_mode="r")
    r0 = max(0, a - WARM); r0 -= r0 % 3
    r1 = min(n_total, b + TAIL)
    raw = np.asarray(arr[r0:r1]).astype(np.int64)
    i, q = raw[:, 0], raw[:, 1]
    recs, front = fx.receiver(i, q, inc)
    frames, _ = cmp.model_frames(i, q, inc)
    pub = cmp.model_frames(i, q, inc, gateware_mode=False)[0] if published else []
    lo, hi = (a - r0) // 3, (b - r0) // 3
    keep = lambda t: lo <= t < hi
    recs = [r for r in recs if keep(r.t)]
    frames = [f for f in frames if keep(f.t)]
    pub = [f for f in pub if keep(f.t)]
    for o in recs + frames + pub:
        o.abs_t = o.t + r0 // 3                         # 20 MS/s index from the start of the file
    return r0, recs, frames, pub, len([c for c in front["cands"] if keep(c[0])])


def table(rows, um, pub=None):
    """The comparison numbers: detections, L-SIG, CSI, clip flags, formats, FCS."""
    S = {}
    m = [(r, f) for r, f in rows if f is not None]
    S["gateware_frames"] = len(rows)
    S["model_frames"] = len(m) + len(um)
    S["matched_within_2"] = len(m)
    S["gateware_only"] = [(r.abs_t, r.sig_ok) for r, f in rows if f is None]
    S["model_only"] = [(f.abs_t, f.sig_ok, round(f.snr_db, 1)) for f in um]
    S["exact_t"] = sum(r.t == f.t for r, f in m)
    both = [(r, f) for r, f in m if r.sig_ok and f.sig_ok]
    S["sig_ok_gw"] = sum(r.sig_ok for r, _ in rows)
    S["sig_ok_model"] = sum(f.sig_ok for _, f in m) + sum(f.sig_ok for f in um)
    S["sig_ok_both"] = len(both)
    S["sig_ok_disagree"] = [(r.abs_t, r.sig_ok, f.sig_ok, round(f.snr_db, 1)) for r, f in m if r.sig_ok != f.sig_ok]
    S["lsig_identical"] = sum(r.rate == f.rate and r.length == f.length for r, f in both)
    S["t_ltf_identical"] = sum(r.t_ltf == f.t_ltf for r, f in both)
    hi_snr = [(r, f) for r, f in both if f.snr_db > 6]
    S["sig_ok_snr_gt6_both"] = len(hi_snr)
    S["sig_ok_snr_gt6_model"] = sum(f.sig_ok and f.snr_db > 6 for _, f in m) + sum(f.sig_ok and f.snr_db > 6 for f in um)
    e = [cmp.csi_err_db(r, f) for r, f in hi_snr if r.t_ltf == f.t_ltf]
    qf = [cmp.quant_floor_db(r) for r, f in hi_snr if r.t_ltf == f.t_ltf]
    S["csi_nmse_db_median"] = round(float(np.median(e)), 1) if e else None
    S["csi_nmse_db_max"] = round(float(np.max(e)), 1) if e else None
    S["csi_quant_floor_db_median"] = round(float(np.median(qf)), 1) if qf else None
    S["csi_excess_over_floor_db_max"] = round(float(np.max(np.array(e) - np.array(qf))), 1) if e else None
    S["snr_err_db_max"] = round(float(max(abs(r.snr_q / 4 - f.snr_db) for r, f in hi_snr if -32 < f.snr_db < 31.75)), 2) if hi_snr else None
    S["cfo_err_hz_max"] = round(float(max(abs(r.cfo20 * 20 - f.cfo_hz) for r, f in hi_snr)), 1) if hi_snr else None
    S["clip_ltf_same"] = f"{sum(r.clipped_ltf == f.clipped_ltf for r, f in both)}/{len(both)}"
    S["clip_frame_same"] = f"{sum(r.clipped == f.clipped for r, f in both)}/{len(both)}"
    S["fmt_same"] = f"{sum(r.fmt == f.fmt for r, f in both)}/{len(both)}"
    S["formats_gw"] = {k: sum(r.fmt == k for r, _ in both) for k in ("legacy", "ht", "he")}
    dec = [(r, f) for r, f in both if f.psdu is not None or r.psdu is not None]
    S["bpsk_decoded"] = len(dec)
    S["fcs_ok_gw"] = sum(r.fcs_ok for r, _ in dec)
    S["fcs_ok_model"] = sum(f.fcs_ok for _, f in dec)
    S["fcs_same"] = sum(r.fcs_ok == f.fcs_ok for r, f in dec)
    S["psdu_same_on_fcs_ok"] = sum(r.psdu == f.psdu for r, f in dec if f.fcs_ok)
    if pub is not None:
        S["published_model_frames"] = len(pub)
        S["published_sig_ok"] = sum(f.sig_ok for f in pub)
        S["published_sig_ok_snr_gt6"] = sum(f.sig_ok and f.snr_db > 6 for f in pub)
        S["published_fmt"] = {k: sum(f.sig_ok and f.fmt == k for f in pub) for k in ("legacy", "ht", "he")}
    return S


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("air")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--secs", type=float, default=None)
    ap.add_argument("--chunk", type=float, default=0.1)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--fc", type=float, default=2412e6)
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    n_total = len(np.load(a.air, mmap_mode="r"))
    s0 = int(a.start * FS60); s1 = n_total if a.secs is None else min(n_total, s0 + int(a.secs * FS60))
    s0 -= s0 % 3
    ch = int(a.chunk * FS60) // 3 * 3
    inc = fx.inc_for(a.fc - LO)
    tasks = [(a.air, x, min(x + ch, s1), n_total, inc, True) for x in range(s0, s1, ch)]
    recs, frames, pub, ncand = [], [], [], 0
    rows, um = [], []
    with cf.ProcessPoolExecutor(a.jobs) as ex:
        for r0, rr, ff, pp, nc in ex.map(run_chunk, tasks):
            rw, u = cmp.compare(rr, ff)
            rows += rw; um += u; pub += pp; ncand += nc
    S = table(rows, um, pub)
    S["file"] = os.path.basename(a.air); S["candidates"] = ncand
    print(json.dumps(S, indent=1, default=str))
    if a.json:
        json.dump(S, open(a.json, "w"), indent=1, default=str)


if __name__ == "__main__":
    main()
