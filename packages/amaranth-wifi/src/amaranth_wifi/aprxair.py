"""Air recordings through the AP receiver model (aprx_fixed) next to model.py (the float reference receiver, as shipped and with
the tuned detector det_thr 0.4 / pwr_k 1.5).

    python -m amaranth_wifi.aprxair FILE.npy [--secs S] [--json out.json]

Counts OFDM frames whose L-SIG parsed, frames with a good FCS, and the per-rate split, for both receivers over
the same span of a 60 MS/s recording (LO 2429 MHz, Wi-Fi channel 1 at LO - 17 MHz, as air.py). The AP receiver
runs with the real floor window (16384 x 4) like the gateware default.
"""
from __future__ import annotations

import argparse
import collections
import json

import numpy as np

from . import air
from . import aprx_fixed as ax
from . import fixed as fx


def run_aprx(path, secs=None, lo=2429e6, fc=2412e6, cfg=None):
    a = np.load(path, mmap_mode="r")
    n = len(a) if secs is None else min(len(a), int(secs * 60e6))
    n -= n % 3
    raw = np.asarray(a[:n])
    cfg = cfg or ax.Cfg(inc=fx.inc_for(fc - lo), block=16384, nblk=4)
    out, _ = ax.receiver(raw[:, 0].astype(np.int64), raw[:, 1].astype(np.int64), cfg)
    return out


def summary_aprx(out):
    sig = [r for r in out if r.status in ("ok",)]
    return dict(candidates=len(out), lsig_ok=len(sig), fcs_ok=sum(r.fcs_ok for r in sig),
                ht=sum(bool(r.ht) for r in sig),
                weak=sum(r.status == "weak" for r in out), sig_fail=sum(r.status == "sig" for r in out),
                rates=dict(collections.Counter(r.rate for r in sig if not r.ht)),
                fcs_rates=dict(collections.Counter(r.rate for r in sig if r.fcs_ok)))


def summary_model(frames):
    sig = [f for f in frames if f.sig_ok]
    fcs = [f for f in sig if f.fcs_ok]
    return dict(lsig_ok=len(sig), fcs_ok=len(fcs), ht=sum(f.fmt == "ht" for f in sig),
                rates=dict(collections.Counter(f.rate for f in sig if f.fmt == "legacy")),
                fcs_rates=dict(collections.Counter(f.rate for f in fcs)))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--secs", type=float)
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    res = dict(file=a.path, secs=a.secs)
    res["aprx"] = summary_aprx(run_aprx(a.path, a.secs))
    from . import model as m
    rates = (6, 9, 12, 18, 24, 36, 48, 54)
    res["model"] = summary_model(air.ofdm_frames(a.path, secs=a.secs, rx=m.Receiver(data_rates=rates)))
    res["model_tuned"] = summary_model(air.ofdm_frames(
        a.path, secs=a.secs, rx=m.Receiver(det_thr=0.4, pwr_k=1.5, data_rates=rates)))
    print(json.dumps(res, indent=1, default=str))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1, default=str)


if __name__ == "__main__":
    main()
