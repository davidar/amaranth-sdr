"""Channel-state reports of the AP receiver (aprx_fixed.csi_select, = WifiApRx(csi=True)) against the CSI receiver's
records (fixed.receiver, = WifiCsi) on the same samples: an air recording, chunked as aircmp.py, or synthetic frames.

    python -m amaranth_wifi.apcsicmp AIR.npy [--secs S] [--start S] [--chunk S] [--jobs N] [--json out.json]
    python -m amaranth_wifi.apcsicmp --synthetic [--snr DB ...]

Both models run with their reset configuration; the AP receiver with the access point's candidate gate (6 dB,
125.44 kHz), as in WifiAp and in WifiApRx(csi=True) without ap_ports. Records are matched on t_ltf within +-6
samples (20 MS/s): the AP receiver's three-level correlation can pick a multipath peak a few samples away from the
CSI receiver's full-precision one. The AP receiver's LTF window starts one sample earlier (BACKOFF 4 against 3), so the two H
differ by the linear phase of that offset and by an arbitrary common phase (each derotates from its own detection
point); `aligned` removes both (the offset from the two records' own timestamps) before the NMSE, `mag` compares |H|.
"""
from __future__ import annotations

import argparse, concurrent.futures as cf, json, sys
import numpy as np

from . import fixed as fx
from . import aprx_fixed as ax
from .aircmp import WARM, TAIL, FS60

K = np.array(fx.USED_K)


def cfg_ap(**kw):
    return ax.Cfg(gate_snr=ax.AP_GATE_SNR_Q, gate_cfo=ax.AP_GATE_CFO_Q, **kw)


def reported_h(r):
    """H as the record carries it (12-bit values << csi_exp), complex."""
    return ((r.H[:, 0] >> r.csi_exp) + 1j * (r.H[:, 1] >> r.csi_exp)) * float(1 << r.csi_exp)


def nmse_db(a, b):
    return float(10 * np.log10(np.sum(np.abs(a - b) ** 2) / max(np.sum(np.abs(b) ** 2), 1e-30)))


def compare_pair(c, a):
    """CSI receiver record c, AP report a (both fixed.Rec): the per-pair numbers."""
    hc, ha = reported_h(c), reported_h(a)
    d = a.t_ltf - c.t_ltf
    hal = ha * np.exp(-2j * np.pi * K * d / 64)
    g = np.vdot(hal, hc)
    hal = hal * (g / abs(g) if abs(g) else 1)
    return dict(d=d, snr=c.snr_q / 4, aligned=nmse_db(hal, hc), mag=nmse_db(np.abs(ha), np.abs(hc)),
                dsnr=(a.snr_q - c.snr_q) / 4, dcfo=20 * (a.cfo20 - c.cfo20), dmean=a.mean_log - c.mean_log,
                dexp=a.csi_exp - c.csi_exp, lsig=(a.rate, a.length) == (c.rate, c.length),
                clip=(a.clipped_ltf, a.clipped) == (c.clipped_ltf, c.clipped), fmt=(a.fmt, c.fmt),
                fcs=(a.fcs_ok, c.fcs_ok), psdu=(bytes(a.psdu[:24]) == bytes(c.psdu[:24])) if a.fcs_ok and c.fcs_ok and c.psdu else None)


def match(csi, ap, tol=6):
    pairs, used = [], set()
    for c in csi:
        best = None
        for j, a in enumerate(ap):
            if j not in used and abs(a.t_ltf - c.t_ltf) <= tol and (best is None or
                                                                   abs(a.t_ltf - c.t_ltf) < abs(ap[best].t_ltf - c.t_ltf)):
                best = j
        if best is not None:
            used.add(best)
        pairs.append((c, ap[best] if best is not None else None))
    return pairs, [a for j, a in enumerate(ap) if j not in used]


def run_samples(i, q, inc, block=fx.FLOOR_BLOCK, nblk=fx.FLOOR_NBLK):
    recs, _ = fx.receiver(i, q, inc, block=block, nblk=nblk)
    frames, _ = ax.receiver(i, q, cfg_ap(inc=inc, block=block, nblk=nblk))
    return [r for r in recs if r.emit], [r for r in ax.csi_select(frames) if r.emit]


def run_chunk(args):
    path, a, b, n_total, inc = args
    arr = np.load(path, mmap_mode="r")
    r0 = max(0, a - WARM); r0 -= r0 % 3
    r1 = min(n_total, b + TAIL)
    raw = np.asarray(arr[r0:r1]).astype(np.int64)
    csi, ap = run_samples(raw[:, 0], raw[:, 1], inc)
    lo, hi = (a - r0) // 3, (b - r0) // 3
    keep = lambda r: lo <= r.t_ltf < hi
    csi = [r for r in csi if keep(r)]; ap = [r for r in ap if keep(r)]
    for r in csi + ap:
        r.abs_t = r.t_ltf + r0 // 3
    return csi, ap


def summary(pairs, ap_only):
    m = [compare_pair(c, a) for c, a in pairs if a is not None]
    strong = [x for x in m if x["snr"] > 6]
    S = dict(csi_records=len(pairs), ap_records=len(m) + len(ap_only), matched=len(m),
             csi_only=[round(c.snr_q / 4, 2) for c, a in pairs if a is None],
             ap_only=[round(a.snr_q / 4, 2) for a in ap_only],
             csi_only_fcs_ok=sum(c.fcs_ok for c, a in pairs if a is None), ap_only_fcs_ok=sum(a.fcs_ok for a in ap_only),
             offset=sorted(set(x["d"] for x in m)),
             lsig_identical=sum(x["lsig"] for x in m), clip_identical=sum(x["clip"] for x in m),
             fmt_identical=sum(x["fmt"][0] == x["fmt"][1] for x in m),
             fmt_pairs=sorted(set(x["fmt"] for x in m)),
             fcs_both=sum(x["fcs"] == (True, True) for x in m), fcs_ap_only=sum(x["fcs"] == (True, False) for x in m),
             fcs_csi_only=sum(x["fcs"] == (False, True) for x in m),
             psdu_equal=sum(bool(x["psdu"]) for x in m if x["psdu"] is not None),
             snr_worst=max((abs(x["dsnr"]) for x in m), default=0), cfo_worst=max((abs(x["dcfo"]) for x in m), default=0),
             mean_log_worst=max((abs(x["dmean"]) for x in m), default=0), exp_diff=sorted(set(x["dexp"] for x in m)))
    if strong:
        al = np.array([x["aligned"] for x in strong]); mg = np.array([x["mag"] for x in strong])
        S.update(strong=len(strong), aligned_median=float(np.median(al)), aligned_worst=float(al.max()),
                 mag_median=float(np.median(mg)), mag_worst=float(mg.max()))
    return S


def synthetic(snrs=(25, 12, 6), n=24):
    from .synth import synth, frames_spec
    out = {}
    for snr in snrs:
        spec = frames_spec(n, seed=snr, rates=(6, 9, 24, 54, 12, 36, 18, 48, "ht"), lens=(30, 200))
        i, q = synth(spec, pre=170_000, gap=1500, seed=snr, snr=snr)
        csi, ap = run_samples(i, q, fx.inc_for(-17e6))
        out[snr] = summary(*match(csi, ap))
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("air", nargs="?")
    p.add_argument("--synthetic", action="store_true")
    p.add_argument("--snr", type=float, nargs="*", default=[25, 12, 6])
    p.add_argument("--start", type=float, default=0.0)
    p.add_argument("--secs", type=float, default=2.0)
    p.add_argument("--chunk", type=float, default=0.1)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--json")
    a = p.parse_args(argv)
    if a.synthetic or not a.air:
        S = synthetic(tuple(a.snr))
    else:
        from .airrec import meta
        fc, lo = meta(a.air)
        inc = fx.inc_for(fc - lo)
        n_total = len(np.load(a.air, mmap_mode="r"))
        s0 = int(a.start * FS60); s1 = min(n_total, s0 + int(a.secs * FS60)); step = int(a.chunk * FS60)
        jobs = [(a.air, x, min(x + step, s1), n_total, inc) for x in range(s0, s1, step)]
        csi, ap = [], []
        with cf.ProcessPoolExecutor(a.jobs) as ex:
            for c, d in ex.map(run_chunk, jobs):
                csi += c; ap += d
        for r in csi + ap:
            r.t_ltf = r.abs_t
        S = summary(*match(csi, ap))
    print(json.dumps(S, indent=1, default=str))
    if a.json:
        json.dump(S, open(a.json, "w"), indent=1, default=str)


if __name__ == "__main__":
    sys.exit(main())
