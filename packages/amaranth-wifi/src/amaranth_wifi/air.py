"""Run the Wi-Fi front-end models over an air recording (megacap .npy: int16 (n, 2), 12-bit I/Q).

    OMP_NUM_THREADS=1 python -m amaranth_wifi.air AIR.npy [--fc 2412e6] [--secs S] [--json out.json]

OFDM (model.py): detections, L-SIG pass rate, formats, rates, decoded 6/9 Mbit/s frames, CSI
records. DSSS (dsss.py): beacons (BSSID, SSID, spacing, TSF vs our sample clock). Transmitters are
attributed by carrier frequency offset: every frame one radio sends carries the same CFO to within
a few hundred Hz, so CFO clusters stand in for the transmitter address on frames (ACK, CTS, HT/HE
payloads) whose address the model does not decode.
"""
from __future__ import annotations

import argparse
import collections
import json
import sys
import time

import numpy as np

from . import dsss
from . import model as m

RAIL = 2047


def ofdm_frames(path, fc=2412e6, lo=2429e6, secs=None, chunk=6_000_000, rx=None):
    a = np.load(path, mmap_mode="r")
    n = len(a) if secs is None else min(len(a), int(secs * 60e6))
    rx = rx or m.Receiver()
    pre, post = 600, 360_000                      # filter warm-up; 6 ms of tail for long frames
    out = []
    for s0 in range(0, n, chunk):
        a0 = max(0, s0 - pre)
        a0 -= a0 % 3
        a1 = min(n, s0 + chunk + post)
        raw = np.asarray(a[a0:a1])
        x = raw[:, 0].astype(np.float32) + 1j * raw[:, 1].astype(np.float32)
        y = m.channelise(x, fc - lo, n0=a0)
        lo20 = (s0 - a0) // 3
        hi20 = (min(n, s0 + chunk) - a0) // 3
        for f in rx.run(y, lo20, hi20):
            r0 = 3 * f.t
            r1 = min(len(raw), 3 * max(f.end, f.t + 400))
            f.clipped = bool((np.abs(raw[r0:r1]) >= RAIL).any())
            l0 = max(0, 3 * (f.t_ltf - 32))
            f.clipped_ltf = bool((np.abs(raw[l0:3 * (f.t_ltf + 128)]) >= RAIL).any())
            f.t += a0 // 3                        # absolute index at 20 MS/s
            f.t_ltf += a0 // 3
            f.end += a0 // 3
            out.append(f)
    return out


def cluster_cfo(frames, tol_hz=1500.0):
    """Greedy 1-D clustering of CFO; returns list of (centre_hz, [frames]) by size."""
    fl = sorted(frames, key=lambda f: f.cfo_hz)
    groups = []
    for f in fl:
        if groups and f.cfo_hz - groups[-1][-1].cfo_hz < tol_hz:
            groups[-1].append(f)
        else:
            groups.append([f])
    groups.sort(key=len, reverse=True)
    return [(float(np.median([f.cfo_hz for f in g])), sorted(g, key=lambda f: f.t)) for g in groups]


def frame_class(f):
    """What kind of frame this is, for CSI series: same transmitter AND same transmit settings."""
    if f.fmt == "ht" and f.ht:
        return f"ht mcs{f.ht['mcs']} stbc{f.ht['stbc']} len{f.ht['length']}"
    if f.fmt == "legacy" and f.header:
        h = f.header
        return f"legacy {f.rate}M type{h['type']}/sub{h['subtype']} ra={h['addr1']}"
    return f"{f.fmt} {f.rate}M len{f.length}"


def csi_series(frames):
    fl = [f for f in frames if not f.clipped_ltf]
    if len(fl) < 2:
        return {"n": len(fl)}
    t = np.array([f.t for f in fl]) / m.FS
    e = csi_stability([f.H for f in fl])
    e["span_s"] = round(float(t[-1] - t[0]), 3)
    e["median_gap_ms"] = round(float(np.median(np.diff(t)) * 1e3), 2)
    e["snr_db_median"] = round(float(np.median([f.snr_db for f in fl])), 1)
    return e


def csi_stability(H):
    """Amplitude statistics of H[k] across frames of one transmitter (the sensing signal).

    Amplitudes are normalised per frame by mean |H| (so a whole-band power change is reported
    separately) before the per-subcarrier spread. Phase spread is after removing per-frame common
    phase and linear phase (timing and CFO residue, which are not channel properties).
    """
    H = np.asarray(H)
    if len(H) < 2:
        return {"n": int(len(H))}
    A = np.abs(H)
    An = A / A.mean(1, keepdims=True)
    k = np.arange(H.shape[1]) if H.shape[1] != 52 else m.USED_K
    ph = []
    for h in H:
        u = np.unwrap(np.angle(h))
        c = np.polyfit(k, u, 1)
        ph.append(u - np.polyval(c, k))
    ph = np.array(ph)
    cv = An.std(0) / An.mean(0)
    return {
        "n": int(len(H)),
        "mean_absH_db_std": float(np.std(20 * np.log10(A.mean(1)))),
        "amp_cv_per_k_median": float(np.median(cv)),
        "amp_cv_per_k_max": float(np.max(cv)),
        "amp_var_per_k": [round(float(v), 5) for v in An.var(0)],
        "phase_std_rad_per_k_median": float(np.median(ph.std(0))),
        "mean_profile_db": [round(float(v), 2) for v in 20 * np.log10(An.mean(0))],
    }


def summarise_ofdm(frames):
    S = {"detections": len(frames)}
    sig = [f for f in frames if f.sig_ok]
    S["sig_ok"] = len(sig)
    S["parity_ok"] = sum(f.parity_ok for f in frames)
    strong = [f for f in frames if f.snr_db > 6]
    S["sig_ok_of_snr_gt_6db"] = f"{sum(f.sig_ok for f in strong)}/{len(strong)}"
    S["clipped_ltf"] = sum(f.clipped_ltf for f in frames)
    S["clipped"] = sum(f.clipped for f in frames)
    S["clipped_sig_ok"] = sum(f.clipped for f in sig)
    S["formats"] = dict(collections.Counter(f.fmt for f in sig))
    S["rates_legacy"] = {str(k): v for k, v in sorted(collections.Counter(f.rate for f in sig if f.fmt == "legacy").items())}
    ht = [f for f in sig if f.fmt == "ht"]
    S["ht_mcs"] = {str(k): v for k, v in sorted(collections.Counter(f.ht["mcs"] for f in ht).items())}
    S["ht_stbc"] = sum(1 for f in ht if f.ht["stbc"])
    dec = [f for f in sig if f.fmt == "legacy" and f.rate in (6, 9) and f.psdu is not None]
    S["bpsk_decoded"] = len(dec)
    S["bpsk_fcs_ok"] = sum(f.fcs_ok for f in dec)
    S["bpsk_fcs_ok_unclipped"] = f"{sum(f.fcs_ok for f in dec if not f.clipped)}/{sum(not f.clipped for f in dec)}"
    kinds = collections.Counter()
    addrs = collections.Counter()
    for f in dec:
        if f.fcs_ok:
            h = f.header
            kinds[f"type{h['type']}/sub{h['subtype']}"] += 1
            addrs[(h.get("addr2", "-"), h["addr1"])] += 1
    S["frame_kinds"] = dict(kinds)
    S["ta_ra_pairs"] = {f"{a}->{b}": v for (a, b), v in addrs.most_common(12)}
    T = []
    for cfo, g in cluster_cfo(sig)[:8]:
        e = {"cfo_khz": round(cfo / 1e3, 2), "frames": len(g),
             "cfo_spread_hz": round(float(np.std([f.cfo_hz for f in g])), 1),
             "power_db_median": round(float(np.median([f.power_db for f in g])), 1),
             "snr_db_median": round(float(np.median([f.snr_db for f in g])), 1),
             "clipped": sum(f.clipped for f in g),
             "formats": dict(collections.Counter(f.fmt for f in g)),
             "addr2_seen": dict(collections.Counter(f.header.get("addr2", "") for f in g if f.header and f.header.get("addr2"))),
             "addr1_seen": dict(collections.Counter(f.header["addr1"] for f in g if f.header).most_common(4))}
        e["clipped_ltf"] = sum(f.clipped_ltf for f in g)
        classes = collections.defaultdict(list)
        for f in g:
            classes[frame_class(f)].append(f)
        e["classes"] = {k: {"frames": len(v), "clipped_ltf": sum(f.clipped_ltf for f in v),
                            "csi": csi_series(v)}
                        for k, v in sorted(classes.items(), key=lambda kv: -len(kv[1]))[:6]}
        e["csi_all_classes"] = csi_series(g)
        T.append(e)
    S["transmitters"] = T
    S["cfo_khz_median"] = float(np.median([f.cfo_hz for f in sig]) / 1e3) if sig else None
    return S


def summarise_dsss(frames):
    S = {"frames": len(frames), "hdr_ok": sum(f.hdr_ok for f in frames),
         "fcs_ok": sum(f.fcs_ok for f in frames), "clipped": sum(f.clipped for f in frames),
         "rates": {str(k): v for k, v in collections.Counter(f.rate for f in frames if f.hdr_ok).items()}}
    ok = [f for f in frames if f.fcs_ok]
    S["kinds"] = dict(collections.Counter(f"type{f.header['type']}/sub{f.header['subtype']}" for f in ok))
    by = collections.defaultdict(list)
    for f in ok:
        if f.header["type"] == 0 and f.header["subtype"] == 8:
            by[f.header["addr2"]].append(f)
    B = {}
    for bssid, fl in by.items():
        t = np.array([f.t for f in fl]) / m.FS
        d = np.diff(t)
        e = {"count": len(fl),
             "ssid": collections.Counter(f.header.get("ssid", "") for f in fl).most_common(1)[0][0],
             "interval_tu": fl[0].header.get("beacon_interval_tu"),
             "ds_channel": fl[0].header.get("ds_channel"),
             "rate_mbps": fl[0].rate, "length_us": fl[0].length_us,
             "clipped": sum(f.clipped for f in fl),
             "spacing_ms_median": round(float(np.median(d) * 1e3), 3) if len(d) else None,
             "spacing_ms_min_max": [round(float(d.min() * 1e3), 3), round(float(d.max() * 1e3), 3)] if len(d) else None,
             "missed": int(np.sum(np.round(d / 0.1024) - 1)) if len(d) else 0}
        ts = np.array([f.header["timestamp_us"] for f in fl], float) * 1e-6
        if len(ts) > 2:
            k = np.polyfit(ts - ts[0], t - t[0], 1)
            e["clock_offset_ppm"] = round(float((k[0] - 1) * 1e6), 2)
            e["expected_cfo_khz_at_fc"] = None        # filled by caller (needs fc)
        uc = [f for f in fl if not f.clipped and f.w is not None]
        if len(uc) >= 2:
            P = np.array([dsss.dsss_profile(f.w) * np.sqrt(f.sym_power) for f in uc])
            e["dsss_csi_unclipped"] = csi_stability(P)
            e["dsss_csi_unclipped"].pop("phase_std_rad_per_k_median", None)
            e["sym_power_db_std"] = round(float(np.std(10 * np.log10([f.sym_power for f in uc]))), 3)
        e["rank1_median"] = round(float(np.median([f.rank1 for f in fl])), 3)
        B[bssid] = e
    S["beacons"] = B
    return S


def run_file(path, fc=2412e6, lo=2429e6, secs=None):
    t0 = time.time()
    of = ofdm_frames(path, fc, lo, secs)
    t1 = time.time()
    df = dsss.frames_in_file(path, fc, lo, secs)
    t2 = time.time()
    S = {"file": path, "secs": secs, "ofdm": summarise_ofdm(of), "dsss": summarise_dsss(df),
         "runtime_s": {"ofdm": round(t1 - t0, 1), "dsss": round(t2 - t1, 1)}}
    for e in S["dsss"]["beacons"].values():
        if "clock_offset_ppm" in e:
            # Beacon TSF runs at the AP's crystal; our samples at ours. If the AP clock is fast by
            # eps, the fitted slope is 1/(1+eps) and its carrier lands at +eps*fc in our baseband.
            e["expected_cfo_khz_at_fc"] = round(-e["clock_offset_ppm"] * 1e-6 * fc / 1e3, 2)
    return S, of, df


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="+")
    ap.add_argument("--fc", type=float, default=2412e6)
    ap.add_argument("--lo", type=float, default=2429e6)
    ap.add_argument("--secs", type=float)
    ap.add_argument("--json")
    ap.add_argument("--frames", help="npz of per-frame OFDM records (t, cfo, rate, fmt, H, ...)")
    a = ap.parse_args(argv)
    allS = []
    for p in a.files:
        S, of, df = run_file(p, a.fc, a.lo, a.secs)
        allS.append(S)
        print(json.dumps(S, indent=1, default=lambda o: None)[:20000])
        if a.frames:
            sig = [f for f in of if f.sig_ok]
            np.savez(a.frames if len(a.files) == 1 else f"{a.frames}.{len(allS)}.npz",
                     t=np.array([f.t for f in sig]), cfo=np.array([f.cfo_hz for f in sig]),
                     rate=np.array([f.rate for f in sig]), length=np.array([f.length for f in sig]),
                     fmt=np.array([f.fmt for f in sig]), clipped=np.array([f.clipped for f in sig]), clipped_ltf=np.array([f.clipped_ltf for f in sig]),
                     cls=np.array([frame_class(f) for f in sig]),
                     snr=np.array([f.snr_db for f in sig]), power=np.array([f.power_db for f in sig]),
                     H=np.array([f.H for f in sig]),
                     addr1=np.array([(f.header or {}).get("addr1", "") for f in sig]),
                     addr2=np.array([(f.header or {}).get("addr2", "") for f in sig]),
                     dsss_t=np.array([f.t for f in df if f.fcs_ok]),
                     dsss_addr2=np.array([f.header.get("addr2", "") for f in df if f.fcs_ok]),
                     dsss_kind=np.array([f.header["subtype"] for f in df if f.fcs_ok]))
    if a.json:
        json.dump(allS, open(a.json, "w"), indent=1, default=lambda o: None)


if __name__ == "__main__":
    main()
