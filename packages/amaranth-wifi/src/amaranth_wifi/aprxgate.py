"""The AP receiver's OFDM candidate gate on air recordings (docs/APRX_NOTES.md, the gate on SNR and CFO).

    python -m amaranth_wifi.aprxgate FILE.npy [FILE.npy ...] [--chan 8] [--secs S] [--json out.json]

Runs the bit-exact model (aprx_fixed.receiver) over each recording twice, gate off and gate on (6 dB / 125.44 kHz,
the access point's reset), and reports: candidates processed, L-SIG passes (= records emitted), FCS-good frames,
candidates the gate dropped (SNR half / CFO half), the receiver time committed to frames whose FCS failed ("blank":
the detector takes no new candidate before a committed frame's LENGTH has gone by), FCS-good frames the gate lost
(keyed by start index), and FCS-good frames the gate won back (frames hidden by a blanking garbage L-SIG).
LO 2429 MHz; --chan picks the Wi-Fi channel the recording was made for (1 or 8 inside that window).

Memory: the recording is streamed in windows of --chunk seconds (default 0.1 s) read from a memory map, each with a
pre-roll of (nblk + 2) floor blocks (decimator transient, detector sums and the noise-floor history; window starts
on a floor-block boundary so the floor is the whole-file one) and a tail of 8 blocks (the longest legal frame,
4095 octets at 6 Mbit/s = 110k samples at 20 MS/s, is processed whole). Candidates are taken only inside the
window's own span, and the detector-busy state carries across windows, so the result is the same as the
whole-file model (test_aprxgate_chunked_equals_whole; also checked on 0.3 s of an air recording: 688 records
identical). Peak memory measured 1.24 GB at 0.1 s and 2.25 GB at 0.2 s per process, whatever the file length
(the whole-file version took 5 GB and growing on a 4 s file). Run one at a time.
"""
from __future__ import annotations

import argparse
import collections
import json

import numpy as np

from . import aprx_fixed as ax
from . import fixed as fx


def chan_hz(ch):
    return 2484e6 if ch == 14 else (2407 + 5 * ch) * 1e6


def _mix_at(i, q, inc, start):
    """fx.mix for samples start .. start + len - 1 of a stream (NCO phase from the stream's reset)."""
    ph = ((np.arange(len(i), dtype=np.int64) + start) * (int(inc) & 0xFFFFFFFF)) & 0xFFFFFFFF
    cos, sin = fx.nco(ph); del ph
    mi = (i * cos + q * sin) >> fx.MIX_DROP
    mq = (q * cos - i * sin) >> fx.MIX_DROP
    return mi, mq


def windows(path, cfg, secs=None, chunk_s=0.1):
    """Yield (base, front, lo, hi) per window: base = the window's first 20 MS/s index, front = aprx_fixed.front's
    dict over the window (window-relative indices), candidates to take = window-relative t in [lo, hi)."""
    a = np.load(path, mmap_mode="r")
    n60 = len(a) if secs is None else min(len(a), int(secs * 60e6))
    n60 -= n60 % 3
    ny = n60 // 3
    B = cfg.block
    pre, post = (cfg.nblk + 2) * B, 8 * B
    step = max(B, int(chunk_s * 20e6) // B * B)
    for s in range(0, ny, step):
        e = min(ny, s + step)
        w0 = max(0, s - pre); w1 = min(ny, e + post)
        raw = np.asarray(a[3 * w0:3 * w1])
        i = raw[:, 0].astype(np.int64); q = raw[:, 1].astype(np.int64); del raw
        mi, mq = _mix_at(i, q, cfg.inc, 3 * w0)
        yr, yi = fx.decimate(mi), fx.decimate(mq); del mi, mq
        rail = fx.rails(i, q)[:len(yr)]; del i, q
        if w1 < ny:                       # decimate() drops outputs without a full window: only at the file's end
            yr, yi, rail = yr[:w1 - w0], yi[:w1 - w0], rail[:w1 - w0]
        det, cands = ax.detector(yr, yi, cfg.floor_k, cfg.thr_sh, cfg.block, cfg.nblk)
        det = None
        yield w0, dict(yr=yr, yi=yi, rail=rail, det=det, cands=cands), s - w0, e - w0


def receiver_chunked(path, cfgs, secs=None, chunk_s=0.1):
    """aprx_fixed.receiver over a recording, streamed (see the module docstring), for several Cfg at once (one front
    end: the Cfg must differ only in the gate). Returns (list of frame lists with absolute t/end/busy, n_y)."""
    outs = [[] for _ in cfgs]; busy = [None] * len(cfgs); ny = 0
    for base, fr, lo, hi in windows(path, cfgs[0], secs, chunk_s):
        ny = max(ny, base + len(fr["yr"]))
        for k, cfg in enumerate(cfgs):
            proc = ax.Processor(fr["yr"], fr["yi"], fr["rail"], cfg)
            for t, cr, ci in fr["cands"]:
                if not lo <= t < hi: continue
                if busy[k] is not None and t + base < busy[k]: continue
                r = proc.process(t, cr, ci)
                if r is None: continue
                r.t += base; r.busy += base
                if r.end: r.end += base
                r.soft = []; r.dbg = {}; r.sig_bits = None
                busy[k] = r.busy; outs[k].append(r)
    return outs, ny


def load(path, secs=None):
    a = np.load(path, mmap_mode="r")
    n = len(a) if secs is None else min(len(a), int(secs * 60e6))
    n -= n % 3
    raw = np.asarray(a[:n])
    return raw[:, 0].astype(np.int64), raw[:, 1].astype(np.int64)


def cfg_for(ch, gate, lo=2429e6):
    fc = chan_hz(ch)
    return ax.Cfg(inc=fx.inc_for(fc - lo), sfo_k=ax.sfo_k_for(fc), block=16384, nblk=4,
                  gate_snr=ax.AP_GATE_SNR_Q if gate else 0, gate_cfo=ax.AP_GATE_CFO_Q if gate else 0)


def summary(out, n_y):
    ok = [r for r in out if r.status == "ok"]
    good = [r for r in ok if r.fcs_ok]
    blank = sum(r.end - r.t for r in ok if not r.fcs_ok)
    st = collections.Counter(r.status for r in out)
    return dict(candidates=len(out), lsig_ok=len(ok), fcs_ok=len(good), bad_records=len(ok) - len(good),
                weak=st["weak"], sig_fail=st["sig"], snr_gated=st["snr_gated"], cfo_gated=st["cfo_gated"],
                blank_frac=round(blank / max(1, n_y), 4))


def stats(vals):
    if not vals:
        return None
    v = np.sort(np.asarray(vals, float))
    return dict(n=len(v), min=round(float(v[0]), 2), p10=round(float(v[len(v) // 10]), 2),
                median=round(float(v[len(v) // 2]), 2), max=round(float(v[-1]), 2))


def run(path, ch, secs=None, chunk_s=0.1):
    (off, on), ny = receiver_chunked(path, [cfg_for(ch, False), cfg_for(ch, True)], secs, chunk_s)
    res = dict(file=path, chan=ch, secs=round(3 * ny / 60e6, 3))
    res["gate_off"] = summary(off, ny); res["gate_on"] = summary(on, ny)
    k = lambda r: r.t
    good_off = {k(r): r for r in off if r.status == "ok" and r.fcs_ok}
    good_on = {k(r): r for r in on if r.status == "ok" and r.fcs_ok}
    lost = [good_off[t] for t in good_off if t not in good_on]
    won = [good_on[t] for t in good_on if t not in good_off]
    res["fcs_ok_lost"] = [dict(t=r.t, snr_db=r.snr_q / 4, cfo_khz=ax.cfo_hz(r) / 1e3, rate=r.rate) for r in lost]
    res["fcs_ok_won"] = len(won)
    ok_off = [r for r in off if r.status == "ok"]
    res["gate_off_fcs_ok_snr_db"] = stats([r.snr_q / 4 for r in ok_off if r.fcs_ok])
    res["gate_off_fcs_ok_abs_cfo_khz"] = stats([abs(ax.cfo_hz(r)) / 1e3 for r in ok_off if r.fcs_ok])
    res["gate_off_bad_snr_db"] = stats([r.snr_q / 4 for r in ok_off if not r.fcs_ok])
    res["gate_off_bad_abs_cfo_khz"] = stats([abs(ax.cfo_hz(r)) / 1e3 for r in ok_off if not r.fcs_ok])
    bad = [r for r in ok_off if not r.fcs_ok]
    res["gate_off_bad_would_pass_gate"] = sum(
        r.snr_q >= ax.AP_GATE_SNR_Q and abs(r.cfo20) <= ax.AP_GATE_CFO_Q << 7 for r in bad)
    tas = collections.Counter()
    for r in on:
        if r.status == "ok" and r.fcs_ok and r.psdu is not None and len(r.psdu) >= 16:
            tas[bytes(r.psdu[10:16]).hex(":")] += 1
    res["gate_on_fcs_ok_by_ta"] = dict(tas.most_common(8))
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--chan", type=int, default=8)
    ap.add_argument("--secs", type=float)
    ap.add_argument("--json")
    ap.add_argument("--chunk", type=float, default=0.1, help="window length, seconds (peak memory ~2.2 GB at 0.2 s)")
    a = ap.parse_args(argv)
    allres = []
    for p in a.paths:
        r = run(p, a.chan, a.secs, a.chunk)
        allres.append(r)
        print(json.dumps(r, indent=1, default=str), flush=True)
    if a.json:
        with open(a.json, "w") as f:
            json.dump(allres, f, indent=1, default=str)


if __name__ == "__main__":
    main()
