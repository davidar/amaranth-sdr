"""Compare frame records: the gateware (fixed.py records, or source-53 words from Verilator) against model.py.

model.py runs in "gateware mode" on the same samples: the same channel offset (the NCO's exact frequency), the
gateware's noise-floor rule (block minimum of P, K / 8) and the |H|^2-weighted format test. Then the only
differences left are fixed-point ones. `model_frames(..., gateware_mode=False)` gives model.py as published
(10th-percentile floor per chunk, Y / H format test) for the deviation count.
"""
from __future__ import annotations

import numpy as np

from . import fixed as fx
from . import model as fm


def model_frames(i12, q12, inc, floor_k=fx.FLOOR_K, gateware_mode=True):
    """model.py over the whole span from reset (one chunk): list of Frame with t, t_ltf in 20 MS/s indices."""
    x = np.asarray(i12, np.float64) + 1j * np.asarray(q12, np.float64)
    y = fm.channelise(x, fx.inc_hz(inc), n0=0)
    y = y[:len(x) // 3]
    rx = fm.Receiver(format_weighted=gateware_mode)
    if gateware_mode:
        c, p = fm.autocorr_metric(y)
        B = fx.FLOOR_BLOCK
        floor = np.full(len(p), np.inf)
        N = np.arange(len(p)) + 63                       # gateware index of p[n]
        blk = N // B
        nb = blk.max() + 1 if len(blk) else 0
        bmin = [p[blk == b].min() if np.any(blk == b) else np.inf for b in range(nb)]
        for b in range(1 + fx.FLOOR_NBLK, nb):
            floor[blk == b] = min(bmin[b - fx.FLOOR_NBLK:b])
        rx.pwr_k = floor_k / 8
        frames = rx.run(y, noise=floor)
    else:
        frames = rx.run(y)
    raw = np.stack([np.asarray(i12), np.asarray(q12)], 1)
    for f in frames:
        r0, r1 = 3 * f.t, 3 * max(f.end, f.t + 400)
        f.clipped = bool((np.abs(raw[r0:r1]) >= fx.RAIL).any())
        l0 = max(0, 3 * (f.t_ltf - 32))
        f.clipped_ltf = bool((np.abs(raw[l0:3 * (f.t_ltf + 128)]) >= fx.RAIL).any())
    return frames, y


def gain_gw_over_model():
    """H_gw / H_model: mixer 65535/8192, derotator 65535/65536, FIR DC gain 1, LTF1 + LTF2 (x2), unnormalised FFT."""
    return 2 * (65535 / 8192) * (65535 / 65536)


def compare(recs, frames, tol=2):
    """Match records to model frames by detection time (+-tol samples). Returns (rows, summary dict)."""
    used = set()
    rows = []
    byt = sorted(frames, key=lambda f: f.t)
    ts = np.array([f.t for f in byt])
    for r in recs:
        j = None
        if len(ts):
            k = int(np.searchsorted(ts, r.t))
            for kk in (k - 1, k, k + 1):
                if 0 <= kk < len(ts) and abs(ts[kk] - r.t) <= tol and kk not in used:
                    if j is None or abs(ts[kk] - r.t) < abs(ts[j] - r.t):
                        j = kk
        if j is not None:
            used.add(j)
        rows.append((r, byt[j] if j is not None else None))
    unmatched_model = [f for k, f in enumerate(byt) if k not in used]
    return rows, unmatched_model


def csi_err_db(r, f):
    """NMSE (dB) of the record's H (dequantised: 12-bit after the block exponent) against the model's H, after the
    fixed gain gw/model."""
    Hq = ((r.H[:, 0] >> r.csi_exp) + 1j * (r.H[:, 1] >> r.csi_exp)) * (1 << r.csi_exp) / gain_gw_over_model()
    e = np.sum(np.abs(Hq - f.H) ** 2) / np.sum(np.abs(f.H) ** 2)
    return 10 * np.log10(max(e, 1e-30))


def quant_floor_db(r):
    """The quantisation floor of the 12-bit CSI word: LSB^2 / 6 per subcarrier (uniform in both parts) over
    the mean |H|^2 of the frame."""
    H = r.H[:, 0] + 1j * r.H[:, 1]
    lsb = 1 << r.csi_exp
    return 10 * np.log10((lsb * lsb / 6) / np.mean(np.abs(H) ** 2))
