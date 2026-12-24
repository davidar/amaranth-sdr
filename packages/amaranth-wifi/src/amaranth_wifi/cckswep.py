"""AWGN sensitivity of the CCK decode (DsssRxModel(cck=True)) against a float reference with genie timing.

    python -m amaranth_wifi.cckswep [--frames 40] [--length 1024] [--jobs 16] [--json out.json]
                                    [--rates 2,3] [--short] [--cfo]

Each frame is a data frame to us, `length` octets in all, sent by tx_frame_any with a random oscillator error within
+-25 ppm (chip clock and, at 2.437 GHz, carrier: up to +-61 kHz), through dsss_eval.channel (AWGN, SNR = signal over
noise in 11 MHz as in DSSS_NOTES) and the receiver's own front end (front60). The same 20 MS/s stream then goes to

  model    the bit-exact DsssRxModel(cck=True): a frame passes when its PSDU and FCS come out right;
  genie    a float CCK decoder told the true chip instants (TX offset and ppm) and the true carrier offset: the same
           chip matched filter, codeword search and differential phase as the model, in floating point, with no
           timing loop and no quantisation. It passes when every PSDU symbol's bits are right.

The difference of the two 90 % points is the implementation loss of the fixed-point receiver (chip clock recovery,
interpolation, carrier derotation, widths); the limit is IMPL_LOSS_LIMIT_DB, and the exit status is 1 when a rate
exceeds it. --cfo sweeps the carrier offset alone at a fixed SNR (chip clock exact): the range of the header-based
derotation (DSSS_NOTES "CCK decode").
"""
from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from . import dsss_eval as E
from . import dsss_fixed as D
from .txsweep import snr_at

GRID = {2: (0.0, 8.0), 3: (3.0, 11.0)}           # SNR (11 MHz) grid per rate code, dB
IMPL_LOSS_LIMIT_DB = 1.5
PRE = 2400                                        # dsss_eval.channel's default lead-in
TC = 20 / 11                                      # chip period in 20 MS/s samples
J = np.array([1, 1j, -1, -1j])


def _g(x):
    """The model's interpolator response (dsss_fixed.chip_taps), continuous: the chip matched filter, Kaiser-windowed."""
    u = np.linspace(-0.5, 0.5, 33) * TC
    v = np.mean([np.sinc(x + uu) for uu in u], axis=0)
    return v * np.where(np.abs(x) <= 4, np.kaiser(1001, 5.0)[np.clip(np.round((x + 4) / 8 * 1000).astype(int), 0, 1000)], 0)


def genie_symbols(y, t_chip0, ppm, cfo_hz, rate, short, nbytes):
    """Float decisions (candidate index, phi1 change in quarter turns) per PSDU symbol, given chip 0's centre (20 MS/s
    units), the TX ppm and the CFO: carrier removed exactly, chips sampled at the true instants through the model's
    interpolator response, codeword by the largest |correlation|, phi1 from the product with the previous symbol."""
    n = np.arange(len(y))
    y = y * np.exp(-2j * np.pi * cfo_hz / 20e6 * n)
    nh = (72 + 24) if short else (144 + 48)       # preamble + header Barker symbols (11 chips each)
    nsym = nbytes * 8 // (8 if rate == 3 else 4)
    tc = TC / (1 + ppm * 1e-6)
    k = np.arange(-3, 5)
    cands = D.cck_cands(rate)
    cw = np.array([[D.CCK_COVER[i] * J[e] for i, e in enumerate(D.cck_exps(*c))] for c in cands])

    def chips(c0, m):
        t = t_chip0 + (c0 + np.arange(m)) * tc
        idx = np.floor(t).astype(int)[:, None] + k[None, :]
        return np.sum(_g(idx - t[:, None]) * y[idx], axis=1)

    b = np.array(D.BARKER, float)
    prev = np.sum(b * chips((nh - 1) * 11, 11))
    C = chips(nh * 11, 8 * nsym).reshape(nsym, 8) @ np.conj(cw).T          # [symbol][candidate]
    best = np.argmax(np.abs(C), axis=1)
    Cb = C[np.arange(nsym), best]
    ref = np.concatenate([[prev], Cb[:-1]])
    q = np.round(np.angle(Cb * np.conj(ref)) / (np.pi / 2)).astype(int) & 3
    return list(zip(best.tolist(), q.tolist()))


def truth_symbols(psdu, rate, short):
    """(candidate index, phi1 change) per PSDU symbol as transmitted (ppdu_chips)."""
    chips = D.ppdu_chips(psdu, rate, short)
    nh = (72 + 24) if short else (144 + 48)
    hdr_last = chips[(nh - 1) * 11:nh * 11]
    q_prev = int(np.round(np.angle(hdr_last[0] / D.BARKER[0]) / (np.pi / 2))) & 3
    cands = D.cck_cands(rate)
    cw = np.array([[D.CCK_COVER[i] * J[e] for i, e in enumerate(D.cck_exps(*c))] for c in cands])
    out = []
    for sym in chips[nh * 11:].reshape(-1, 8):
        q = int(np.round(np.angle(sym[7]) / (np.pi / 2))) & 3
        ci = int(np.argmax(np.abs(cw @ np.conj(sym * J[-q]))))
        out.append((ci, (q - q_prev) & 3))
        q_prev = q
    return out


def one_point(args):
    rate, short, snr_db, nframes, length, seed, mode = args
    rng = np.random.default_rng(seed)
    ok_m = ok_g = 0
    for _ in range(nframes):
        psdu = E.data_frame(length - 28, rng)
        if mode == "cfo":
            ppm, cfo = 0.0, snr_db                 # (snr_db carries the offset in Hz here)
            snr = 9.0 if rate == 3 else 5.0
        else:
            ppm = float(rng.uniform(-25, 25)); cfo = ppm * 2437.0; snr = snr_db
        toff = int(rng.integers(0, 60))
        x = D.tx_frame_any(psdu, rate, short, ppm=ppm)
        i, q = E.channel(x, snr, rng, cfo, toff, pre=PRE)
        yr, yi = D.front60(i, q, 0)
        rx = D.receive(yr, yi, mac=E.MAC, cck=True)
        ok_m += any(f.fcs_ok and f.psdu == psdu for f in rx.frames)
        if mode == "cfo":
            continue
        t0 = (PRE + toff + (D.PULSE_HALF * 11 + 30) / 11 / (1 + ppm * 1e-6)) / 3
        try:
            ok_g += genie_symbols(yr + 1j * yi, t0, ppm, cfo, rate, short, len(psdu)) == truth_symbols(psdu, rate, short)
        except IndexError:
            pass
    return rate, short, snr_db, ok_m, ok_g, nframes


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=40)
    ap.add_argument("--length", type=int, default=1024)
    ap.add_argument("--jobs", type=int, default=16)
    ap.add_argument("--rates", default="2,3", help="rate codes: 2 = 5.5, 3 = 11 Mbit/s")
    ap.add_argument("--step", type=float, default=1.0)
    ap.add_argument("--short", action="store_true", help="short preamble")
    ap.add_argument("--cfo", action="store_true", help="carrier offset sweep at a fixed SNR (model only)")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    rates = [int(r) for r in a.rates.split(",")]
    jobs = []
    for r in rates:
        if a.cfo:
            grid = [float(c) for c in (0, 40e3, 61e3, 80e3, 100e3, 120e3, 146e3)]
        else:
            lo, hi = GRID[r]
            grid = [float(s) for s in np.arange(lo, hi + 1e-9, a.step)]
        for k, s in enumerate(grid):
            jobs.append((r, a.short, s, a.frames, a.length, 1000 * r + k, "cfo" if a.cfo else "snr"))
    res = {}
    with ProcessPoolExecutor(a.jobs) as ex:
        for rate, short, s, okm, okg, n in ex.map(one_point, jobs):
            res.setdefault(rate, []).append((s, okm / n, okg / n))
            print(f"{D.RATE_MBPS[rate]:>4} Mbit/s {s:9.1f}: model {okm}/{n}" + ("" if a.cfo else f"  genie {okg}/{n}"),
                  flush=True)
    out = {"frames": a.frames, "length": a.length, "short": a.short, "points": {str(r): res[r] for r in rates}}
    if not a.cfo:
        tab = {}
        for r in rates:
            sm = snr_at([(s, m) for s, m, g in res[r]]); sg = snr_at([(s, g) for s, m, g in res[r]])
            loss = None if sm is None or sg is None else sm - sg
            tab[str(r)] = {"model": sm, "genie": sg, "loss": loss}
            print(f"{D.RATE_MBPS[r]:>4} Mbit/s: 90 % at model {sm}, genie {sg}, loss {loss} (limit {IMPL_LOSS_LIMIT_DB})")
        out["snr90"] = tab
    if a.json:
        with open(a.json, "w") as f:
            json.dump(out, f, indent=1)
    if not a.cfo and any(v["loss"] is None or v["loss"] > IMPL_LOSS_LIMIT_DB for v in out["snr90"].values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
