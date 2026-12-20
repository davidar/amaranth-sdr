"""All-rate DATA decoder for loopback tests of txmodel.py.

model.Receiver acquires the frame (STF detection, CFO, LTF timing, channel estimate, L-SIG) and decodes
DATA only for its BPSK rates (6 and 9 Mbit/s). This module reuses that acquisition and adds a max-log
soft demapper for QPSK, 16-QAM and 64-QAM (Gray PAM per axis, clause 17.3.5.8), then the receiver's own
deinterleaver, depuncturer, Viterbi and descrambler. It is a test instrument, not a gateware reference.
"""
from __future__ import annotations

import numpy as np

from . import model as m

_LEVELS = {
    1: (np.array([-1, 1]), np.array([[0], [1]])),
    2: (np.array([-3, -1, 1, 3]), np.array([[0, 0], [0, 1], [1, 1], [1, 0]])),
    3: (np.array([-7, -5, -3, -1, 1, 3, 5, 7]),
        np.array([[0, 0, 0], [0, 0, 1], [0, 1, 1], [0, 1, 0], [1, 1, 0], [1, 1, 1], [1, 0, 1], [1, 0, 0]])),
}


def _pam_llr(v, nb):
    """Max-log soft values for one axis: >0 means bit 0 (the Viterbi's convention). v in level units."""
    lv, bits = _LEVELS[nb]
    d2 = (v[:, None] - lv[None, :]) ** 2                       # (N, levels)
    out = np.empty((len(v), nb))
    for b in range(nb):
        one = bits[:, b] == 1
        out[:, b] = d2[:, one].min(axis=1) - d2[:, ~one].min(axis=1)
    return out


def soft_demap(E, h2, nbpsc):
    """Equalised points E (48) with |H|^2 weights -> N_CBPS soft values in received (interleaved) order."""
    if nbpsc == 1:
        return -np.real(E) * h2 * 4
    nb = nbpsc // 2
    s = 1 / {2: 1 / np.sqrt(2), 4: 1 / np.sqrt(10), 6: 1 / np.sqrt(42)}[nbpsc]
    li = _pam_llr(np.real(E) * s, nb)
    lq = _pam_llr(np.imag(E) * s, nb)
    return (np.concatenate([li, lq], axis=1) * h2[:, None]).reshape(-1)


def decode(y, receiver=None, noise_var=None, track_slope=True):
    """Acquire and decode the first frame in y (20 MS/s). Returns (Frame, psdu or None, fcs_ok).

    noise_var: per-sample noise power, if known. The receiver otherwise takes its noise floor from the 10th
    percentile of the 48-sample power, which lands inside the frame when the frame fills most of y.
    track_slope: the receiver's per-symbol pilot phase slope (timing drift) correction; with only four pilots
    it is noisy at low SNR.
    """
    rx = receiver or m.Receiver(decode_data=False)
    cands, c, p = rx.detect(y, noise=None if noise_var is None else 48 * noise_var)
    for t in cands:
        f = rx.process(y, t, c, p)
        if f is None or not f.sig_ok:
            continue
        bpsc, cr, ncbps, ndbps = m.rate_params(f.rate)
        nsym = -(-(16 + 8 * f.length + 6) // ndbps)
        z = y[t:] * np.exp(-2j * np.pi * f.cfo_hz / m.FS * np.arange(len(y) - t))
        t1 = f.t_ltf - t
        s1 = t1 + 128 + m.GI + 80
        if s1 + 80 * nsym > len(z):
            return f, None, False
        soft = []
        for n in range(nsym):
            E, h2 = m._equalise(z, s1 + 80 * n, f.H, m.PILOT_POLARITY[(n + 1) % 127], track_slope)
            soft.append(m.deinterleave(soft_demap(E, h2, bpsc), ncbps, bpsc))
        nbits = nsym * ndbps
        bits = m.viterbi(m.depuncture(np.concatenate(soft), cr, 2 * nbits), terminated=False)[:nbits]
        s = np.zeros(nbits, np.uint8)
        s[:7] = bits[:7]
        for i in range(7, nbits):
            s[i] = s[i - 4] ^ s[i - 7]
        d = bits ^ s
        psdu = m.bits_to_bytes(d[16:16 + 8 * f.length])
        ok = len(psdu) >= 4 and m.fcs(psdu[:-4]) == psdu[-4:]
        return f, psdu, ok
    return None, None, False
