"""Synthetic 60 MS/s streams for the AP receiver tests (aprx.py, aprx_fixed.py).

Unlike synth.py, the carrier offset and the sample-clock offset come from one oscillator error (ppm), as in a real
transmitter (IEEE 802.11-2024 17.3.9.5/17.3.9.6: carrier and symbol clock from the same reference): a frame
sent with error d arrives as x(n (1 + d)) e^{j 2 pi d f_c n T}. Frames are txmodel.ofdm_frame (all eight rates),
noise is white over the 60 MHz band with the SNR defined in 20 MHz (txsweep's definition).
"""
from __future__ import annotations

import numpy as np
from scipy import signal as sps

from . import fixed as fx
from . import txmodel as t

FC = 2412e6                                   # Wi-Fi channel 1: the window position fixed.py's mixer reset selects


def resample_ppm(x, d, ntaps=24):
    """y[n] = x(n (1 + d)) by windowed-sinc interpolation (x oversampled x3 already, so 24 taps are plenty)."""
    n = np.arange(int(len(x) / (1 + d)) - ntaps)
    tpos = n * (1 + d)
    i0 = np.floor(tpos).astype(np.int64)
    fr = tpos - i0
    y = np.zeros(len(n), complex)
    h = ntaps // 2
    for k in range(-h + 1, h + 1):
        idx = np.clip(i0 + k, 0, len(x) - 1)
        arg = k - fr
        w = np.sinc(arg) * (0.5 + 0.5 * np.cos(np.pi * arg / (h + 1)))
        y += x[idx] * w
    return y


def stream(frames, snr_db=30.0, amp=250.0, gap=800, pre=8000, seed=0, fc_off=-17e6, taps=None, floor_noise=4.0):
    """frames: list of (psdu, rate, ppm[, scrambler]). Returns (i12, q12, starts): starts = 60 MS/s index of each frame.
    psdu may instead be a complex array of 20 MS/s baseband samples (e.g. synth.tx_ht), sent as given (rate ignored).

    snr_db: frame power over noise power in 20 MHz (None: no added noise except the 12-bit floor_noise)."""
    rng = np.random.default_rng(seed)
    parts = [np.zeros(3 * pre, complex)]
    starts = []
    pos = 3 * pre
    for fr in frames:
        psdu, rate, ppm = fr[:3]
        scr = fr[3] if len(fr) > 3 else int(rng.integers(1, 128))
        x = (np.asarray(psdu, complex) / np.sqrt(np.mean(np.abs(psdu) ** 2) / _p_ref(frames))
             if isinstance(psdu, np.ndarray) and np.iscomplexobj(psdu)
             else t.ofdm_frame(psdu, rate, scrambler_init=scr).astype(complex))
        if taps is not None:
            x = np.convolve(x, taps)
        x60 = sps.resample_poly(np.concatenate([np.zeros(20), x, np.zeros(20)]), 3, 1)
        d = ppm * 1e-6
        if d:
            x60 = resample_ppm(x60, d)
        x60 = x60 * np.exp(2j * np.pi * (d * FC / 60e6 * np.arange(len(x60)) + rng.random()))
        starts.append(pos + 60)
        parts += [x60, np.zeros(3 * gap, complex)]
        pos += len(x60) + 3 * gap
    x = np.concatenate(parts)
    off = fx.inc_hz(fx.inc_for(fc_off))
    x = x * np.exp(2j * np.pi * off / 60e6 * np.arange(len(x)))
    # unit power over each frame -> amp rms
    p = _p_ref(frames)
    x = x / np.sqrt(p) * amp
    if snr_db is not None:
        nv = 3 * amp ** 2 / 10 ** (snr_db / 10)          # 60 MHz band: 3 x the noise in 20 MHz
        x += np.sqrt(nv / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    x += floor_noise * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    i = np.clip(np.round(x.real), -2048, 2047).astype(np.int64)
    q = np.clip(np.round(x.imag), -2048, 2047).astype(np.int64)
    return i, q, starts


def _p_ref(frames):
    ps = [np.mean(np.abs(t.ofdm_frame(f[0], f[1], scrambler_init=1)) ** 2) for f in frames
          if not (isinstance(f[0], np.ndarray) and np.iscomplexobj(f[0]))]
    return float(np.mean(ps)) if ps else 1.0


def rand_psdu(rng, length):
    return t.with_fcs(rng.integers(0, 256, length - 4, dtype=np.uint8).tobytes())
