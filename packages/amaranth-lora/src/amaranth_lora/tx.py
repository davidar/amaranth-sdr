# SPDX-License-Identifier: MIT
"""LoRa waveform synthesis (complex baseband, constant envelope).

Frame: ``preamble`` up-chirps of id 0, two sync chirps, two down-chirps plus the first quarter of a third, then the
payload chirps. Every symbol starts at phase 0. Sample rate is arbitrary (``fs`` need not be a multiple of BW):
each output sample is placed on the chip time axis t = n * BW / fs.
"""

import numpy as np

from . import model

__all__ = ["sync_ids", "frame_symbols", "chirp", "synthesize", "frame_iq"]


def sync_ids(sync_word, sf, signed=False):
    """Sync chirp ids: 8 x each nibble (``signed``: nibbles >= 8 sent as nibble - 16, the LR11x0 form)."""
    N = 1 << sf
    hi, lo = (sync_word >> 4) & 0xF, sync_word & 0xF
    if signed:
        hi = hi - 16 if hi >= 8 else hi
        lo = lo - 16 if lo >= 8 else lo
    return (8 * hi) % N, (8 * lo) % N


def frame_symbols(ids, sf, preamble=8, sync_word=0x12, signed_sync=False):
    """List of (kind, id, length_in_chips) for a whole frame; kind "up" or "down"."""
    N = 1 << sf
    s1, s2 = sync_ids(sync_word, sf, signed_sync)
    syms = [("up", 0, N)] * preamble + [("up", s1, N), ("up", s2, N)]
    syms += [("down", 0, N), ("down", 0, N), ("down", 0, N // 4)]
    syms += [("up", int(k) % N, N) for k in ids]
    return syms


def _phase_up(tau, k, N):
    """Phase (radians) of up-chirp id k at chip time tau in [0, N)."""
    ph = 2 * np.pi * (tau * tau / (2 * N) + (k / N - 0.5) * tau)
    wrap = tau >= (N - k)
    return ph - 2 * np.pi * np.where(wrap, tau - (N - k), 0.0)


def chirp(k, sf, os=1, down=False):
    """One symbol at ``os`` samples per chip (``os`` integer)."""
    N = 1 << sf
    tau = np.arange(N * os) / os
    ph = _phase_up(tau, 0 if down else k, N)
    return np.exp(-1j * ph) if down else np.exp(1j * ph)


def synthesize(symbols, sf, bw, fs, t0_chips=0.0):
    """Complex samples for ``symbols`` (from ``frame_symbols``). Output sample n sits at chip time
    t0_chips + n * bw / fs from the start of the first symbol; ``t0_chips`` < 0 gives leading silence."""
    N = 1 << sf
    starts = np.cumsum([0] + [s[2] for s in symbols])
    total = starts[-1]
    n_out = int(np.floor((total - t0_chips) * fs / bw))
    t = t0_chips + np.arange(n_out) * (bw / fs)
    out = np.zeros(n_out, dtype=np.complex128)
    idx = np.searchsorted(starts, t, side="right") - 1
    valid = (idx >= 0) & (idx < len(symbols))
    kinds = np.array([1 if s[0] == "down" else 0 for s in symbols] + [0])
    ks = np.array([s[1] for s in symbols] + [0])
    iv = np.where(valid, idx, len(symbols))
    tau = t - starts[np.minimum(iv, len(symbols))]
    k = np.where(kinds[iv] == 1, 0, ks[iv])
    ph = _phase_up(np.where(valid, tau, 0.0), k, N)
    ph = np.where(kinds[iv] == 1, -ph, ph)
    out[valid] = np.exp(1j * ph[valid])
    return out


def frame_iq(payload, sf, bw, fs, cr=1, crc=True, ldro=None, implicit=False, long_interleaving=False,
             li_ldro="reduced", preamble=8, sync_word=0x12, signed_sync=False, t0_chips=0.0):
    """Bytes -> complex baseband of one frame."""
    if ldro is None:
        ldro = model.ldro_auto(sf, bw)
    ids = model.encode(payload, sf, cr, crc, ldro, implicit, long_interleaving, li_ldro)
    return synthesize(frame_symbols(ids, sf, preamble, sync_word, signed_sync), sf, bw, fs, t0_chips)
