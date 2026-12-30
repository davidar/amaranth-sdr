# SPDX-License-Identifier: MIT
"""Stimulus shared by the tests: channel model, input-contract conversion, the vectors in tests/vectors."""

import glob
import json
import os

import numpy as np

from amaranth_lora import fixed, rx, tx

HERE = os.path.dirname(os.path.abspath(__file__))
VDIR = os.environ.get("LORA_VECTORS", os.path.join(HERE, "vectors"))
SIDECARS = sorted(glob.glob(os.path.join(VDIR, "*.json")))


def channel(x, fs, bw, snr_db, cfo_hz, rs, lead, tail):
    """Leading/trailing silence (samples), CFO, random phase, complex AWGN at ``snr_db`` in the channel."""
    x = np.concatenate([np.zeros(lead), x, np.zeros(tail)])
    x = x * np.exp(2j * np.pi * (cfo_hz * np.arange(len(x)) / fs + rs.random()))
    noise = (rs.standard_normal(len(x)) + 1j * rs.standard_normal(len(x))) / np.sqrt(2)
    return x + noise * np.sqrt(10 ** (-snr_db / 10) * fs / bw)


def contract(z, fs, bw, rms=3000.0):
    """Any-rate complex baseband -> the receiver's input contract: 2 samples per chip, band-limited to 0.6 BW
    (what the decimator in front of the gateware does), int16 at the given RMS."""
    y = rx.resample(z, fs, 2 * bw, cutoff_hz=0.6 * bw)
    return fixed.quantise(y, rms=rms)


def vector_iq(meta):
    """A vector's frame as complex baseband at its ``channel`` rate: the stored chirp ids through ``tx.synthesize``,
    12 symbols of silence before and 8 after, then the carrier offset and the noise the sidecar names (seeded)."""
    sf, bw, ch = meta["sf"], meta["bw_hz"], meta["channel"]
    N, fs = 1 << sf, ch["samples_per_chip"] * meta["bw_hz"]
    x = tx.synthesize(tx.frame_symbols(meta["chirp_ids"], sf, meta["preamble"], meta["sync_word"]), sf, bw, fs,
                      t0_chips=-12 * N)
    rs = np.random.default_rng(ch["seed"])
    return channel(x, fs, bw, ch["snr_db"], ch["cfo_hz"], rs, 0, 8 * N * ch["samples_per_chip"]), fs


def load_vector(js, lead_symbols=3):
    """Vector -> (meta, i, q) at 2 samples per chip (the gateware's input contract), with ``lead_symbols`` symbols
    of the leading silence kept. ``meta["sf"]`` / ``meta["ldro"]`` give the receiver configuration (``rx_config``)."""
    meta = json.load(open(js))
    z, fs = vector_iq(meta)
    sym = (1 << meta["sf"]) / meta["bw_hz"]
    z = z[int(round((12 - lead_symbols) * sym * fs)):]
    i, q = contract(z, fs, meta["bw_hz"], rms=4000.0)
    return meta, i, q


def rx_config(meta):
    """The receiver configuration a vector's sidecar names."""
    return fixed.RxConfig(meta["sf"], ldro=meta["ldro"])
