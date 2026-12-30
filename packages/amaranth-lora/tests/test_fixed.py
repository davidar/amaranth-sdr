# SPDX-License-Identifier: MIT
"""The bit-exact model (amaranth_lora.fixed) as a receiver: vectors, round trips, and how it tracks the float
receiver rx.py near sensitivity. The gateware equals this model (test_lorarx.py), so these runs stand for it."""

import random

import numpy as np
import pytest

from amaranth_lora import fixed, model, rx, tx
from common import SIDECARS, channel, contract, load_vector, rx_config


@pytest.mark.skipif(not SIDECARS, reason="no vectors")
@pytest.mark.parametrize("js", SIDECARS, ids=lambda p: p.rsplit("/", 1)[-1][:-5])
def test_vector(js):
    meta, i, q = load_vector(js)
    N = 1 << meta["sf"]
    got = [f for f in fixed.receive(i, q, rx_config(meta)) if f.ok]
    assert len(got) == 1
    f = got[0]
    assert f.decoded.payload.hex() == meta["payload_hex"]
    assert [int(k) for k in f.ids] == meta["chirp_ids"]
    assert f.decoded.long_interleaving == meta["header"]["long_interleaving"]
    # sync ids are read relative to the rounded preamble peak: with the carrier half a bin off (the 111-byte vector
    # sits at 1.495 bins) the integer model can report one of them a bin away (docs/GATEWARE_NOTES.md, OPEN)
    assert all(min((a - s) % N, (s - a) % N) <= 1 for a, s in zip(f.sync, meta["sync_chirp_ids"]))
    assert abs(f.cfo / 256 - meta["channel"]["cfo_hz"] / (meta["bw_hz"] / N)) < 0.25


@pytest.mark.parametrize("sf", range(7, 13))
def test_round_trip(sf):
    bw = 125e3
    for trial in range(4):
        rnd, rs = random.Random(sf * 10 + trial), np.random.default_rng(sf * 10 + trial)
        p = bytes(rnd.randrange(256) for _ in range(rnd.randrange(1, 40)))
        cr = rnd.choice((1, 2, 3, 4))
        li = cr != 3 and rnd.random() < 0.5
        ldro = model.ldro_auto(sf, bw)
        x = tx.frame_iq(p, sf, bw, 2 * bw, cr=cr, long_interleaving=li, sync_word=0x2B, t0_chips=-rnd.uniform(0, 1))
        y = channel(x, 2 * bw, bw, 0.0, rnd.uniform(-0.03, 0.03) * bw, rs, rnd.randrange(4 << sf, 10 << sf), 8 << sf)
        i, q = contract(y, 2 * bw, bw)
        got = fixed.receive(i, q, fixed.RxConfig(sf, ldro=ldro))
        assert len(got) == 1 and got[0].ok and got[0].decoded.payload == p
        assert got[0].sync == (16, 88 % (1 << sf))


@pytest.mark.slow
@pytest.mark.parametrize("sf", range(7, 13))
def test_tracks_float_receiver_near_sensitivity(sf):
    """At the SX1276 demodulator limit + 3 dB the model decodes at most one frame in ten fewer than rx.py."""
    bw = 125e3
    snr = -7.5 - 2.5 * (sf - 7) + 3
    a = b = 0
    for t in range(10):
        rnd, rs = random.Random(sf * 100 + t), np.random.default_rng(sf * 100 + t)
        p = bytes(rnd.randrange(256) for _ in range(16))
        x = tx.frame_iq(p, sf, bw, 2 * bw, t0_chips=-rnd.uniform(0, 2))
        y = channel(x, 2 * bw, bw, snr, rnd.uniform(-0.02, 0.02) * bw, rs, rnd.randrange(4 << sf, 10 << sf), 8 << sf)
        i, q = contract(y, 2 * bw, bw)
        a += any(f.ok and f.decoded.payload == p for f in fixed.receive(i, q, fixed.RxConfig(sf, ldro=sf >= 11)))
        b += any(f.ok and f.payload == p for f in rx.receive(y, 2 * bw, sf, bw))
    assert a >= b - 1


def test_noise_only_finds_nothing():
    rs = np.random.default_rng(5)
    z = (rs.standard_normal(200000) + 1j * rs.standard_normal(200000))
    i, q = fixed.quantise(z, rms=3000)
    assert [f for f in fixed.receive(i, q, fixed.RxConfig(8)) if f.hdr_ok] == []


def test_tx_samples_are_the_float_waveform():
    """The transmitter's integer chirps equal tx.py's waveform within the 10-bit phase table's error."""
    for sf, os_log in ((7, 0), (8, 1), (10, 2)):
        ids = model.encode(b"hello", sf, 2)
        i, q = fixed.tx_samples(ids, sf, os_log, preamble=8, sync_word=0x34)
        ref = tx.synthesize(tx.frame_symbols(ids, sf, 8, 0x34), sf, 1.0, float(1 << os_log))
        z = (i + 1j * q) / 32767
        assert len(z) == len(ref)
        assert np.max(np.abs(z - ref)) < 2 * np.pi / 1024 + 1e-4


def test_spec_worked_example_ids():
    assert model.encode(b"Hi", 7, 1) == [97, 9, 29, 1, 29, 109, 57, 5, 22, 99, 50, 51, 41, 1, 1, 64, 1, 16]
