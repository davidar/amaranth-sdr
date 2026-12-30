# SPDX-License-Identifier: MIT
"""LoraTx -> channel (CFO, timing offset, noise, decimator filter) -> LoraRx, both in the Amaranth simulator."""

import random

import numpy as np
import pytest

from amaranth_lora import fixed, model
from common import channel, contract
from rxsim import compare, run_rx
from test_loratx import frame, run_tx


def round_trip(sf, seed, n_bytes, cr, li=False, snr=3.0):
    bw = 125e3
    rnd, rs = random.Random(seed), np.random.default_rng(seed)
    ldro = model.ldro_auto(sf, bw)
    f = frame(bytes(rnd.randrange(256) for _ in range(n_bytes)), sf=sf, cr=cr, ldro=ldro, li=li, sync_word=0x12)
    (i, q, n), = run_tx([f], sf_max=sf)
    z = (i + 1j * q) / 32767.0
    # fractional timing offset: shift by a random part of a sample through the decimator's interpolation
    y = channel(z, 2 * bw, bw, snr, rnd.uniform(-0.03, 0.03) * bw, rs, rnd.randrange(3 << sf, 6 << sf), 4 << sf)
    xi, xq = contract(y, 2 * bw, bw)
    cfg = fixed.RxConfig(sf, ldro=ldro)
    got = run_rx(xi, xq, sf, ldro=ldro, sf_min=sf, sf_max=sf)
    compare(fixed.receive(xi, xq, cfg), got, sf)
    ok = [g for g in got if g.get("crc_ok")]
    assert len(ok) == 1 and ok[0]["bytes"] == f["payload"]


def test_sf7():
    round_trip(7, 11, 10, 1)


def test_sf9_long_interleaving():
    round_trip(9, 12, 6, 4, li=True)


@pytest.mark.slow
def test_sf12():
    round_trip(12, 13, 3, 2)
