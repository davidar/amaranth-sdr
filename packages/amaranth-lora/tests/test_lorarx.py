# SPDX-License-Identifier: MIT
"""LoraRx against fixed.receive, value for value: synthetic frames and the vectors."""

import random

import numpy as np
import pytest

from amaranth_lora import fixed, model, tx
from common import SIDECARS, channel, contract, load_vector, rx_config
from rxsim import compare, run_rx


def synth(sf, seed, n_bytes=8, snr=5.0, cr=1, li=False, implicit=False, lead=None):
    bw = 125e3
    rnd, rs = random.Random(seed), np.random.default_rng(seed)
    p = bytes(rnd.randrange(256) for _ in range(n_bytes))
    x = tx.frame_iq(p, sf, bw, 2 * bw, cr=cr, long_interleaving=li, implicit=implicit, sync_word=0x2B,
                    t0_chips=-rnd.uniform(0, 1))
    if lead is None:
        lead = rnd.randrange(3 << sf, 7 << sf)
    y = channel(x, 2 * bw, bw, snr, rnd.uniform(-0.03, 0.03) * bw, rs, lead, 4 << sf)
    i, q = contract(y, 2 * bw, bw)
    return p, i, q


def check(i, q, cfg, **kw):
    ref = fixed.receive(i, q, cfg)
    got = run_rx(i, q, cfg.sf, ldro=cfg.ldro, implicit=cfg.implicit,
                 li_reduced=cfg.li_ldro == "reduced", **kw)
    compare(ref, got, cfg.sf)
    return ref, got


def test_sf7_frame():
    p, i, q = synth(7, 1)
    ref, got = check(i, q, fixed.RxConfig(7), sf_max=9)
    assert len(got) == 1 and got[0]["bytes"] == p and got[0]["crc_ok"]


def test_sf7_two_frames_li_and_noise_only_stretch():
    p1, i1, q1 = synth(7, 2, n_bytes=3, cr=4, li=True)
    p2, i2, q2 = synth(7, 3, n_bytes=12, cr=3, snr=0.0)
    rs = np.random.default_rng(5)
    noise = np.round(rs.standard_normal((2, 3000)) * 2000).astype(np.int64)
    i = np.concatenate([i1, noise[0], i2])
    q = np.concatenate([q1, noise[1], q2])
    ref, got = check(i, q, fixed.RxConfig(7), sf_max=9)
    assert [g["bytes"] for g in got if g["hdr_ok"]] == [p1, p2]


def test_sf7_implicit_header():
    p, i, q = synth(7, 4, n_bytes=5, cr=2, implicit=True)
    ref, got = check(i, q, fixed.RxConfig(7, implicit=(5, 2, True)), sf_max=8)
    assert got[0]["bytes"] == p


def test_sf9_frame():
    p, i, q = synth(9, 6, n_bytes=4, cr=2)
    ref, got = check(i, q, fixed.RxConfig(9), sf_max=9)
    assert got[0]["bytes"] == p


def test_input_gaps():
    p, i, q = synth(7, 7, n_bytes=2)
    check(i, q, fixed.RxConfig(7), sf_max=7, sf_min=7, gap=1)


@pytest.mark.slow
def test_sf12_frame():
    p, i, q = synth(12, 8, n_bytes=2, cr=1, snr=0.0, lead=3 << 12)
    ref, got = check(i, q, fixed.RxConfig(12, ldro=True), sf_max=12)
    assert got[0]["bytes"] == p


@pytest.mark.slow
@pytest.mark.skipif(not SIDECARS, reason="no vectors")
@pytest.mark.parametrize("js", [p for p in SIDECARS if "-sf12-" not in p],     # SF12: test_sf12_frame
                         ids=lambda p: p.rsplit("/", 1)[-1][:-5])
def test_vector(js):
    meta, i, q = load_vector(js)
    ref, got = check(i, q, rx_config(meta), sf_min=meta["sf"], sf_max=meta["sf"])
    ok = [g for g in got if g.get("crc_ok")]
    assert len(ok) == 1 and ok[0]["bytes"].hex() == meta["payload_hex"]
