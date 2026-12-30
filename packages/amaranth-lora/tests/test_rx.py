# SPDX-License-Identifier: MIT
"""Waveform round trips: tx.frame_iq -> channel (CFO, delay, noise) -> rx.receive."""

import random

import numpy as np
import pytest

from amaranth_lora import model, rx, tx

BWS = (62.5e3, 125e3, 250e3, 500e3)
MATRIX = [(sf, bw, cr, li) for sf in range(7, 13) for bw in BWS for cr in (1, 2, 3, 4) for li in (False, True)
          if not (li and cr == 3)]


def channel(x, fs, bw, snr_db, cfo_hz, rs, tail_chips):
    x = np.concatenate([x, np.zeros(int(tail_chips * fs / bw))])
    x = x * np.exp(2j * np.pi * (cfo_hz * np.arange(len(x)) / fs + rs.random()))
    noise = (rs.standard_normal(len(x)) + 1j * rs.standard_normal(len(x))) / np.sqrt(2)
    return x + noise * np.sqrt(10 ** (-snr_db / 10) * fs / bw)     # SNR in the channel bandwidth


@pytest.mark.parametrize("sf,bw,cr,li", MATRIX, ids=lambda v: str(v))
def test_round_trip_matrix(sf, bw, cr, li):
    """Every SF / BW / CR, block and long interleaving, LDRO automatic (on for SF11/125, SF12/125, SF12/62.5 ...),
    random length, CFO up to 3 % of BW, fractional start time, non-integer oversampling on half the cases,
    SNR 0 dB in the channel."""
    seed = sf * 1000 + int(bw / 1e3) * 10 + cr * 2 + li
    rnd, rs = random.Random(seed), np.random.default_rng(seed)
    N = 1 << sf
    fs = bw * (2.5 if (sf + cr) % 2 else 2.0)
    p = bytes(rnd.randrange(256) for _ in range(rnd.randrange(1, 40)))
    x = tx.frame_iq(p, sf, bw, fs, cr=cr, long_interleaving=li, sync_word=0x2B, preamble=rnd.choice((8, 16)),
                    t0_chips=-rnd.uniform(3, 6) * N)
    y = channel(x, fs, bw, 0.0, rnd.uniform(-0.03, 0.03) * bw, rs, 3 * N)
    got = rx.receive(y, fs, sf, bw)
    assert len(got) == 1
    fr = got[0]
    assert fr.ok and fr.payload == p
    assert fr.decoded.long_interleaving == li and fr.header.cr == cr
    assert fr.sync_ids == (16, 88 % N)


@pytest.mark.parametrize("sf", [7, 8, 9, 10])
def test_near_sensitivity(sf):
    """3 dB above the SX1276 datasheet's demodulator SNR limit (-7.5 dB at SF7, 2.5 dB lower per SF step)."""
    bw, fs = 125e3, 250e3
    snr = -7.5 - 2.5 * (sf - 7) + 3
    rnd, rs = random.Random(sf), np.random.default_rng(sf)
    for _ in range(5):
        p = bytes(rnd.randrange(256) for _ in range(16))
        x = tx.frame_iq(p, sf, bw, fs, t0_chips=-rnd.uniform(2, 5) * (1 << sf))
        fr = rx.receive(channel(x, fs, bw, snr, rnd.uniform(-0.02, 0.02) * bw, rs, 4 << sf), fs, sf, bw)
        assert fr and fr[0].ok and fr[0].payload == p


def test_several_frames_in_one_capture():
    sf, bw, fs = 9, 125e3, 300e3
    rs = np.random.default_rng(3)
    parts, want = [], []
    for i, (p, signed) in enumerate([(b"first", False), (b"second frame" * 3, True), (bytes(range(200)), False)]):
        parts.append(np.zeros(int(rs.uniform(2, 9) * 512 * fs / bw)))
        parts.append(tx.frame_iq(p, sf, bw, fs, cr=1 + i, sync_word=0x2B, signed_sync=signed))
        want.append(p)
    y = channel(np.concatenate(parts), fs, bw, 5.0, 2500.0, rs, 2048)
    got = rx.receive(y, fs, sf, bw)
    assert [f.payload for f in got if f.ok] == want
    assert got[1].sync_ids == (16, (-40) % 512)


@pytest.mark.parametrize("li_ldro", ["reduced", "full"])
def test_long_interleaving_with_ldro_both_readings(li_ldro):
    """The receiver tries both open readings of LI under LDRO and reports which one decoded."""
    sf, bw, fs = 12, 125e3, 250e3
    p = bytes(range(42))
    x = tx.frame_iq(p, sf, bw, fs, cr=4, long_interleaving=True, li_ldro=li_ldro, t0_chips=-3 * 4096)
    fr = rx.receive(channel(x, fs, bw, 0.0, 700.0, np.random.default_rng(1), 4 << sf), fs, sf, bw)
    assert fr[0].ok and fr[0].payload == p and fr[0].decoded.li_ldro == li_ldro


def test_one_sample_per_chip_input():
    sf, bw = 8, 125e3
    p = b"one sample per chip"
    x = tx.frame_iq(p, sf, bw, bw, cr=2, t0_chips=-700.3)
    fr = rx.receive(channel(x, bw, bw, 10.0, 300.0, np.random.default_rng(2), 1024), bw, sf, bw)
    assert fr[0].ok and fr[0].payload == p


@pytest.mark.parametrize("ppm", [-20, 20])
def test_clock_drift_follows_cfo(ppm):
    """One crystal drives carrier and chip clock: with ``carrier_hz`` the receiver steps windows by the drift
    the CFO implies (35 chips over this frame at 20 ppm)."""
    sf, bw, fs, fc = 12, 125e3, 250e3, 915e6
    e = ppm * 1e-6
    p = bytes(range(200))
    ids = model.encode(p, sf, 4, ldro=True)
    x = tx.synthesize(tx.frame_symbols(ids, sf), sf, bw * (1 + e), fs, t0_chips=-3 * 4096)
    y = channel(x, fs, bw, 5.0, e * fc, np.random.default_rng(4), 20000)
    assert not rx.receive(y, fs, sf, bw)[0].ok
    fr = rx.receive(y, fs, sf, bw, carrier_hz=fc)
    assert fr[0].ok and fr[0].payload == p


def test_implicit_header():
    sf, bw, fs = 8, 250e3, 500e3
    p = b"implicit"
    x = tx.frame_iq(p, sf, bw, fs, cr=3, implicit=True, t0_chips=-600)
    fr = rx.receive(channel(x, fs, bw, 5.0, 0.0, np.random.default_rng(5), 1024), fs, sf, bw,
                    implicit=(len(p), 3, True))
    assert fr[0].ok and fr[0].payload == p


def test_noise_only_finds_nothing():
    rs = np.random.default_rng(7)
    y = (rs.standard_normal(400000) + 1j * rs.standard_normal(400000))
    assert all(not f.ok for f in rx.receive(y, 250e3, 7, 125e3))


def test_resample_delay_and_shift():
    fs_in, fs_out = 1024e3, 500e3
    t = np.arange(20000) / fs_in
    x = np.exp(2j * np.pi * 30e3 * t)
    y = rx.resample(x, fs_in, fs_out, offset_s=3.3e-6, freq_shift_hz=10e3)
    m = np.arange(2000, 7000)
    want = np.exp(2j * np.pi * 20e3 * (m / fs_out + 3.3e-6))
    assert np.max(np.abs(y[m] - want)) < 1e-3
