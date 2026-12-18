"""Receiver algorithm at numpy speed (model.rx_model is bit-exact with the gateware: test_rx.py)."""
import numpy as np
import pytest

from amaranth_ieee802154 import model as M
from amaranth_ieee802154.sweep import per


def decoded(i, q):
    return M.frames_from_events(M.rx_model(i, q))


def test_clean_frames_all_lengths():
    rng = np.random.default_rng(1)
    for length in (5, 6, 20, 64, 127):
        psdu = M.make_psdu(rng, length, ack_req=length & 1, seq=length)
        i, q, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], cfo=rng.uniform(-200e3, 200e3))
        fr = decoded(i, q)
        assert len(fr) == 1
        ln, rssi, data, ok, ar, seq = fr[0]
        assert (ln, data, ok, ar, seq) == (length, psdu, 1, length & 1, length)


def test_back_to_back_frames():
    rng = np.random.default_rng(2)
    psdus = [M.make_psdu(rng, n) for n in (10, 5, 30)]
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(p) for p in psdus], gap_after=200, ecn0_db=10)
    assert [f[2] for f in decoded(i, q) if f[3]] == psdus


def test_bad_crc_flagged():
    rng = np.random.default_rng(3)
    psdu = bytearray(M.make_psdu(rng, 12))
    psdu[4] ^= 0x10
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(bytes(psdu))])
    fr = decoded(i, q)
    assert len(fr) == 1 and fr[0][2] == bytes(psdu) and fr[0][3] == 0


@pytest.mark.parametrize("dbfs", [-30, -3])
def test_level_range(dbfs):
    rng = np.random.default_rng(4)
    assert per(rng, 6, 200e3, 20, dbfs=dbfs) == 0


def test_rssi_tracks_level():
    rng = np.random.default_rng(5)
    r = []
    for dbfs in (-30, -20, -10):
        psdu = M.make_psdu(rng, 5)
        i, q, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], dbfs=dbfs, ecn0_db=20)
        r.append(decoded(i, q)[0][1])
    assert r[0] < r[1] < r[2]
    assert 23 < r[2] - r[1] < 30 and 21 < r[1] - r[0] < 32       # ~10 dB steps: 26.6 units at 0.376 dB per unit


def test_sensitivity_and_offsets():
    """Ec/N0 = 5 dB, worst-case +-200 kHz and +-80 ppm timing: >= 95 % of 20-byte frames."""
    rng = np.random.default_rng(6)
    assert per(rng, 5, 200e3, 60, ppm=80) <= 0.05
    assert per(rng, 4, 0, 60) <= 0.05


def test_long_frame_clock_drift():
    rng = np.random.default_rng(7)
    assert per(rng, 8, 200e3, 10, length=127, ppm=80) == 0


def test_noise_only_no_false_frames():
    rng = np.random.default_rng(8)
    i, q = M.noise_only(rng, 5_000_000)
    ev = M.rx_model(i, q)
    assert not any(e[0] == "sof" for e in ev)


def test_silence_and_cw_no_frames():
    n = 50_000
    assert M.rx_model(np.zeros(n, int), np.zeros(n, int)) == []
    t = np.arange(n)
    for f in (0.0, 100e3, -1e6):
        x = 8000 * np.exp(2j * np.pi * f * t / 10e6)
        assert M.rx_model(np.round(x.real), np.round(x.imag)) == []
