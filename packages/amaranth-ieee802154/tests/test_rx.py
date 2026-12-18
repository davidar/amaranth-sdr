"""ZigbeeRx in the Amaranth simulator, checked event-for-event against model.rx_model (same sof/length/
rssi, every byte, eof/crc_ok/ack_req/seq) and against the transmitted bytes. Frames are kept short:
the simulator runs ~3.5k clocks/s and the strobe comes every 4 clocks (12 in the system)."""
import numpy as np
import pytest

from amaranth_ieee802154 import model as M
from amaranth_ieee802154.simutil import run_rx


def check(i, q, psdus, spacing=4):
    ev = M.rx_model(i, q)
    hv = run_rx(i, q, spacing=spacing)
    assert hv == ev
    good = [f[2] for f in M.frames_from_events(hv) if f[3]]
    assert good == list(psdus)
    return M.frames_from_events(hv)


def test_clean_frame_with_ack_request():
    rng = np.random.default_rng(10)
    psdu = M.make_psdu(rng, 8, ack_req=1, seq=0x5A)
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], cfo=120e3, ecn0_db=15, gap_before=300, gap_after=100)
    (fr,) = check(i, q, [psdu])
    assert fr[0] == 8 and fr[4] == 1 and fr[5] == 0x5A and fr[1] > 0


def test_worst_offsets_low_level():
    """-200 kHz, -80 ppm timing, -30 dBFS, Ec/N0 7 dB."""
    rng = np.random.default_rng(11)
    psdu = M.make_psdu(rng, 6, ack_req=0, seq=3)
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], cfo=-200e3, ppm=-80, dbfs=-30, ecn0_db=7,
                                gap_before=250, gap_after=100)
    check(i, q, [psdu])


def test_high_level_positive_offset():
    rng = np.random.default_rng(12)
    psdu = M.make_psdu(rng, 5, ack_req=1, seq=0xFF)
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], cfo=200e3, ppm=80, dbfs=-3, ecn0_db=9,
                                gap_before=250, gap_after=100)
    check(i, q, [psdu])


@pytest.mark.slow
def test_near_threshold_bit_exact():
    """Ec/N0 3 dB at 200 kHz: decoding may or may not succeed; the gateware must agree with the
    model exactly, symbol errors and all."""
    rng = np.random.default_rng(13)
    psdus = [M.make_psdu(rng, 6) for _ in range(2)]
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(p) for p in psdus], cfo=200e3, ecn0_db=3,
                                gap_before=250, gap_after=150)
    ev = M.rx_model(i, q)
    assert any(e[0] == "sof" for e in ev)
    assert run_rx(i, q) == ev


@pytest.mark.slow
def test_back_to_back_and_system_strobe_rate():
    """Two frames 20 us apart, strobe every 12 clocks as on the board."""
    rng = np.random.default_rng(14)
    psdus = [M.make_psdu(rng, 5, seq=1), M.make_psdu(rng, 5, seq=2)]
    i, q, _ = M.make_rx_samples(rng, [M.ppdu(p) for p in psdus], ecn0_db=12, gap_before=200,
                                gap_after=200)
    check(i, q, psdus, spacing=12)


@pytest.mark.slow
def test_noise_only():
    rng = np.random.default_rng(15)
    i, q = M.noise_only(rng, 12_000)
    ev = M.rx_model(i, q)
    assert run_rx(i, q) == ev
    assert not any(e[0] == "sof" for e in ev)


@pytest.mark.slow
def test_noise_with_forced_acquisitions_bit_exact():
    """Noise that does trigger acquisition (lower threshold region): pick a seed whose noise has
    symbol-0 hits, so the gateware's search -> sync -> abort -> resume path is compared too."""
    rng = np.random.default_rng(16)
    for _ in range(50):
        i, q = M.noise_only(rng, 6_000)
        trace = []
        M.rx_model(i, q, trace)
        if sum(t[1] == "acq" for t in trace) >= 1:
            break
    else:
        raise AssertionError("no acquisition found in noise")
    # append a real frame so the resume path must find it afterwards
    psdu = M.make_psdu(rng, 5)
    fi, fq, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], ecn0_db=12, gap_before=50, gap_after=100,
                                  dbfs=-14)
    i2 = np.concatenate([i, fi]); q2 = np.concatenate([q, fq])
    check(i2, q2, [psdu])
