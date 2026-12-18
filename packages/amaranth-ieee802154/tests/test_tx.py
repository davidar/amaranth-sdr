"""ZigbeeTx: bit-exact against model.tx_golden, gen_crc, back-pressure, and a loopback through the
receiver (model and gateware)."""
import numpy as np
import pytest

from amaranth_ieee802154 import model as M
from amaranth_ieee802154.simutil import run_rx, run_tx


def test_bit_exact_caller_fcs():
    rng = np.random.default_rng(20)
    psdu = M.make_psdu(rng, 5)
    oi, oq, st = run_tx(bytes([len(psdu)]) + psdu)
    gi, gq = M.tx_golden(M.ppdu(psdu))
    assert np.array_equal(oi, gi) and np.array_equal(oq, gq)
    assert st["consumed"] == 1 + len(psdu)
    assert st["busy_cycles"] >= 2 * len(gi)


def test_gen_crc_and_backpressure():
    rng = np.random.default_rng(21)
    psdu = M.make_psdu(rng, 7)
    oi, oq, _ = run_tx(bytes([len(psdu)]) + psdu[:-2], gen_crc=1, gap_valid=500)
    gi, gq = M.tx_golden(M.ppdu(psdu))
    assert np.array_equal(oi, gi) and np.array_equal(oq, gq)


def test_envelope_and_spectrum():
    gi, gq = M.tx_golden(M.ppdu(bytes(range(20))))
    mag = np.hypot(gi, gq)[30:-30]                    # constant envelope inside the frame
    assert mag.min() > 2040 and mag.max() < 2052
    assert np.abs(gi).max() <= 2047 and np.abs(gq).max() <= 2047


@pytest.mark.slow
def test_loopback_through_receiver():
    rng = np.random.default_rng(22)
    psdu = M.make_psdu(rng, 6, ack_req=1, seq=9)
    oi, oq, _ = run_tx(bytes([len(psdu)]) + psdu[:-2], gen_crc=1)
    x = M.tx_to_rx_rate(np.array(oi), np.array(oq))
    x = np.concatenate([np.zeros(200), x, np.zeros(100)])
    n = np.arange(len(x))
    x = x * np.exp(1j * (2 * np.pi * 150e3 * n / 10e6 + 1.0))
    x = x + 0.05 * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    i = np.round(x.real * 8000).astype(int)
    q = np.round(x.imag * 8000).astype(int)
    ev = M.rx_model(i, q)
    assert run_rx(i, q) == ev
    fr = M.frames_from_events(ev)
    assert len(fr) == 1 and fr[0][2] == psdu and fr[0][3] == 1 and fr[0][4] == 1 and fr[0][5] == 9
