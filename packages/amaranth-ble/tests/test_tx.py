"""BleTx in the Amaranth simulator against the bit-exact model and the standard's framing."""
import numpy as np
import pytest

from amaranth_ble import model as M
from amaranth_ble.simutil import run_tx


@pytest.mark.parametrize("length,aa,ch,ci,gap", [
    (0, M.AA_ADV, 37, 0x555555, 0),
    (9, M.AA_ADV, 39, 0x555555, 300),       # slow producer: a byte every ~2.6 us
    (5, 0x50654E5D, 12, 0x6B3C1A, 0),       # data channel, preamble 0x55
])
def test_tx_bit_exact(length, aa, ch, ci, gap):
    rng = np.random.default_rng(length)
    pdu = M.make_pdu(rng, length)
    i, q, dt = run_tx(pdu, aa=aa, channel_index=ch, crc_init=ci, gap=gap)
    bits = M.frame_bits(pdu, aa, ch, ci)
    mi, mq = M.tx_model(bits)
    assert len(i) == 60 * len(bits)
    assert np.array_equal(i, mi) and np.array_equal(q, mq)
    assert set(dt.tolist()) == {2}                       # 60 MS/s: one sample every second clock


def test_tx_demodulates_to_frame_bits():
    """Independent of tx_model: the phase advance over each symbol gives back the air bits."""
    rng = np.random.default_rng(3)
    pdu = M.make_pdu(rng, 6)
    i, q, _ = run_tx(pdu)
    ph = np.unwrap(np.angle(i + 1j * q))
    sym = ph[59::60]
    bits = (np.diff(np.concatenate([[0.0], sym])) > 0).astype(int).tolist()
    assert bits == M.frame_bits(pdu)
    env = np.abs(i + 1j * q)
    assert env.min() > 2040 and env.max() < 2055

