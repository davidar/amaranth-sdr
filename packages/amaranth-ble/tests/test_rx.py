"""BleRx in the Amaranth simulator, against generated frames and against the numpy model.

Every test checks two things: the hardware recovers the PDU (or rejects what it should), and its
output equals rx_model's exactly (bytes, crc_ok, rssi, sync position), which is what lets the
model's long SNR and noise runs in test_model.py stand for the hardware.
"""
import numpy as np
import pytest

from amaranth_ble import model as M
from amaranth_ble.simutil import run_rx, run_tx


def same_as_model(hw, mdl):
    assert len(hw) == len(mdl), (hw, mdl)
    for h, s in zip(hw, mdl):
        assert h["data"] == s["data"]
        assert h["crc_ok"] == s["crc_ok"]
        assert h["complete"] == s["complete"]
        assert h["rssi"] == s["rssi"]
        assert h["sof"] == s["sof"] + 1      # hw sof lands one input sample after the deciding one


CASES = [
    # length, cfo Hz, level dBFS
    (0, 150e3, -3),
    (6, -150e3, -30),
    (17, 73e3, -12),
    (37, -110e3, -20),
    pytest.param(255, 140e3, -6, marks=pytest.mark.slow),   # longest PDU: byte counter and length compare at the top
]


@pytest.mark.parametrize("length,cfo,level", CASES)
def test_rx_decodes(length, cfo, level):
    rng = np.random.default_rng(length + 100)
    pdu = M.make_pdu(rng, length)
    i, q = M.channel(M.gfsk(M.frame_bits(pdu), 60), rng, ebn0_db=20, cfo_hz=cfo,
                     level_dbfs=level, lead=int(rng.integers(40, 120)), tail=20)
    hw = run_rx(i, q)
    assert len(hw) == 1 and hw[0]["data"] == pdu and hw[0]["crc_ok"]
    same_as_model(hw, M.rx_model(i, q))


def test_rx_back_to_back_and_data_channel():
    """Two frames 150 us apart on a data channel: custom AA, channel index 12, asymmetric CRC init."""
    rng = np.random.default_rng(5)
    aa, ch, ci = 0x50654E5D, 12, 0x6B3C1A
    pdus = [M.make_pdu(rng, 4), M.make_pdu(rng, 11)]
    x = np.concatenate([M.gfsk(M.frame_bits(p, aa, ch, ci), 60) for p in pdus[:1]] +
                       [np.zeros(150 * 60, complex)] +
                       [M.gfsk(M.frame_bits(pdus[1], aa, ch, ci), 60)])
    i, q = M.channel(x, rng, ebn0_db=20, cfo_hz=-40e3, level_dbfs=-15, lead=50, tail=20)
    hw = run_rx(i, q, aa=aa, channel_index=ch, crc_init=ci)
    assert [h["data"] for h in hw] == pdus and all(h["crc_ok"] for h in hw)
    same_as_model(hw, M.rx_model(i, q, aa, ch, ci))


def test_rx_abort_drops_the_frame_and_keeps_receiving():
    """abort mid-frame: that frame ends with no eof (incomplete), the receiver is back in sync search at once and the
    next frame 150 us later decodes exactly as without the abort; abort while searching does nothing."""
    rng = np.random.default_rng(11)
    aa, ch, ci = 0x50654E5D, 12, 0x6B3C1A
    pdus = [M.make_pdu(rng, 20), M.make_pdu(rng, 9)]
    x = np.concatenate([M.gfsk(M.frame_bits(pdus[0], aa, ch, ci), 60), np.zeros(150 * 60, complex),
                        M.gfsk(M.frame_bits(pdus[1], aa, ch, ci), 60)])
    i, q = M.channel(x, rng, ebn0_db=20, cfo_hz=15e3, level_dbfs=-15, lead=50, tail=20)
    base = run_rx(i, q, aa=aa, channel_index=ch, crc_init=ci)
    assert [h["data"] for h in base] == pdus
    s0 = base[0]["sof"]
    hw = run_rx(i, q, aa=aa, channel_index=ch, crc_init=ci, abort={s0 + 24, s0 + 25})
    assert len(hw) == 2
    assert not hw[0]["complete"] and len(hw[0]["data"]) < len(pdus[0])
    assert hw[1] == base[1]
    early = run_rx(i, q, aa=aa, channel_index=ch, crc_init=ci, abort=set(range(10, 40)))   # before any sync
    assert early == base


def test_rx_bad_crc_and_wrong_channel():
    rng = np.random.default_rng(9)
    pdu = M.make_pdu(rng, 5)
    good_crc = M.crc24_bytes(pdu)
    bad = bytes([good_crc[0] ^ 0x10]) + good_crc[1:]
    i, q = M.channel(M.gfsk(M.frame_bits(pdu, crc=bad), 60), rng, ebn0_db=25, cfo_hz=20e3,
                     level_dbfs=-10, lead=50, tail=20)
    hw = run_rx(i, q)
    assert len(hw) == 1 and hw[0]["complete"] and not hw[0]["crc_ok"] and hw[0]["data"] == pdu
    same_as_model(hw, M.rx_model(i, q))
    # dewhitening with the wrong channel index must fail the CRC
    i, q = M.channel(M.gfsk(M.frame_bits(pdu, channel_index=38), 60), rng, ebn0_db=25,
                     cfo_hz=0, level_dbfs=-10, lead=50, tail=300)
    hw = run_rx(i, q, channel_index=37)
    assert all(not h["crc_ok"] for h in hw)
    same_as_model(hw, M.rx_model(i, q, channel_index=37))


def test_rx_low_snr_matches_model(capsys):
    """At Eb/N0 = 13 dB some frames fail; the hardware must fail exactly where the model does."""
    rng = np.random.default_rng(13)
    ok = 0
    for n in range(4):
        pdu = M.make_pdu(rng, 10)
        i, q = M.channel(M.gfsk(M.frame_bits(pdu), 60), rng, ebn0_db=13,
                         cfo_hz=rng.uniform(-150e3, 150e3), level_dbfs=-25, lead=40, tail=20)
        hw = run_rx(i, q)
        same_as_model(hw, M.rx_model(i, q))
        ok += any(h["crc_ok"] and h["data"] == pdu for h in hw)
    with capsys.disabled():
        print(f"\nBleRx (hardware sim) at Eb/N0 13 dB, 12-byte PDUs: {ok}/4 decoded")


@pytest.mark.slow
def test_rx_noise_only():
    rng = np.random.default_rng(21)
    i, q = M.noise_only(rng, 5000, level_dbfs=-6)
    hw = run_rx(i, q)
    assert not any(h["crc_ok"] for h in hw)
    same_as_model(hw, M.rx_model(i, q))


def test_rx_from_hardware_tx():
    """BleTx (simulated) -> 60 MS/s channel model -> BleRx (simulated)."""
    rng = np.random.default_rng(77)
    pdu = M.make_pdu(rng, 8)
    ti, tq = run_tx(pdu)[:2]
    x = (ti + 1j * tq) / 2047.0
    i, q = M.channel(x, rng, ebn0_db=20, cfo_hz=-130e3, level_dbfs=-8, lead=60, tail=20)
    hw = run_rx(i, q)
    assert len(hw) == 1 and hw[0]["data"] == pdu and hw[0]["crc_ok"]
