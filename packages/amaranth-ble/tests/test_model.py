"""Golden-model tests: link-layer constants against the Bluetooth Core Specification, and the receiver algorithm in numpy."""
import numpy as np
import pytest

from amaranth_ble import model as M

# The link-layer constants are checked against the Bluetooth Core Specification v5.4, Vol 6 Part B: the CRC and
# whitening by transcribing the shift registers of 3.1.1 and 3.2 position by position (an implementation that shares
# nothing with model.py's integer form), the preamble and access address order by 2.1.1 and 2.1.2. The specification
# gives no sample packets for these, so the tests are structural; the on-air check is that the receiver built on
# them decodes commercial devices' advertising and data-channel packets with good CRCs (see the README).


def spec_crc_bits(pdu, crc_init):
    """Vol 6 Part B 3.1.1, position by position: 24 positions preset with CRCInit (position 0 = its LSB); each PDU
    bit (LSB of each byte first) XORed with position 23 is fed to position 0 and to the XORs in front of positions
    1, 3, 4, 6, 9 and 10 (x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1). The CRC goes out from position 23 to 0."""
    pos = [(crc_init >> k) & 1 for k in range(24)]
    for b in M.byte_bits(pdu):
        fb = b ^ pos[23]
        new = [fb] + pos[:23]
        for k in (1, 3, 4, 6, 9, 10):
            new[k] ^= fb
        pos = new
    return [pos[k] for k in range(23, -1, -1)]


def spec_whitening(n, channel_index):
    """Vol 6 Part B 3.2, position by position: 7 positions, position 0 = 1, positions 1..6 = channel index bits 5..0;
    each step outputs position 6, which also feeds position 0 and the XOR in front of position 4 (x^7 + x^4 + 1)."""
    pos = [1] + [(channel_index >> (5 - k)) & 1 for k in range(6)]
    out = []
    for _ in range(n):
        o = pos[6]
        out.append(o)
        pos = [o] + pos[:6]
        pos[4] ^= o
    return out


@pytest.mark.parametrize("crc_init", [0x555555, 0x000001, 0x800000, 0x9A3C5E, 0x123456, 0xFFFFFF])
def test_crc_against_the_spec_shift_register(crc_init):
    rng = np.random.default_rng(crc_init)
    for length in (0, 1, 6, 37, 255):
        pdu = M.make_pdu(rng, length)
        assert M.byte_bits(M.crc24_bytes(pdu, crc_init)) == spec_crc_bits(pdu, crc_init)


def test_crc_residue_is_zero():
    """Running the PDU and its CRC (as sent) through the same register leaves it at zero, for any CRCInit."""
    rng = np.random.default_rng(3)
    for crc_init in (0x555555, 0x9A3C5E):
        pdu = M.make_pdu(rng, 20)
        assert M.crc24_state(pdu + M.crc24_bytes(pdu, crc_init), crc_init) == 0


@pytest.mark.parametrize("ch", list(range(40)))
def test_whitening_against_the_spec_shift_register(ch):
    seq = M.whitening_bits(300, ch)
    assert seq == spec_whitening(300, ch)
    assert seq[127:254] == seq[:127]                                 # period 127 (x^7 + x^4 + 1 is primitive)
    assert all(seq[n + 7] == seq[n + 4] ^ seq[n] for n in range(290))
    assert seq[:3] == [(ch >> k) & 1 for k in range(3)]               # the first bits out are the index's LSBs


def test_preamble():
    # Vol 6 Part B 2.1.1: 0xAA (01010101 on air) when the AA's LSB is 0, else 0x55; 2.1.2: the AA goes LSB first.
    assert M.bits_bytes(M.preamble_bits(M.AA_ADV)) == b"\xaa"
    assert M.bits_bytes(M.preamble_bits(0x12345679)) == b"\x55"
    bits = M.frame_bits(b"\x00\x00", M.AA_ADV)
    assert M.bits_bytes(bits[:40]) == bytes.fromhex("aad6be898e")


def test_tx_model_matches_float_gfsk():
    rng = np.random.default_rng(0)
    bits = M.frame_bits(M.make_pdu(rng, 10))
    i, q = M.tx_model(bits)
    ref = M.gfsk(bits, 60)
    ph_err = np.angle((i + 1j * q) * np.conj(ref))
    assert np.max(np.abs(ph_err)) < 0.01                 # rad; 10-bit phase LUT + rounding
    env = np.abs(i + 1j * q)
    assert env.min() > 2040 and env.max() < 2055         # constant envelope at 12 bits


@pytest.mark.parametrize("cfo", [-150e3, -60e3, 0.0, 90e3, 150e3])
def test_model_clean_offsets(cfo):
    rng = np.random.default_rng(int(abs(cfo)) + 1)
    for length in (0, 6, 37, 255):
        pdu = M.make_pdu(rng, length)
        i, q = M.channel(M.gfsk(M.frame_bits(pdu), 60), rng, ebn0_db=30, cfo_hz=cfo, level_dbfs=-20)
        pk = M.rx_model(i, q)
        assert len(pk) == 1 and pk[0]["crc_ok"] and pk[0]["data"] == pdu


def test_model_snr_sweep(capsys):
    """Packet success vs Eb/N0 (2..39-byte PDUs, random offset within +-150 kHz, random level)."""
    rng = np.random.default_rng(42)
    res = {}
    for ebn0 in (10, 12, 14, 16):
        good, n = 0, 100
        for _ in range(n):
            pdu = M.make_pdu(rng, int(rng.integers(0, 38)))
            i, q = M.channel(M.gfsk(M.frame_bits(pdu), 60), rng, ebn0_db=ebn0,
                             cfo_hz=rng.uniform(-150e3, 150e3), level_dbfs=rng.uniform(-30, -3))
            good += any(p["crc_ok"] and p["data"] == pdu for p in M.rx_model(i, q))
        res[ebn0] = good / n
    with capsys.disabled():
        print("\nBLE rx model packet success vs Eb/N0:", res)
    assert res[16] >= 0.97
    assert res[14] >= 0.85


def test_model_false_triggers_on_noise(capsys):
    """0.1 s of filtered noise: count syncs (each costs receiver time) and CRC passes (must be none)."""
    rng = np.random.default_rng(7)
    syncs = crc = 0
    for _ in range(10):
        i, q = M.noise_only(rng, 40000, level_dbfs=-10)
        pk = M.rx_model(i, q)
        syncs += len(pk)
        crc += sum(p["crc_ok"] for p in pk)
    with capsys.disabled():
        print(f"\nBLE rx model on 0.1 s of noise: {syncs} syncs, {crc} CRC passes")
    assert crc == 0
    assert syncs <= 5
