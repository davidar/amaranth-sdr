"""The standard's constants, checked against the standard's own tables and worked examples (copied here as literals
so the test runs offline):

- IEEE Std 802.15.4-2020, O-QPSK PHY (clause 12), the symbol-to-chip mapping for the 2450 MHz band (12.2.5,
  Table 12-1): 16 data symbols (b0..b3, b0 first) to 32 chips c0..c31 (c0 first). The same table is in every
  edition since 2003.
- CRC-16/KERMIT catalogue check value: crc("123456789") = 0x2189 (the FCS is this CRC: reflected 0x1021, init 0).
- 802.15.4's worked FCS example (ACK frame, MHR bits b0..b23 = 0100 0000 0000 0000 0101 0110,
  FCS r0..r15 = 0010 0111 1001 1110), i.e. bytes 02 00 6A -> FCS E4 79.

The receiver's MSK-domain patterns (model.FPAT) are checked against the modulated waveform itself.
"""
import numpy as np

from amaranth_ieee802154 import model as M

# IEEE 802.15.4 symbol-to-chip mapping, 2450 MHz O-QPSK: data symbol (decimal) -> chips c0..c31
STANDARD_CHIPS = [
    "11011001110000110101001000101110",   #  0  b0..b3 = 0000
    "11101101100111000011010100100010",   #  1  b0..b3 = 1000
    "00101110110110011100001101010010",   #  2  b0..b3 = 0100
    "00100010111011011001110000110101",   #  3  b0..b3 = 1100
    "01010010001011101101100111000011",   #  4  b0..b3 = 0010
    "00110101001000101110110110011100",   #  5  b0..b3 = 1010
    "11000011010100100010111011011001",   #  6  b0..b3 = 0110
    "10011100001101010010001011101101",   #  7  b0..b3 = 1110
    "10001100100101100000011101111011",   #  8  b0..b3 = 0001
    "10111000110010010110000001110111",   #  9  b0..b3 = 1001
    "01111011100011001001011000000111",   # 10  b0..b3 = 0101
    "01110111101110001100100101100000",   # 11  b0..b3 = 1101
    "00000111011110111000110010010110",   # 12  b0..b3 = 0011
    "01100000011101111011100011001001",   # 13  b0..b3 = 1011
    "10010110000001110111101110001100",   # 14  b0..b3 = 0111
    "11001001011000000111011110111000",   # 15  b0..b3 = 1111
]


def test_symbol0_and_structure():
    assert "".join(map(str, M.CHIPS[0])) == "11011001110000110101001000101110"
    assert "".join(map(str, M.CHIPS[1])) == "11101101100111000011010100100010"
    assert "".join(map(str, M.CHIPS[8])) == "10001100100101100000011101111011"


def test_chip_table_vs_standard():
    for s in range(16):
        assert "".join(map(str, M.CHIPS[s])) == STANDARD_CHIPS[s], s
    # the table's structure: symbols 1-7 are symbol 0 rotated right by 4 chips each; 8-15 invert the odd chips of 0-7
    for s in range(1, 8):
        assert STANDARD_CHIPS[s] == STANDARD_CHIPS[s - 1][-4:] + STANDARD_CHIPS[s - 1][:-4], s
    for s in range(8):
        inv = "".join(c if k % 2 == 0 else "10"[int(c)] for k, c in enumerate(STANDARD_CHIPS[s]))
        assert STANDARD_CHIPS[s + 8] == inv, s


def test_msk_patterns_vs_waveform():
    """The receiver's frequency-sign patterns are what the modulated waveform actually produces."""
    data = bytes([0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE])
    chips = M.bytes_to_chips(data)
    t = np.arange(len(chips) * 5 + 10) / 10e6
    x = M.oqpsk_baseband(chips, t)
    b = M.rx_bits(np.round(x.real * 10000), np.round(x.imag * 10000))
    for k, s in enumerate(M.bytes_to_symbols(data)):
        n = 160 * (k + 1)              # interval 31 of symbol k ends at chip time 32(k+1)
        got = sum(int(b[n - 5 * (31 - j)]) << j for j in range(32))
        assert (got ^ M.FPAT[s]) & M.MASK == 0, (k, s)


def test_crc():
    assert M.crc16(b"123456789") == 0x2189
    assert M.with_fcs(bytes([0x02, 0x00, 0x6A]))[-2:] == bytes([0xE4, 0x79])
    rng = np.random.default_rng(0)
    for n in (5, 20, 127):
        assert M.crc16(M.make_psdu(rng, n)) == 0


def test_bit_order():
    # low nibble first: SFD 0xA7 -> symbols 7, A
    assert M.bytes_to_symbols(bytes([0xA7])) == [7, 0xA]
    assert len(M.bytes_to_chips(M.ppdu(bytes(5)))) == (6 + 5) * 64
