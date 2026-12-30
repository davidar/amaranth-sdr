# SPDX-License-Identifier: MIT
"""Bit chain: tables and worked examples of the specification, and bit-level round trips."""

import random

import pytest

from amaranth_lora import model as m


def b(s):
    return [int(x, 2) for x in s.split()]


def test_whitening_sequence():
    w = m.whitening_sequence(256)
    assert " ".join("%02x" % v for v in w[:32]) == (
        "ff fe fc f8 f0 e1 c2 85 0b 17 2f 5e bc 78 f1 e3 c6 8d 1a 34 68 d0 a0 40 80 01 02 04 08 11 23 47")
    assert w[248:255] == [0x09, 0x13, 0x27, 0x4F, 0x9F, 0x3F, 0x7F]
    assert w[255] == w[0]
    assert len(set(w[:255])) == 255


def test_crc():
    assert m.crc16(b"123456789") == 0x31C3
    assert m.payload_crc(b"Hi") == 0x4869
    assert m.payload_crc(b"\x5a") == 0x5A
    p = bytes(range(40))
    assert m.payload_crc(p) == m.crc16(p[:-2]) ^ (p[-2] << 8) ^ p[-1]


@pytest.mark.parametrize("length,crf,crc,want", [
    (2, 1, True, [0, 2, 3, 0, 5]),
    (42, 1, True, [2, 10, 3, 1, 11]),
    (46, 1, True, [2, 14, 3, 1, 1]),
    (1, 4, True, [0, 1, 9, 0, 8]),
    (255, 4, False, [15, 15, 8, 0, 3]),
    (2, 4, True, [0, 2, 9, 0, 7]),
])
def test_header_examples(length, crf, crc, want):
    assert m.header_nibbles(length, crf, crc) == want
    h = m.header_check(want)
    assert h.valid and (h.length, h.cr_field, h.crc) == (length, crf, crc)


def test_header_checksum_rejects_every_single_bit_flip():
    for length in (1, 42, 200, 255):
        for crf in range(1, 8):
            for crc in (0, 1):
                nib = m.header_nibbles(length, crf, crc)
                for i in range(5):
                    for bit in range(4 if i != 3 else 1):
                        bad = list(nib)
                        bad[i] ^= 1 << bit
                        assert not m.header_check(bad).checksum_ok


CODEBOOK = """
0 00000 000000 0000000 00000000
1 10001 100010 1000101 10001011
2 01001 010011 0100111 01001110
3 11000 110001 1100010 11000101
4 00101 001011 0010110 00101101
5 10100 101001 1010011 10100110
6 01100 011000 0110001 01100011
7 11101 111010 1110100 11101000
8 00011 000101 0001011 00010111
9 10010 100111 1001110 10011100
10 01010 010110 0101100 01011001
11 11011 110100 1101001 11010010
12 00110 001110 0011101 00111010
13 10111 101100 1011000 10110001
14 01111 011101 0111010 01110100
15 11110 111111 1111111 11111111
"""


def test_codebook():
    for line in CODEBOOK.strip().splitlines():
        n, *cws = line.split()
        for cr, cw in zip((1, 2, 3, 4), cws):
            assert m.hamming_encode(int(n), cr) == int(cw, 2)
            assert m.hamming_decode(int(cw, 2), cr) == (int(n), 0)


@pytest.mark.parametrize("cr", [3, 4])
def test_hamming_corrects_one_error(cr):
    for n in range(16):
        cw = m.hamming_encode(n, cr)
        for bit in range(4 + cr):
            d, e = m.hamming_decode(cw ^ (1 << bit), cr)
            assert d == n and e == 1


def test_hamming_48_flags_two_errors():
    for n in range(16):
        cw = m.hamming_encode(n, 4)
        for b1 in range(8):
            for b2 in range(b1 + 1, 8):
                assert m.hamming_decode(cw ^ (1 << b1) ^ (1 << b2), 4)[1] == 2


@pytest.mark.parametrize("cr", [1, 2])
def test_hamming_detects_one_error(cr):
    for n in range(16):
        cw = m.hamming_encode(n, cr)
        for bit in range(4 + cr):
            assert m.hamming_decode(cw ^ (1 << bit), cr)[1] == 1


def test_gray():
    assert [m.inverse_gray(i) for i in range(16)] == [0, 1, 3, 2, 7, 6, 4, 5, 15, 14, 12, 13, 8, 9, 11, 10]
    for x in range(4096):
        assert m.gray(m.inverse_gray(x)) == x


def test_reduced_rate_example():
    vals = [4 * x + 2 * (bin(x).count("1") & 1) for x in range(8)]
    assert vals == [0, 6, 10, 12, 18, 20, 24, 30]
    assert [m.inverse_gray(v) for v in vals] == [0, 4, 12, 8, 28, 24, 16, 20]
    for x in range(8):
        assert m.inverse_gray(vals[x]) == 4 * m.inverse_gray(x)


@pytest.mark.parametrize("sf", range(7, 13))
def test_reduced_rate_tolerates_one_bin(sf):
    N = 1 << sf
    for x in range(N >> 2):
        k = m.to_chirp_id(x, sf, True)
        assert k % 4 == 1
        for e in (-1, 0, 1):
            assert m.from_chirp_id((k + e) % N, sf, True) == x


@pytest.mark.parametrize("sf_app,cr", [(5, 4), (7, 1), (10, 3), (12, 2), (6, 4)])
def test_interleaver_inverse(sf_app, cr):
    rnd = random.Random(sf_app * 10 + cr)
    for _ in range(50):
        cws = [rnd.randrange(1 << (4 + cr)) for _ in range(sf_app)]
        assert m.deinterleave(m.interleave(cws, sf_app, cr), sf_app, cr) == cws


def test_worked_example_6_1():
    """SF 7, CR 4/5, CRC on, explicit, payload "Hi": every intermediate step."""
    sf = 7
    assert [0x48 ^ 0xFF, 0x69 ^ 0xFE] == [0xB7, 0x97]
    head = m.header_nibbles(2, 1, True)
    assert head == [0, 2, 3, 0, 5]
    cws0 = [m.hamming_encode(n, 4) for n in head]
    assert cws0 == b("00000000 01001110 11000101 00000000 10100110")
    vals0 = m.interleave(cws0, 5, 4)
    red = [4 * x + 2 * (bin(x).count("1") & 1) for x in vals0]
    assert red == b("1010000 0001100 0010010 0000000 0010010 1011010 0100100 0000110")
    assert [m.inverse_gray(v) for v in red] == [96, 8, 28, 0, 28, 108, 56, 4]
    blk1 = [7, 11, 7, 9, 9, 6, 8]
    cws1 = [m.hamming_encode(n, 1) for n in blk1]
    assert cws1 == b("11101 11011 11101 10010 10010 01100 00011")
    v1 = m.interleave(cws1, 7, 1)
    assert v1 == b("0011111 1010011 0101001 0101011 0111100")
    assert [m.inverse_gray(v) for v in v1] == [21, 98, 49, 50, 40]
    cws2 = [m.hamming_encode(n, 1) for n in [4, 0, 0, 0, 0, 0, 0]]
    assert cws2 == b("00101 00000 00000 00000 00000 00000 00000")
    assert m.interleave(cws2, 7, 1) == b("0000000 0000000 0100000 0000000 0001000")
    ids = m.encode(b"Hi", sf, 1)
    assert ids == [97, 9, 29, 1, 29, 109, 57, 5, 22, 99, 50, 51, 41, 1, 1, 64, 1, 16]
    d = m.decode(ids, sf)
    assert d.ok and d.payload == b"Hi" and d.crc_rx == 0x4869


def test_worked_example_6_2():
    """SF 8, CR 4/8, CRC on, LDRO forced on, payload "Hi"."""
    ids = m.encode(b"Hi", 8, 4, ldro=True)
    assert ids == [157, 69, 33, 253, 73, 33, 13, 1, 41, 197, 225, 217, 189, 69, 133, 65, 1, 1, 125, 1, 29, 13, 1,
                   253]
    assert all(k % 4 == 1 for k in ids)
    nib = m.header_nibbles(2, 4, True) + [7]
    assert [m.hamming_encode(n, 4) for n in nib] == b("00000000 01001110 10011100 00000000 11101000 11101000")
    d = m.decode(ids, 8, ldro=True)
    assert d.ok and d.payload == b"Hi"


def test_worked_example_6_3():
    """SF 11, CR field 5 (long interleaving 4/5), CRC on, payload "Hi"."""
    ids = m.encode(b"Hi", 11, 1, long_interleaving=True)
    assert ids == [1309, 373, 193, 1853, 433, 193, 133, 1, 962, 270]
    d = m.decode(ids, 11)
    assert d.ok and d.long_interleaving and d.payload == b"Hi"


def test_symbol_counts():
    # SX1276 4.1.1.7 formula vs the nibble form
    for sf in range(7, 13):
        for cr in range(1, 5):
            for crc in (0, 1):
                for de in (0, 1):
                    for ih in (0, 1):
                        for pl in (1, 2, 13, 42, 100, 255):
                            num = 8 * pl - 4 * sf + 28 + 16 * crc - 20 * ih
                            want = 8 + max(-(-num // (4 * (sf - 2 * de))) * (cr + 4), 0)
                            assert m.n_payload_symbols(sf, pl, cr, crc, de, ih) == want
    assert m.n_payload_symbols(11, 42, 1) == 48
    assert m.n_payload_symbols(11, 42, 1, long_interleaving=True) == 47
    assert m.n_payload_symbols(11, 44, 1, long_interleaving=True) == 48
    assert m.n_payload_symbols(11, 46, 1) == 53
    # spec table 5.3 (42 bytes, LDRO on)
    table = {(11, 1): (55, 47, 58), (11, 2): (64, 54, 68), (11, 4): (83, 70, 88),
             (12, 1): (50, 43, 53), (12, 2): (58, 50, 62), (12, 4): (75, 64, 80)}
    for (sf, cr), (red, full, blk) in table.items():
        assert m.n_payload_symbols(sf, 42, cr, ldro=True, long_interleaving=True, li_ldro="reduced") == red
        assert m.n_payload_symbols(sf, 42, cr, ldro=True, long_interleaving=True, li_ldro="full") == full
        assert m.n_payload_symbols(sf, 42, cr, ldro=True) == blk


CASES = [(sf, cr, ldro, li) for sf in range(7, 13) for cr in (1, 2, 3, 4) for ldro in (False, True)
         for li in (False, True) if not (li and cr == 3)]


@pytest.mark.parametrize("sf,cr,ldro,li", CASES)
def test_bit_round_trip(sf, cr, ldro, li):
    rnd = random.Random(sf * 1000 + cr * 10 + ldro * 2 + li)
    for length in (1, 2, 3, 17, 64, 255):
        for crc in (True, False):
            p = bytes(rnd.randrange(256) for _ in range(length))
            for lil in (("reduced", "full") if (li and ldro) else ("reduced",)):
                ids = m.encode(p, sf, cr, crc, ldro, long_interleaving=li, li_ldro=lil)
                # without a CRC only the configured reading can be used; with one, "both" finds it
                d = m.decode(ids, sf, ldro, li_ldro="both" if crc else lil)
                assert d.ok and d.payload == p and d.header.cr == cr and d.long_interleaving == li
                if crc:
                    assert d.crc_ok
            # implicit header
            ids = m.encode(p, sf, cr, crc, ldro, implicit=True)
            d = m.decode(ids, sf, ldro, implicit=(length, cr, crc))
            assert d.ok and d.payload == p


@pytest.mark.parametrize("sf,cr", [(7, 3), (7, 4), (10, 4), (12, 3)])
def test_decode_corrects_single_symbol_error(sf, cr):
    """One wrong chirp id corrupts at most one bit per codeword of its block: 4/7 and 4/8 recover."""
    rnd = random.Random(sf + cr)
    N = 1 << sf
    p = bytes(rnd.randrange(256) for _ in range(30))
    ids = m.encode(p, sf, cr)
    for pos in range(8, len(ids)):
        bad = list(ids)
        bad[pos] = (bad[pos] + rnd.randrange(1, N)) % N
        d = m.decode(bad, sf)
        assert d.ok and d.payload == p


def test_crc_failure_is_reported():
    ids = m.encode(b"hello world", 7, 1)
    ids[10] = (ids[10] + 5) % 128
    d = m.decode(ids, 7)
    assert not d.ok and d.reason == "crc"
