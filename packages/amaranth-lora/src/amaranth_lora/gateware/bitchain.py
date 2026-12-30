# SPDX-License-Identifier: MIT
"""Combinational pieces of the LoRa bit chain shared by the decoder and the encoder (spec section 4)."""

from amaranth import *

from .. import model

__all__ = ["gray", "inverse_gray", "crc_byte", "ham_encode", "ham_decode", "header_checksum", "CODEBOOK"]

CODEBOOK = {cr: [model.hamming_encode(n, cr) for n in range(16)] for cr in (1, 2, 3, 4)}


def gray(x):
    return x ^ (x >> 1)


def inverse_gray(v, width):
    """v ^ v>>1 ^ v>>2 ^ ... over ``width`` bits."""
    bits = [None] * width
    acc = C(0, 1)
    for i in reversed(range(width)):
        acc = acc ^ v[i]
        bits[i] = acc
    return Cat(*bits)


def crc_byte(crc, b):
    """CRC-16 0x1021 (MSB first) of one more byte: unrolled XOR network."""
    c = [crc[i] for i in range(16)]
    d = [b[i] for i in range(8)]
    for k in range(7, -1, -1):
        fb = c[15] ^ d[k]
        c = [fb] + c[:15]
        c[5] = c[5] ^ fb
        c[12] = c[12] ^ fb
    return Cat(*c)


def ham_encode(nib, cr):
    """Codeword (8-bit value, the low 4+cr bits used) of nibble ``nib`` at run-time ``cr`` (1..4)."""
    tabs = [Array(C(CODEBOOK[r][n], 8) for n in range(16)) for r in (1, 2, 3, 4)]
    return Mux(cr == 1, tabs[0][nib], Mux(cr == 2, tabs[1][nib], Mux(cr == 3, tabs[2][nib], tabs[3][nib])))


def _popcount(v, w):
    s = C(0, 4)
    for i in range(w):
        s = s + v[i]
    return s


def ham_decode(m, cw, cr):
    """Hard decision as model.hamming_decode: returns (nibble, errors) signals.

    4/5, 4/6: data bits as received, errors = parity mismatch; 4/7, 4/8: nearest codeword, lowest nibble on a
    tie, errors = distance."""
    nib = Signal(4)
    err = Signal(4)
    L = 4 + cr
    # data bits d_i = bit (L-1-i)
    d = Signal(4)
    with m.Switch(cr):
        for r in (1, 2, 3, 4):
            with m.Case(r):
                m.d.comb += d.eq(Cat(cw[r + 3], cw[r + 2], cw[r + 1], cw[r]))
    plain_err = Signal()
    m.d.comb += plain_err.eq(ham_encode(d, cr) != (cw & Mux(cr == 1, 0x1F, 0x3F)))
    best = {}
    for r in (3, 4):
        bn, bd = C(0, 4), C(15, 4)
        for n in range(16):
            dist = Signal(4, name=f"hdist{r}_{n}")
            m.d.comb += dist.eq(_popcount(C(CODEBOOK[r][n], 8) ^ cw, 4 + r))
            take = dist < bd
            nbn, nbd = Signal(4, name=f"hbn{r}_{n}"), Signal(4, name=f"hbd{r}_{n}")
            m.d.comb += [nbn.eq(Mux(take, n, bn)), nbd.eq(Mux(take, dist, bd))]
            bn, bd = nbn, nbd
        bns, bds = bn, bd
        best[r] = (bns, bds)
    with m.If(cr <= 2):
        m.d.comb += [nib.eq(d), err.eq(plain_err)]
    with m.Elif(cr == 3):
        m.d.comb += [nib.eq(best[3][0]), err.eq(best[3][1])]
    with m.Else():
        m.d.comb += [nib.eq(best[4][0]), err.eq(best[4][1])]
    return nib, err


def header_checksum(h0, h1, h2):
    """(c4, c3..c0) of spec 4.3."""
    c4 = h0[3] ^ h0[2] ^ h0[1] ^ h0[0]
    c3 = h0[3] ^ h1[3] ^ h1[2] ^ h1[1] ^ h2[0]
    c2 = h0[2] ^ h1[3] ^ h1[0] ^ h2[3] ^ h2[1]
    c1 = h0[1] ^ h1[2] ^ h1[0] ^ h2[2] ^ h2[1] ^ h2[0]
    c0 = h0[0] ^ h1[1] ^ h2[3] ^ h2[2] ^ h2[1] ^ h2[0]
    return c4, Cat(c0, c1, c2, c3)
