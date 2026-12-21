"""Logarithmic RSSI encoding, shared by the receivers and their numpy models.

The code and the reason for it are in spec/LogEncode.md (literate Cryptol); `log_encode` is formally proved to
compute it (formal/, proofs logenc_w*), and `log_encode_np` is tested against it.
"""
from amaranth import *


def log_encode(v):
    """Amaranth expression (unsigned, 8 bits) for the encoding of the unsigned Value v."""
    w = len(v)
    assert w <= 24, w
    e = Const(0, 5)
    for i in range(w):                                   # priority to the highest set bit
        e = Mux(v[i], i, e)
    m = (v >> (e - 3).as_unsigned()[:5])[:3]
    return Mux(v < 16, v[:5], ((e - 2) << 3) + m)[:8]


def log_encode_np(v):
    v = int(v)
    if v < 16:
        return v
    e = v.bit_length() - 1
    return (e - 2) * 8 + ((v >> (e - 3)) & 7)
