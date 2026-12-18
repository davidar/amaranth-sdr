"""Logarithmic RSSI encoding, shared by the receivers and their numpy models.

A linear 16-bit RSSI reads zero for anything weaker than about -48 dBFS, which on hardware was most
frames with a good CRC. Instead the receivers report v for v < 16 and (e - 2) * 8 + m above, where e is
the index of the leading one of v and m the three bits below it: 8 steps per octave, continuous at 16,
at most 8 bits for a 24-bit input. For a power estimate one step is 0.376 dB, for a magnitude 0.753 dB.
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
