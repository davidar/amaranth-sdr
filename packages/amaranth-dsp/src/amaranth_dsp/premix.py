"""Pre-mixer for the polyphase channelisers: one complex multiply at 60 MS/s by an exact whole-MHz oscillator.

With the LO at 2429 MHz every 802.15.4 and BLE channel sits on an odd-MHz-ish grid that the filter banks
cannot use directly; shifting the whole window down by 1 MHz puts 802.15.4 channel ch at 5*(ch-11) - 25 MHz
(bins of 5 MHz) and BLE RF channel n (2402 + 2n MHz) at 2n - 28 MHz (bins of 2 MHz).

The arithmetic is the first three stages of `Ddc` (amaranth_dsp.ddc) unchanged: the same 60-entry 12-bit
table, the same conjugate mixer (i + jq)(c - js), the same 16-bit output (12-bit input times about 8).
`Premix(shift_mhz)` moves the spectrum by `shift_mhz`; the default -1 is `Ddc`'s mixer with offset +1, i.e.
table step 1 with the conjugate product (equivalently step 59 of a non-conjugate oscillator e^{+j...}).
Latency: output n appears with `stb` three clocks after input n's strobe.
"""
import numpy as np

from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from amaranth_dsp.ddc import osc_table, FS_MHZ

OUT_WIDTH = 16


class Premix(wiring.Component):
    def __init__(self, shift_mhz=-1, in_bits=12):
        assert float(shift_mhz).is_integer()
        self.shift = int(shift_mhz)
        self.in_bits = in_bits
        super().__init__({
            "i_in": In(signed(in_bits)), "q_in": In(signed(in_bits)), "stb_in": In(1),
            "i": Out(signed(OUT_WIDTH)), "q": Out(signed(OUT_WIDTH)), "stb": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        ib = self.in_bits
        cos_t, sin_t = osc_table(12)
        cos = Array(Const(v, signed(12)) for v in cos_t)
        sin = Array(Const(v, signed(12)) for v in sin_t)

        # Stage 0: oscillator phase and input register.  Mixing by e^{+j 2 pi shift n / fs} is the conjugate
        # product with the table advanced by -shift per sample.
        step = (-self.shift) % FS_MHZ
        idx = Signal(range(FS_MHZ))
        nxt = Signal(range(2 * FS_MHZ))
        m.d.comb += nxt.eq(idx + step)
        i0 = Signal(signed(ib)); q0 = Signal(signed(ib)); c0 = Signal(signed(12)); s0 = Signal(signed(12)); v0 = Signal()
        m.d.sync += v0.eq(self.stb_in)
        with m.If(self.stb_in):
            m.d.sync += [
                idx.eq(Mux(nxt >= FS_MHZ, nxt - FS_MHZ, nxt)),
                c0.eq(cos[idx]), s0.eq(sin[idx]), i0.eq(self.i_in), q0.eq(self.q_in),
            ]

        # Stage 1: (i + jq)(c - js) = (ic + qs) + j(qc - is); one registered sum of two products per rail.
        pw = ib + 12
        sum_i = Signal(signed(pw + 1)); sum_q = Signal(signed(pw + 1)); v1 = Signal()
        m.d.sync += [v1.eq(v0), sum_i.eq(i0 * c0 + q0 * s0), sum_q.eq(q0 * c0 - i0 * s0)]

        # Stage 2: keep 16 bits (floor), as Ddc does.
        drop = pw + 1 - OUT_WIDTH - 1
        m.d.sync += [self.stb.eq(v1)]
        with m.If(v1):
            m.d.sync += [self.i.eq(sum_i >> drop), self.q.eq(sum_q >> drop)]
        return m


def premix_model(i, q, shift_mhz=-1, in_bits=12):
    """Bit-exact model of `Premix`: integer arrays in, (i, q) int64 arrays out, sample n -> sample n."""
    i = np.asarray(i, dtype=np.int64); q = np.asarray(q, dtype=np.int64)
    cos_t, sin_t = (np.array(t, dtype=np.int64) for t in osc_table(12))
    step = (-int(shift_mhz)) % FS_MHZ
    idx = (np.arange(len(i)) * step) % FS_MHZ
    c, s = cos_t[idx], sin_t[idx]
    drop = in_bits + 12 + 1 - OUT_WIDTH - 1
    return (i * c + q * s) >> drop, (q * c - i * s) >> drop


def premix_gain(in_bits=12):
    """Amplitude gain from the input integers to the 16-bit output (about 7.996 for 12 bits)."""
    amp = (1 << 11) - 1
    return amp / (1 << (in_bits + 12 + 1 - OUT_WIDTH - 1))
