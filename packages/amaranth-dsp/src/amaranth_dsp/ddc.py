"""Digital down-converter: 60 MS/s wideband in, one narrow channel out.

mix by -offset (exact 60-entry oscillator) -> CIC (order 4, decimate by R) -> serial symmetric FIR.
One clock domain; input strobe every second clock; written to close at 125 MHz on a Cyclone V C8.
"""
import math

import numpy as np
from scipy import signal

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

FS_MHZ = 60
CIC_ORDER = 4


def osc_table(bits=12):
    amp = (1 << (bits - 1)) - 1
    cos = [int(round(amp * math.cos(2 * math.pi * n / FS_MHZ))) for n in range(FS_MHZ)]
    sin = [int(round(amp * math.sin(2 * math.pi * n / FS_MHZ))) for n in range(FS_MHZ)]
    return cos, sin


def design_taps(kind):
    """Channel filters at the decimated rate, as signed 16-bit integers (unity DC gain = 2**15)."""
    if kind == "zigbee":      # 10 MS/s out; pass 1.1 MHz, stop from 3.4 MHz (next channel's edge)
        h = signal.remez(19, [0, 1.1, 3.4, 5.0], [1, 0], weight=[1, 30], fs=10.0)
    elif kind == "ble":       # 4 MS/s out; pass 0.55 MHz, stop from 1.35 MHz (next channel's edge)
        h = signal.remez(27, [0, 0.55, 1.35, 2.0], [1, 0], weight=[1, 30], fs=4.0)
    else:
        raise ValueError(kind)
    h = h / h.sum()
    return [int(round(x * (1 << 15))) for x in h]


class SerialFir(wiring.Component):
    """Symmetric FIR, one multiplier per rail, samples held in a small RAM.

    A new sample starts a pass of ceil(ntaps/2) read cycles; the multiply-accumulate pipeline trails
    behind it, so the only requirement is ceil(ntaps/2) < clocks per sample.
    """

    def __init__(self, taps):
        assert taps == taps[::-1], "taps must be symmetric"
        self.taps = taps
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
            "i": Out(signed(16)), "q": Out(signed(16)), "stb": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        n = len(self.taps)
        half = (n + 1) // 2
        odd = n % 2 == 1
        depth = 1 << (n - 1).bit_length()
        abits = depth.bit_length() - 1

        m.submodules.mem = mem = memory.Memory(shape=32, depth=depth, init=[])
        wr = mem.write_port()
        rd_a = mem.read_port(domain="sync")
        rd_b = mem.read_port(domain="sync")

        wptr = Signal(abits)
        m.d.comb += [wr.addr.eq(wptr), wr.data.eq(Cat(self.i_in, self.q_in)), wr.en.eq(self.stb_in)]

        # Address phase.
        k = Signal(range(half + 1))
        run = Signal()
        newest = Signal(abits)
        with m.If(self.stb_in):
            m.d.sync += [wptr.eq(wptr + 1), newest.eq(wptr), k.eq(0), run.eq(1)]
        with m.Elif(run):
            m.d.sync += k.eq(k + 1)
            with m.If(k == half - 1):
                m.d.sync += run.eq(0)
        m.d.comb += [
            rd_a.addr.eq(newest - k),
            rd_b.addr.eq(newest - (n - 1) + k),
            rd_a.en.eq(1), rd_b.en.eq(1),
        ]

        coef = Array(Const(c, signed(16)) for c in self.taps[:half])

        # Stage 1: RAM data valid (one clock after the address); stage 1b registers it.
        v1a = Signal(); first1a = Signal(); last1a = Signal(); centre1a = Signal(); c1a = Signal(signed(16))
        m.d.sync += [
            v1a.eq(run), first1a.eq(run & (k == 0)), last1a.eq(run & (k == half - 1)),
            centre1a.eq(run & (k == half - 1) & odd), c1a.eq(coef[k]),
        ]
        v1 = Signal(); first1 = Signal(); last1 = Signal(); centre1 = Signal(); c1 = Signal(signed(16))
        a_i = Signal(signed(16)); a_q = Signal(signed(16)); b_i = Signal(signed(16)); b_q = Signal(signed(16))
        m.d.sync += [
            v1.eq(v1a), first1.eq(first1a), last1.eq(last1a), centre1.eq(centre1a), c1.eq(c1a),
            a_i.eq(rd_a.data[0:16]), a_q.eq(rd_a.data[16:32]), b_i.eq(rd_b.data[0:16]), b_q.eq(rd_b.data[16:32]),
        ]

        # Stage 2: pre-add.
        v2 = Signal(); first2 = Signal(); last2 = Signal(); c2 = Signal(signed(16))
        s_i = Signal(signed(17)); s_q = Signal(signed(17))
        m.d.sync += [
            v2.eq(v1), first2.eq(first1), last2.eq(last1), c2.eq(c1),
            s_i.eq(Mux(centre1, a_i, a_i + b_i)), s_q.eq(Mux(centre1, a_q, a_q + b_q)),
        ]

        # Stage 3: multiply.
        v3 = Signal(); first3 = Signal(); last3 = Signal()
        p_i = Signal(signed(33)); p_q = Signal(signed(33))
        m.d.sync += [v3.eq(v2), first3.eq(first2), last3.eq(last2), p_i.eq(s_i * c2), p_q.eq(s_q * c2)]

        # Stage 4: accumulate.
        acc_i = Signal(signed(38)); acc_q = Signal(signed(38)); done = Signal()
        m.d.sync += done.eq(v3 & last3)
        with m.If(v3):
            m.d.sync += [
                acc_i.eq(Mux(first3, p_i, acc_i + p_i)),
                acc_q.eq(Mux(first3, p_q, acc_q + p_q)),
            ]

        # Stage 5: round, saturate, emit.
        def sat(acc):
            r = (acc + (1 << 14)) >> 15
            return Mux(r > 32767, 32767, Mux(r < -32768, -32768, r))

        m.d.sync += self.stb.eq(done)
        with m.If(done):
            m.d.sync += [self.i.eq(sat(acc_i)), self.q.eq(sat(acc_q))]
        return m


class Ddc(wiring.Component):
    def __init__(self, offset_mhz, decim, taps, in_bits=12):
        assert float(offset_mhz).is_integer()
        self.offset = int(offset_mhz)
        self.decim = decim
        self.taps = taps
        self.in_bits = in_bits
        super().__init__({
            "i_in": In(signed(in_bits)), "q_in": In(signed(in_bits)), "stb_in": In(1),
            "i": Out(signed(16)), "q": Out(signed(16)), "stb": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        ib = self.in_bits
        cos_t, sin_t = osc_table(12)
        cos = Array(Const(v, signed(12)) for v in cos_t)
        sin = Array(Const(v, signed(12)) for v in sin_t)

        # Stage 0: oscillator phase and input register.
        step = self.offset % FS_MHZ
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

        # Stage 1: (i + jq)(c - js) = (ic + qs) + j(qc - is).  Each rail is a registered sum of two
        # products, which is exactly one Cyclone V DSP block in its "sum of two 18x18" mode.
        pw = ib + 12
        sum_i = Signal(signed(pw + 1)); sum_q = Signal(signed(pw + 1)); v1 = Signal()
        m.d.sync += [v1.eq(v0), sum_i.eq(i0 * c0 + q0 * s0), sum_q.eq(q0 * c0 - i0 * s0)]

        # Stage 2: keep 16 bits.
        drop = pw + 1 - 16 - 1          # the complex product never uses the top bit of pw+1
        mi = Signal(signed(16)); mq = Signal(signed(16)); v2 = Signal()
        m.d.sync += [v2.eq(v1), mi.eq(sum_i >> drop), mq.eq(sum_q >> drop)]

        # CIC: pipelined integrators at the input rate, combs at the output rate.
        growth = math.ceil(CIC_ORDER * math.log2(self.decim))
        w = 16 + growth
        stages_i = [Signal(signed(w), name=f"int_i{n}") for n in range(CIC_ORDER)]
        stages_q = [Signal(signed(w), name=f"int_q{n}") for n in range(CIC_ORDER)]
        with m.If(v2):
            prev_i, prev_q = mi, mq
            for si, sq in zip(stages_i, stages_q):
                m.d.sync += [si.eq(si + prev_i), sq.eq(sq + prev_q)]
                prev_i, prev_q = si, sq

        cnt = Signal(range(self.decim))
        dec = Signal()
        m.d.sync += dec.eq(0)
        with m.If(v2):
            with m.If(cnt == self.decim - 1):
                m.d.sync += [cnt.eq(0), dec.eq(1)]
            with m.Else():
                m.d.sync += cnt.eq(cnt + 1)

        x_i, x_q, x_v = stages_i[-1], stages_q[-1], dec
        for n in range(CIC_ORDER):
            d_i = Signal(signed(w), name=f"comb_di{n}"); d_q = Signal(signed(w), name=f"comb_dq{n}")
            y_i = Signal(signed(w), name=f"comb_i{n}"); y_q = Signal(signed(w), name=f"comb_q{n}")
            y_v = Signal(name=f"comb_v{n}")
            m.d.sync += y_v.eq(x_v)
            with m.If(x_v):
                m.d.sync += [d_i.eq(x_i), d_q.eq(x_q), y_i.eq(x_i - d_i), y_q.eq(x_q - d_q)]
            x_i, x_q, x_v = y_i, y_q, y_v

        m.submodules.fir = fir = SerialFir(self.taps)
        m.d.comb += [fir.i_in.eq(x_i >> growth), fir.q_in.eq(x_q >> growth), fir.stb_in.eq(x_v)]
        m.d.comb += [self.i.eq(fir.i), self.q.eq(fir.q), self.stb.eq(fir.stb)]
        return m


def model_gain(decim):
    """Amplitude gain of the Ddc for an in-band tone, relative to the 12-bit input (for tests)."""
    growth = math.ceil(CIC_ORDER * math.log2(decim))
    return (2047 / 256) * (decim ** CIC_ORDER) / (1 << growth)
