# SPDX-License-Identifier: MIT
"""Streaming radix-2 single-delay-feedback (R2SDF) decimation-in-frequency FFT with a run-time size.

One complex sample in and one bin out per strobe; size N = 2^sf for any sf in [sf_min, sf_max] chosen at run
time (the stages for the larger sizes are bypassed). Output order is bit-reversed: output position p of a frame
holds bin bitrev_sf(p). Arithmetic equals ``fixed.fft_dif`` bit for bit: DW-bit data, Q16 twiddles, products
rounded half up, the stages with a delay larger than 2^(sf_max - 9)... see `scaled` below: hardware stage j
(delay 2^(sf_max-1-j)) halves both butterfly outputs (rounded half up) when j < sf_max - GROWTH, which is the
model's "first SF - 8 active stages" for every sf.

Delay lines of 32 or more entries are block RAMs, shorter ones registers. Every register advances only on
``stb`` (the core sits in an EnableInserter), so any strobe pattern works. ``sof_in`` marks sample 0 of a frame
(once per frame); ``sof_out`` marks output position 0, ``o_stb`` qualifies the outputs (``stb`` delayed by one
clock, like the other DSP blocks of the package).
"""

from amaranth import *
from amaranth.hdl import EnableInserter
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from .. import fixed

__all__ = ["Fft"]

RAM_MIN = 32


class _Stage(Elaboratable):
    def __init__(self, D, dw, scaled, name):
        self.D, self.dw, self.scaled, self.name = D, dw, scaled, name
        self.i = Signal(signed(dw), name=f"{name}_i")
        self.q = Signal(signed(dw), name=f"{name}_q")
        self.sof = Signal(name=f"{name}_sof")
        self.oi = Signal(signed(dw), name=f"{name}_oi")
        self.oq = Signal(signed(dw), name=f"{name}_oq")
        self.osof = Signal(name=f"{name}_osof")

    def elaborate(self, platform):
        m = Module()
        D, dw = self.D, self.dw
        lg = D.bit_length() - 1
        cnt = Signal(lg + 1)
        cur = Signal(lg + 1)
        m.d.comb += cur.eq(Mux(self.sof, 0, cnt))
        m.d.sync += cnt.eq(cur + 1)
        half = cur[lg]                   # 0: first D samples of a 2D block, 1: second
        mm = cur[:lg] if lg else C(0, 1)

        # delay line of D entries: fifo_o = what went in D strobes ago
        fi_i, fi_q = Signal(signed(dw)), Signal(signed(dw))
        fo_i, fo_q = Signal(signed(dw)), Signal(signed(dw))
        if D >= RAM_MIN:
            m.submodules.mem = mem = memory.Memory(shape=2 * dw, depth=D, init=[])
            wr = mem.write_port()
            rd = mem.read_port(domain="sync")
            ptr = Signal(lg)
            m.d.sync += ptr.eq(ptr + 1)
            m.d.comb += [wr.addr.eq(ptr), wr.data.eq(Cat(fi_i, fi_q)), wr.en.eq(1),
                         rd.addr.eq(ptr + 1), rd.en.eq(1),
                         fo_i.eq(rd.data[:dw]), fo_q.eq(rd.data[dw:])]
        else:
            # reset-less so the tools can pack them into shift-register LUTs (SRL16/SRLC32 with clock enable)
            ri = [Signal(signed(dw), name=f"dli{k}", reset_less=True) for k in range(D)]
            rq = [Signal(signed(dw), name=f"dlq{k}", reset_less=True) for k in range(D)]
            m.d.sync += [ri[0].eq(fi_i), rq[0].eq(fi_q)]
            m.d.sync += [ri[k].eq(ri[k - 1]) for k in range(1, D)]
            m.d.sync += [rq[k].eq(rq[k - 1]) for k in range(1, D)]
            m.d.comb += [fo_i.eq(ri[-1]), fo_q.eq(rq[-1])]

        si, sq = Signal(signed(dw + 1)), Signal(signed(dw + 1))
        di, dq = Signal(signed(dw + 1)), Signal(signed(dw + 1))
        m.d.comb += [si.eq(fo_i + self.i), sq.eq(fo_q + self.q), di.eq(fo_i - self.i), dq.eq(fo_q - self.q)]
        if self.scaled:
            ss = [(v + 1) >> 1 for v in (si, sq, di, dq)]
        else:
            ss = [si, sq, di, dq]
        m.d.comb += [fi_i.eq(Mux(half, ss[2], self.i)), fi_q.eq(Mux(half, ss[3], self.q))]

        # first half: the delay line holds last block's differences -> twiddle -> out; second half: sums -> out
        # pipeline: (A) select + twiddle ROM, (B) products, (C) sums -> output register
        if D <= 2:
            ai, aq = Signal(signed(dw)), Signal(signed(dw))
            if D == 2:
                # W_4^1 = -j: (re, im) -> (im, -re)
                ti = Mux(mm[0], fo_q, fo_i)
                tq = Mux(mm[0], -fo_i, fo_q)
            else:
                ti, tq = fo_i, fo_q
            m.d.sync += [ai.eq(Mux(half, ss[0], ti)), aq.eq(Mux(half, ss[1], tq))]
            m.d.comb += [self.oi.eq(ai), self.oq.eq(aq)]
            lat = 1
        else:
            F = fixed.TW_F
            step = (1 << fixed.TW_LOG) // (2 * D)
            m.submodules.rom = rom = memory.Memory(
                shape=2 * (F + 2), depth=D,
                init=[(fixed.TW_C[k * step] & ((1 << (F + 2)) - 1)) |
                      ((fixed.TW_S[k * step] & ((1 << (F + 2)) - 1)) << (F + 2)) for k in range(D)])
            rp = rom.read_port(domain="sync")
            m.d.comb += [rp.addr.eq(mm), rp.en.eq(1)]
            a_i, a_q, a_h = Signal(signed(dw)), Signal(signed(dw)), Signal()
            s_i, s_q = Signal(signed(dw)), Signal(signed(dw))
            m.d.sync += [a_i.eq(fo_i), a_q.eq(fo_q), a_h.eq(half), s_i.eq(ss[0]), s_q.eq(ss[1])]
            c = Signal(signed(F + 2))
            s = Signal(signed(F + 2))
            m.d.comb += [c.eq(rp.data[:F + 2]), s.eq(rp.data[F + 2:])]
            p0, p1, p2, p3 = (Signal(signed(dw + F + 2), name=f"p{k}") for k in range(4))
            b_h = Signal()
            b_i, b_q = Signal(signed(dw)), Signal(signed(dw))
            m.d.sync += [p0.eq(a_i * c), p1.eq(a_q * s), p2.eq(a_q * c), p3.eq(a_i * s), b_h.eq(a_h),
                         b_i.eq(s_i), b_q.eq(s_q)]
            ti = (p0 + p1 + (1 << (F - 1))) >> F
            tq = (p2 - p3 + (1 << (F - 1))) >> F
            oi, oq = Signal(signed(dw)), Signal(signed(dw))
            m.d.sync += [oi.eq(Mux(b_h, b_i, ti)), oq.eq(Mux(b_h, b_q, tq))]
            m.d.comb += [self.oi.eq(oi), self.oq.eq(oq)]
            lat = 3

        # sof delayed by D + lat strobes: a countdown (frames are N >= 2D strobes long, so at most one sof is
        # in flight per stage)
        L = D + lat
        dn = Signal(range(L + 1), name="sofcnt")
        with m.If(self.sof):
            m.d.sync += dn.eq(L)
        with m.Elif(dn != 0):
            m.d.sync += dn.eq(dn - 1)
        m.d.comb += self.osof.eq(dn == 1)
        self.latency = D + lat
        return m


class _Core(Elaboratable):
    def __init__(self, sf_min, sf_max, iw, dw):
        self.sf_min, self.sf_max, self.iw, self.dw = sf_min, sf_max, iw, dw
        self.i = Signal(signed(iw))
        self.q = Signal(signed(iw))
        self.sof = Signal()
        self.sf = Signal(range(sf_max + 1))
        self.oi = Signal(signed(dw))
        self.oq = Signal(signed(dw))
        self.osof = Signal()

    def elaborate(self, platform):
        m = Module()
        xi, xq, xs = Signal(signed(self.dw)), Signal(signed(self.dw)), Signal()
        m.d.sync += [xi.eq(self.i), xq.eq(self.q), xs.eq(self.sof)]
        for j in range(self.sf_max):
            D = 1 << (self.sf_max - 1 - j)
            st = _Stage(D, self.dw, j < self.sf_max - fixed.GROWTH, f"st{j}")
            m.submodules[f"st{j}"] = st
            m.d.comb += [st.i.eq(xi), st.q.eq(xq), st.sof.eq(xs)]
            if self.sf_max - j > self.sf_min:
                # stage j is active only when sf >= sf_max - j
                act = self.sf >= self.sf_max - j
                ni, nq, ns = Signal(signed(self.dw), name=f"b{j}i"), Signal(signed(self.dw), name=f"b{j}q"), \
                    Signal(name=f"b{j}s")
                m.d.comb += [ni.eq(Mux(act, st.oi, xi)), nq.eq(Mux(act, st.oq, xq)), ns.eq(Mux(act, st.osof, xs))]
                xi, xq, xs = ni, nq, ns
            else:
                xi, xq, xs = st.oi, st.oq, st.osof
        m.d.comb += [self.oi.eq(xi), self.oq.eq(xq), self.osof.eq(xs)]
        return m


class Fft(wiring.Component):
    """Run-time size streaming FFT, see the module docstring.

    Ports: i_in, q_in (signed iw), stb, sof_in, sf (run-time log2 size, held constant while frames are in
    flight); i_out, q_out (signed dw), o_stb, sof_out.
    """

    def __init__(self, sf_min=7, sf_max=12, iw=16, dw=fixed.DW):
        assert 1 <= sf_min <= sf_max
        self.sf_min, self.sf_max = sf_min, sf_max
        self.core = _Core(sf_min, sf_max, iw, dw)
        super().__init__({
            "i_in": In(signed(iw)), "q_in": In(signed(iw)), "stb": In(1), "sof_in": In(1),
            "sf": In(range(sf_max + 1)),
            "i_out": Out(signed(dw)), "q_out": Out(signed(dw)), "o_stb": Out(1), "sof_out": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        core = self.core
        m.submodules.core = EnableInserter({"sync": self.stb})(core)
        m.d.comb += [core.i.eq(self.i_in), core.q.eq(self.q_in), core.sof.eq(self.sof_in & self.stb),
                     core.sf.eq(self.sf)]
        stb_d = Signal()
        m.d.sync += stb_d.eq(self.stb)
        m.d.comb += [self.i_out.eq(core.oi), self.q_out.eq(core.oq), self.o_stb.eq(stb_d),
                     self.sof_out.eq(stb_d & core.osof)]
        return m
