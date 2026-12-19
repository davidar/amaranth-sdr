"""Decimating symmetric FIR for a complex stream: y[m] = sat((sum_j h[j] x[D m + c - j] + 2^(s-1)) >> s).

Built for the third-band filter of the Wi-Fi front end (67 taps, decimate by 3, 60 -> 20 MS/s), but generic in the
taps, the decimation factor D and the strobe period. c = (len(h) - 1) / 2 is the centre tap, so output m is centred
on input D m: y[0] needs input c, and x before reset counts as zero (the delay line starts cleared).

Structure. A delay line holds the last len(h) inputs. When input D m + c arrives the whole line is copied into a
snapshot register on the same clock; the next copy is at least D x period clocks later (the input strobe is never
closer than `period` clocks), and in those D x period clocks `lanes` multipliers per rail each work through their
share of the products: symmetric pairs h[j] (x[j] + x[L-1-j]) through a pre-adder, zero taps skipped, the centre
tap alone. Lane l takes products l x cycles .. l x cycles + cycles - 1. The lane results are summed, rounded half
up, shifted and saturated. Bit-exact to `decim_golden`. For the Wi-Fi filter (23 products, 6 clocks): 4 lanes per
rail, 8 multipliers.

Widths: pre-add width + 1, product width + coef_width, accumulator + clog2(products) more bits (exact; no
intermediate rounding).
"""
import math

import numpy as np
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out


def decim_golden(x, taps, decim, shift, width):
    """Bit-exact model: outputs for every m with D m + c < len(x). x: int array (one rail)."""
    taps = [int(t) for t in taps]
    L = len(taps); c = (L - 1) // 2
    x = np.asarray(x, dtype=object)
    out = []
    m = 0
    lim = 1 << (width - 1)
    while decim * m + c < len(x):
        k = decim * m + c
        acc = 0
        for j, h in enumerate(taps):
            if h and k - j >= 0:
                acc += h * int(x[k - j])
        y = (acc + (1 << (shift - 1))) >> shift
        out.append(max(-lim, min(lim - 1, y)))
        m += 1
    return np.array(out, dtype=np.int64)


def _products(taps):
    """[(j_a, j_b or None, coef)]: symmetric pairs (j, L-1-j) for j < c with h[j] != 0, then the centre tap."""
    L = len(taps); c = (L - 1) // 2
    out = [(j, L - 1 - j, int(taps[j])) for j in range(c) if taps[j]]
    if taps[c]:
        out.append((c, None, int(taps[c])))
    return out


class DecimFir(wiring.Component):
    def __init__(self, taps, decim, width=16, out_width=16, shift=17, period=2):
        taps = [int(t) for t in taps]
        L = len(taps)
        assert L % 2 == 1 and all(taps[j] == taps[L - 1 - j] for j in range(L)), "odd-length symmetric taps"
        self.taps, self.decim, self.width, self.out_width, self.shift = taps, decim, width, out_width, shift
        self.L, self.c = L, (L - 1) // 2
        self.prods = _products(taps)
        self.cycles = decim * period
        self.lanes = -(-len(self.prods) // self.cycles)
        self.coef_width = max(abs(t) for t in taps).bit_length() + 1
        self.acc_width = width + 1 + self.coef_width + math.ceil(math.log2(len(self.prods) + 1)) + 1
        # clock edges from the one that takes x[D m + c] to the one after which stb is high with y[m] (test_latency): the snapshot, `cycles` clocks
        # of products through mux, pre-add, multiply and accumulate registers, the lane sum, round and saturate
        self.latency = self.cycles + 6
        super().__init__({
            "i_in": In(signed(width)), "q_in": In(signed(width)), "stb_in": In(1),
            "i": Out(signed(out_width)), "q": Out(signed(out_width)), "stb": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        L, c, D, cyc = self.L, self.c, self.decim, self.cycles
        W = self.width

        # input position: primed once input c has arrived, phase = (k - c) mod D
        cnt = Signal(range(c + 2))
        phase = Signal(range(D), init=(-c) % D)
        group = Signal()
        m.d.comb += group.eq(self.stb_in & (cnt >= c) & (phase == 0))
        with m.If(self.stb_in):
            with m.If(cnt <= c):
                m.d.sync += cnt.eq(cnt + 1)
            m.d.sync += phase.eq(Mux(phase == D - 1, 0, phase + 1))

        rails = []
        for rail, x_in in (("i", self.i_in), ("q", self.q_in)):
            sr = [Signal(signed(W), name=f"{rail}_sr{j}") for j in range(L)]
            snap = [Signal(signed(W), name=f"{rail}_snap{j}") for j in range(L)]
            with m.If(self.stb_in):
                m.d.sync += sr[0].eq(x_in)
                m.d.sync += [sr[j].eq(sr[j - 1]) for j in range(1, L)]
            with m.If(group):
                m.d.sync += snap[0].eq(x_in)
                m.d.sync += [snap[j].eq(sr[j - 1]) for j in range(1, L)]
            rails.append(snap)

        # cycle counter after the snapshot
        run = Signal(cyc + 1)                 # shift register of the cycle number, one-hot
        m.d.sync += run.eq(Cat(group, run[:-1]))
        cur = Signal(range(cyc))
        for k in range(cyc):
            with m.If(run[k]):
                m.d.comb += cur.eq(k)
        active = Signal()
        m.d.comb += active.eq(run[:cyc].any())

        # pipeline control: mux (1), pre (2), mult (3), acc (4)
        act = Signal(4); first = Signal(4); last = Signal(4)
        m.d.sync += [act.eq(Cat(active, act[:-1])), first.eq(Cat(run[0], first[:-1])),
                     last.eq(Cat(run[cyc - 1], last[:-1]))]

        PW = W + 1
        accs = {"i": [], "q": []}
        for li in range(self.lanes):
            mine = [self.prods[li * cyc + k] if li * cyc + k < len(self.prods) else None for k in range(cyc)]
            coef = Signal(signed(self.coef_width), name=f"coef{li}")
            coef_r = Signal(signed(self.coef_width), name=f"coef{li}_r")
            with m.Switch(cur):
                for k, p in enumerate(mine):
                    with m.Case(k):
                        m.d.comb += coef.eq(p[2] if p else 0)
            m.d.sync += coef_r.eq(coef)
            coef_rr = Signal(signed(self.coef_width), name=f"coef{li}_rr")
            m.d.sync += coef_rr.eq(coef_r)
            for rail, snap in zip(("i", "q"), rails):
                a = Signal(signed(W), name=f"{rail}{li}_a"); b = Signal(signed(W), name=f"{rail}{li}_b")
                with m.Switch(cur):
                    for k, p in enumerate(mine):
                        with m.Case(k):
                            if p:
                                m.d.sync += [a.eq(snap[p[0]]), b.eq(snap[p[1]] if p[1] is not None else 0)]
                            else:
                                m.d.sync += [a.eq(0), b.eq(0)]
                pre = Signal(signed(PW), name=f"{rail}{li}_pre")
                m.d.sync += pre.eq(a + b)
                prod = Signal(signed(PW + self.coef_width), name=f"{rail}{li}_prod")
                m.d.sync += prod.eq(pre * coef_rr)
                acc = Signal(signed(self.acc_width), name=f"{rail}{li}_acc")
                with m.If(act[2]):
                    m.d.sync += acc.eq(Mux(first[2], prod, acc + prod))
                accs[rail].append(acc)

        # lanes summed, rounded, saturated
        done = Signal(3)
        m.d.sync += done.eq(Cat(last[2], done[:-1]))
        lim = 1 << (self.out_width - 1)
        outs = {}
        for rail in ("i", "q"):
            tot = Signal(signed(self.acc_width + 2), name=f"{rail}_tot")
            m.d.sync += tot.eq(sum(accs[rail]))
            r = Signal(signed(self.acc_width + 2), name=f"{rail}_rnd")
            m.d.comb += r.eq((tot + (1 << (self.shift - 1))) >> self.shift)
            o = Signal(signed(self.out_width), name=f"{rail}_out")
            with m.If(done[1]):
                m.d.sync += o.eq(Mux(r >= lim, lim - 1, Mux(r < -lim, -lim, r)))
            outs[rail] = o
        m.d.comb += [self.i.eq(outs["i"]), self.q.eq(outs["q"]), self.stb.eq(done[2])]
        return m
