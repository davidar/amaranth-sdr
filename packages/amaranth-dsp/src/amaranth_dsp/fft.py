"""Streaming FFT for the polyphase channelisers: one complex sample in and one bin out per clock.

n is any product of the radices 2, 3, 4 and 5 (12 and 30 are the sizes it was built for). Each radix is
one single-delay-feedforward stage: an input delay line with taps L apart feeds a fully parallel
r-point butterfly once per r samples, and an output delay line spreads its r results back into a
one-per-clock stream. Where a stage's radix is coprime with the rest of the transform the prime
factor (Good-Thomas) index map is used, which needs no twiddle multiplier between stages; otherwise
a twiddle multiplier follows the stage. Ping-pong RAMs at the ends put the input into the order
the stages want (only when the prime factor map is used) and the bins into natural order.

Arithmetic is integer throughout and bit-exact to `fft_golden`: the butterfly functions below are
run on Python ints by the model and on Amaranth values by the hardware, with `reg` inserting the
pipeline registers. Constants carry F = 16 fraction bits; each butterfly output and each twiddle
product is rounded once (round half up) from its exact integer value. GUARD extra low bits are
carried from the input to the output and removed at the end (round half up, then saturate).
"""
import math
from functools import reduce

from amaranth import *
from amaranth.hdl import EnableInserter
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

F = 16          # fraction bits of every constant (butterfly constants and twiddles)
GUARD = 2       # extra low-order bits carried through the pipeline
HALF = 1 << (F - 1)


def _q(x):
    """Quantise a constant to F fraction bits, round half up."""
    return int(math.floor(x * (1 << F) + 0.5))


K3 = _q(math.sqrt(3) / 2)                                   # radix 3
_C1, _C2 = math.cos(2 * math.pi / 5), math.cos(4 * math.pi / 5)
_S1, _S2 = math.sin(2 * math.pi / 5), math.sin(4 * math.pi / 5)
K52 = _q((_C1 - _C2) / 2)                                   # radix 5 (Winograd form)
K53 = _q(_S1)
K54 = _q(_S1 + _S2)
K55 = _q(_S1 - _S2)

BFLY_DEPTH = {2: 1, 3: 3, 4: 2, 5: 5}


def _ident(v):
    return v


def _add(a, b): return (a[0] + b[0], a[1] + b[1])
def _sub(a, b): return (a[0] - b[0], a[1] - b[1])
def _creg(reg, a): return (reg(a[0]), reg(a[1]))


def butterfly(r, a, reg=_ident):
    """r-point DFT (forward, W = exp(-2 pi j / r)) of a = [(re, im)] * r. Returns r (re, im) pairs.

    Exactly BFLY_DEPTH[r] calls of `reg` lie on every path. With reg = identity this is the model.
    """
    if r == 2:
        a0, a1 = a
        return [_creg(reg, _add(a0, a1)), _creg(reg, _sub(a0, a1))]
    if r == 4:
        a0, a1, a2, a3 = a
        s02, d02 = _creg(reg, _add(a0, a2)), _creg(reg, _sub(a0, a2))
        s13, d13 = _creg(reg, _add(a1, a3)), _creg(reg, _sub(a1, a3))
        y0 = _creg(reg, _add(s02, s13))
        y2 = _creg(reg, _sub(s02, s13))
        y1 = _creg(reg, (d02[0] + d13[1], d02[1] - d13[0]))      # d02 - j d13
        y3 = _creg(reg, (d02[0] - d13[1], d02[1] + d13[0]))      # d02 + j d13
        return [y0, y1, y2, y3]
    if r == 3:
        a0, a1, a2 = a
        # L1
        s, d, a0 = _creg(reg, _add(a1, a2)), _creg(reg, _sub(a1, a2)), _creg(reg, a0)
        # L2: Y1,2 = a0 - s/2 -+ j (sqrt3/2) d, kept exact at F fraction bits until one rounding
        base = _creg(reg, tuple((a0[c] << F) - (s[c] << (F - 1)) + HALF for c in (0, 1)))
        pr, pi = reg(K3 * d[1]), reg(K3 * d[0])
        y0 = _creg(reg, _add(a0, s))
        # L3
        y1 = _creg(reg, (base[0] + pr, base[1] - pi))
        y2 = _creg(reg, (base[0] - pr, base[1] + pi))
        y0 = _creg(reg, y0)
        return [y0, (y1[0] >> F, y1[1] >> F), (y2[0] >> F, y2[1] >> F)]
    if r == 5:
        a0, a1, a2, a3, a4 = a
        # L1
        t1, t2 = _creg(reg, _add(a1, a4)), _creg(reg, _add(a2, a3))
        t3, t4 = _creg(reg, _sub(a1, a4)), _creg(reg, _sub(a3, a2))
        a0 = _creg(reg, a0)
        # L2
        t5, t12, t34 = _creg(reg, _add(t1, t2)), _creg(reg, _sub(t1, t2)), _creg(reg, _add(t3, t4))
        t3, t4, a0 = _creg(reg, t3), _creg(reg, t4), _creg(reg, a0)
        # L3: the eight real constant multiplies
        base = _creg(reg, tuple((a0[c] << F) - (t5[c] << (F - 2)) + HALF for c in (0, 1)))
        y0 = _creg(reg, _add(a0, t5))
        m2 = (reg(K52 * t12[0]), reg(K52 * t12[1]))               # (c1 - c2)/2 * t12
        m3 = (reg(K53 * t34[1]), reg(-K53 * t34[0]))              # -j sin1 * t34
        m4 = (reg(K54 * t4[1]), reg(-K54 * t4[0]))                # -j (sin1 + sin2) * t4
        m5 = (reg(-K55 * t3[1]), reg(K55 * t3[0]))                # +j (sin1 - sin2) * t3
        # L4
        s2, s4 = _creg(reg, _add(base, m2)), _creg(reg, _sub(base, m2))
        s3, s5 = _creg(reg, _sub(m3, m4)), _creg(reg, _add(m3, m5))
        y0 = _creg(reg, y0)
        # L5
        y1, y4 = _creg(reg, _add(s2, s3)), _creg(reg, _sub(s2, s3))
        y2, y3 = _creg(reg, _add(s4, s5)), _creg(reg, _sub(s4, s5))
        y0 = _creg(reg, y0)
        return [y0] + [(y[0] >> F, y[1] >> F) for y in (y1, y2, y3, y4)]
    raise ValueError(f"unsupported radix {r}")


def twiddle_table(n_s, exps):
    """Quantised (C, S) for W = C - jS = exp(-2 pi j e / n_s) * 2**F."""
    return [(_q(math.cos(2 * math.pi * e / n_s)), _q(math.sin(2 * math.pi * e / n_s))) for e in exps]


def twiddle(x, cs, reg=_ident):
    """x * (C - jS), rounded half up to integers. Two register levels (products, sums)."""
    c, s = cs
    p = [reg(x[0] * c), reg(x[1] * s), reg(x[1] * c), reg(x[0] * s)]
    y = (reg(p[0] + p[1] + HALF), reg(p[2] - p[3] + HALF))
    return (y[0] >> F, y[1] >> F)


# ---------------------------------------------------------------------------------------------
# Planning: radices, index maps and twiddles

def default_radices(n):
    """5s, then 3s, then the power of two as 4s with at most one 2 (as few stages as possible).
    Radix 5 goes first because its multipliers then see the narrowest data."""
    rad = []
    for p in (5, 3):
        while n % p == 0:
            rad.append(p); n //= p
    while n % 4 == 0:
        rad.append(4); n //= 4
    if n % 2 == 0:
        rad.append(2); n //= 2
    if n != 1:
        raise ValueError("n must be a product of 2, 3, 4 and 5")
    return rad


def plan(radices, pfa=True):
    """Index maps for the stage pipeline.

    Returns dict with
      inmap[q]  = natural input index of the sample the pipeline wants at stream position q,
      outmap[p] = natural bin index of the value the last stage emits at stream position p,
      stages    = list of (r, L, tw) with tw None (prime factor map, no twiddle) or the list of
                  W_{rL} exponents by position within the stage's rL-sample sub-block.
    """
    r = radices[0]
    if len(radices) == 1:
        return {"inmap": list(range(r)), "outmap": list(range(r)), "stages": [(r, 1, None)]}
    sub = plan(radices[1:], pfa)
    L = reduce(lambda a, b: a * b, radices[1:])
    n = r * L
    coprime = pfa and math.gcd(r, L) == 1
    inmap, outmap = [0] * n, [0] * n
    for n2 in range(r):
        for q in range(L):
            n1 = sub["inmap"][q]
            inmap[q + L * n2] = ((r * n1 if coprime else n1) + L * n2) % n
    for k1 in range(r):
        for p in range(L):
            k2 = sub["outmap"][p]
            if coprime:   # Chinese remainder map
                outmap[k1 * L + p] = (k1 * L * pow(L, -1, r) + k2 * r * pow(r, -1, L)) % n
            else:
                outmap[k1 * L + p] = k1 + r * k2
    tw = None if coprime else [(sub["inmap"][p % L] * (p // L)) % n for p in range(n)]
    return {"inmap": inmap, "outmap": outmap, "stages": [(r, L, tw)] + sub["stages"]}


def _signed_bits(bound):
    return math.ceil(math.log2(math.floor(bound) + 1)) + 1


def stage_widths(width, radices, stages, guard=GUARD):
    """Component widths entering each stage and leaving the last, from a magnitude bound."""
    m = (1 << (width - 1 + guard)) * math.sqrt(2)
    ws = [width + guard]
    for (r, _, tw) in stages:
        m = r * m * (1 + 1e-4) + 2
        if tw is not None:
            m = m * (1 + 1e-4) + 1
        ws.append(_signed_bits(m))
    return ws


def out_width(n, width):
    return width + math.ceil(math.log2(n))


def _sat(v, w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return min(max(v, lo), hi)


def fft_golden(frame, width=16, radices=None, pfa=True, guard=GUARD):
    """Bit-exact model of Fft(len(frame), width). frame: list of (i, q) ints (or complex).
    Returns a list of (i, q) ints, bins in natural order."""
    n = len(frame)
    radices = radices or default_radices(n)
    p = plan(radices, pfa)
    ws = stage_widths(width, radices, p["stages"], guard)
    x = [(int(v.real), int(v.imag)) if isinstance(v, complex) else (int(v[0]), int(v[1])) for v in frame]
    s = [(x[k][0] << guard, x[k][1] << guard) for k in p["inmap"]]
    for si, (r, L, tw) in enumerate(p["stages"]):
        ns = r * L
        out = [None] * n
        cs = twiddle_table(ns, tw) if tw is not None else None
        for b in range(0, n, ns):
            for q in range(L):
                ys = butterfly(r, [s[b + q + L * j] for j in range(r)])
                for k, y in enumerate(ys):
                    pos = k * L + q
                    out[b + pos] = twiddle(y, cs[pos]) if cs else y
        lim = 1 << (ws[si + 1] - 1)
        assert all(-lim <= c < lim for v in out for c in v), "width bound violated"
        s = out
    ow = out_width(n, width)
    res = [None] * n
    for pos, k in enumerate(p["outmap"]):
        v = s[pos]
        if guard:
            v = tuple((c + (1 << (guard - 1))) >> guard for c in v)
        res[k] = (_sat(v[0], ow), _sat(v[1], ow))
    return res


# ---------------------------------------------------------------------------------------------
# Hardware. Everything below is written for an always-enabled clock; Fft wraps the core in an
# EnableInserter driven by stb_in, so every register (and the RAM ports) advances only on a strobe.

class _Regs:
    """reg() for the shared butterfly code: one reset-less pipeline register per call."""

    def __init__(self, m, prefix):
        self.m, self.prefix, self.n = m, prefix, 0

    def __call__(self, v):
        v = Value.cast(v)
        s = Signal(v.shape(), name=f"{self.prefix}{self.n}", reset_less=True)
        self.n += 1
        self.m.d.sync += s.eq(v)
        return s


class _Stage(Elaboratable):
    """Radix-r single-delay-feedforward stage over sub-blocks of r*L samples.

    Input delay line: (r-1)L registers with taps L apart; during the last L samples of each
    sub-block the current sample and the r-1 taps are one butterfly's inputs. Output delay line:
    (r-1)L registers; butterfly output k is written at position (r-1-k)L so that it leaves k*L
    samples after output 0, which goes straight to the output register.
    """

    def __init__(self, r, L, win, wout, name):
        self.r, self.L, self.win, self.wout, self.name = r, L, win, wout, name
        self.i = Signal(signed(win), name=f"{name}_i")
        self.q = Signal(signed(win), name=f"{name}_q")
        self.sof = Signal(name=f"{name}_sof")
        self.oi = Signal(signed(wout), name=f"{name}_oi")
        self.oq = Signal(signed(wout), name=f"{name}_oq")
        self.osof = Signal(name=f"{name}_osof")
        self.latency = (r - 1) * L + BFLY_DEPTH[r] + 1

    def elaborate(self, platform):
        m = Module()
        r, L = self.r, self.L
        ns, nd = r * L, (r - 1) * L

        cnt = Signal(range(ns))
        cur = Signal(range(ns))
        m.d.comb += cur.eq(Mux(self.sof, 0, cnt))
        m.d.sync += cnt.eq(Mux(cur == ns - 1, 0, cur + 1))
        go = Signal()
        m.d.comb += go.eq(cur >= nd)

        di = [Signal(signed(self.win), name=f"di{k}", reset_less=True) for k in range(nd)]
        dq = [Signal(signed(self.win), name=f"dq{k}", reset_less=True) for k in range(nd)]
        m.d.sync += [di[0].eq(self.i), dq[0].eq(self.q)]
        m.d.sync += [di[k].eq(di[k - 1]) for k in range(1, nd)]
        m.d.sync += [dq[k].eq(dq[k - 1]) for k in range(1, nd)]
        a = [(di[(r - 1 - j) * L - 1], dq[(r - 1 - j) * L - 1]) for j in range(r - 1)]
        a.append((self.i, self.q))
        ys = butterfly(r, a, _Regs(m, "bf"))

        v = go
        for k in range(BFLY_DEPTH[r]):
            nv = Signal(name=f"v{k}")
            m.d.sync += nv.eq(v)
            v = nv

        oi = [Signal(signed(self.wout), name=f"oi{k}", reset_less=True) for k in range(nd)]
        oq = [Signal(signed(self.wout), name=f"oq{k}", reset_less=True) for k in range(nd)]
        for idx in range(nd):
            si = oi[idx - 1] if idx else C(0, signed(self.wout))
            sq = oq[idx - 1] if idx else C(0, signed(self.wout))
            if idx % L == 0:
                k = r - 1 - idx // L
                si, sq = Mux(v, ys[k][0], si), Mux(v, ys[k][1], sq)
            m.d.sync += [oi[idx].eq(si), oq[idx].eq(sq)]
        m.d.sync += [
            self.oi.eq(Mux(v, ys[0][0], oi[-1])),
            self.oq.eq(Mux(v, ys[0][1], oq[-1])),
        ]

        s = self.sof
        for k in range(self.latency):
            ns_ = Signal(name=f"sofd{k}")
            m.d.sync += ns_.eq(s)
            s = ns_
        m.d.comb += self.osof.eq(s)
        return m


class _Twiddle(Elaboratable):
    """Complex multiply by a per-position constant from a small ROM (four real multipliers)."""

    def __init__(self, ns, exps, win, wout, name):
        self.ns, self.table, self.win, self.wout = ns, twiddle_table(ns, exps), win, wout
        self.i = Signal(signed(win), name=f"{name}_i")
        self.q = Signal(signed(win), name=f"{name}_q")
        self.sof = Signal(name=f"{name}_sof")
        self.oi = Signal(signed(wout), name=f"{name}_oi")
        self.oq = Signal(signed(wout), name=f"{name}_oq")
        self.osof = Signal(name=f"{name}_osof")
        self.latency = 3

    def elaborate(self, platform):
        m = Module()
        cnt = Signal(range(self.ns))
        cur = Signal(range(self.ns))
        m.d.comb += cur.eq(Mux(self.sof, 0, cnt))
        m.d.sync += cnt.eq(Mux(cur == self.ns - 1, 0, cur + 1))
        crom = Array(C(c, signed(F + 2)) for c, _ in self.table)
        srom = Array(C(s, signed(F + 2)) for _, s in self.table)
        x0i, x0q = Signal(signed(self.win), reset_less=True), Signal(signed(self.win), reset_less=True)
        c0, s0 = Signal(signed(F + 2), reset_less=True), Signal(signed(F + 2), reset_less=True)
        m.d.sync += [x0i.eq(self.i), x0q.eq(self.q), c0.eq(crom[cur]), s0.eq(srom[cur])]
        y = twiddle((x0i, x0q), (c0, s0), _Regs(m, "tw"))
        m.d.comb += [self.oi.eq(y[0]), self.oq.eq(y[1])]
        s = self.sof
        for k in range(self.latency):
            ns_ = Signal(name=f"sofd{k}")
            m.d.sync += ns_.eq(s)
            s = ns_
        m.d.comb += self.osof.eq(s)
        return m


class _Reorder(Elaboratable):
    """Ping-pong frame buffer: frame f is written to one bank at wperm[position] while frame f-1
    is read from the other at rperm[position]. Latency n + 1. A sof restarts the position count
    and swaps banks (so a misplaced sof spoils the frames either side of it, nothing more)."""

    def __init__(self, n, wperm, rperm, width, name):
        self.n, self.wperm, self.rperm, self.width = n, wperm, rperm, width
        self.i = Signal(signed(width), name=f"{name}_i")
        self.q = Signal(signed(width), name=f"{name}_q")
        self.sof = Signal(name=f"{name}_sof")
        self.oi = Signal(signed(width), name=f"{name}_oi")
        self.oq = Signal(signed(width), name=f"{name}_oq")
        self.osof = Signal(name=f"{name}_osof")
        self.latency = n + 1

    def elaborate(self, platform):
        m = Module()
        n = self.n
        abits = max(1, (n - 1).bit_length())
        m.submodules.mem = mem = memory.Memory(shape=2 * self.width, depth=2 << abits, init=[])
        wr = mem.write_port()
        rd = mem.read_port(domain="sync")

        cnt = Signal(range(n))
        cur = Signal(range(n))
        bank = Signal()
        bcur = Signal()
        m.d.comb += [cur.eq(Mux(self.sof, 0, cnt)), bcur.eq(bank ^ (cur == 0))]
        m.d.sync += [cnt.eq(Mux(cur == n - 1, 0, cur + 1)), bank.eq(bcur)]
        wtab = Array(C(v, abits) for v in self.wperm)
        rtab = Array(C(v, abits) for v in self.rperm)
        m.d.comb += [
            wr.addr.eq(Cat(wtab[cur], bcur)), wr.data.eq(Cat(self.i, self.q)), wr.en.eq(1),
            rd.addr.eq(Cat(rtab[cur], ~bcur)), rd.en.eq(1),
            self.oi.eq(rd.data[:self.width]), self.oq.eq(rd.data[self.width:]),
        ]
        m.d.sync += self.osof.eq(cur == 0)
        return m


class _Core(Elaboratable):
    def __init__(self, n, width, radices, pfa, guard):
        self.n, self.width, self.guard = n, width, guard
        self.plan = plan(radices, pfa)
        self.ws = stage_widths(width, radices, self.plan["stages"], guard)
        self.ow = out_width(n, width)
        self.i = Signal(signed(width)); self.q = Signal(signed(width)); self.sof = Signal()
        self.oi = Signal(signed(self.ow)); self.oq = Signal(signed(self.ow)); self.osof = Signal()
        self.live = Signal()

        p = self.plan
        self.need_inperm = p["inmap"] != list(range(n))
        lat = (n + 1) if self.need_inperm else 0
        for r, L, tw in p["stages"]:
            lat += (r - 1) * L + BFLY_DEPTH[r] + 1 + (3 if tw is not None else 0)
        # input register + blocks + round/saturate register + output reorder
        self.latency = 1 + lat + 1 + n + 1

    def _blocks(self):
        n, p, w = self.n, self.plan, self.ws
        blocks = []
        if self.need_inperm:
            blocks.append(_Reorder(n, list(range(n)), p["inmap"], self.width + self.guard, "inperm"))
        for k, (r, L, tw) in enumerate(p["stages"]):
            blocks.append(_Stage(r, L, w[k], w[k + 1], f"st{k}"))
            if tw is not None:
                blocks.append(_Twiddle(r * L, tw, w[k + 1], w[k + 1], f"tw{k}"))
        return blocks

    def elaborate(self, platform):
        m = Module()
        g = self.guard
        xi, xq, xs = Signal(signed(self.width + g)), Signal(signed(self.width + g)), Signal()
        m.d.sync += [xi.eq(self.i << g), xq.eq(self.q << g), xs.eq(self.sof)]
        blocks = self._blocks()
        for k, b in enumerate(blocks):
            m.submodules[f"b{k}"] = b
            m.d.comb += [b.i.eq(xi), b.q.eq(xq), b.sof.eq(xs)]
            xi, xq, xs = b.oi, b.oq, b.osof

        lo, hi = -(1 << (self.ow - 1)), (1 << (self.ow - 1)) - 1

        def rsat(v):
            if g:
                v = (v + (1 << (g - 1))) >> g
            return Mux(v > hi, hi, Mux(v < lo, lo, v))

        ri, rq, rs = Signal(signed(self.ow)), Signal(signed(self.ow)), Signal()
        m.d.sync += [ri.eq(rsat(xi)), rq.eq(rsat(xq)), rs.eq(xs)]
        m.submodules.outperm = op = _Reorder(self.n, self.plan["outmap"], list(range(self.n)), self.ow,
                                             "outperm")
        assert 1 + sum(b.latency for b in blocks) + 1 + op.latency == self.latency
        m.d.comb += [op.i.eq(ri), op.q.eq(rq), op.sof.eq(rs)]
        m.d.comb += [self.oi.eq(op.oi), self.oq.eq(op.oq), self.osof.eq(op.osof)]

        # Output is live from the first frame that started with a real sof_in.
        age = Signal(range(self.latency + 1))
        started = Signal()
        with m.If(self.sof):
            m.d.sync += started.eq(1)
        with m.If((started | self.sof) & (age != self.latency)):
            m.d.sync += age.eq(age + 1)
        m.d.comb += self.live.eq(age == self.latency)
        return m


class Fft(wiring.Component):
    """Streaming n-point forward DFT, X[k] = sum x[t] exp(-2 pi j k t / n), no scaling.

    stb_in is a clock enable: one sample per strobe, any pattern. sof_in marks sample 0 of a
    frame; it is needed once (frames then follow every n strobes) and may be repeated on every
    frame. Outputs: one bin per strobe, natural order, sof_out with bin 0, `latency` strobes after
    the matching input (with stb_in held high, exactly `latency` clocks). stb_out stays low until
    the first frame after the first sof_in has come out. Output width width + ceil(log2 n);
    values that would overflow it (only inputs near the corners of the complex square can) saturate.
    """

    def __init__(self, n, width=16, radices=None, pfa=True, guard=GUARD):
        self.n, self.width = n, width
        self.radices = radices or default_radices(n)
        assert reduce(lambda a, b: a * b, self.radices) == n
        self.pfa, self.guard = pfa, guard
        self.core = _Core(n, width, self.radices, pfa, guard)
        self.latency = self.core.latency
        ow = self.core.ow
        super().__init__({
            "i_in": In(signed(width)), "q_in": In(signed(width)), "stb_in": In(1), "sof_in": In(1),
            "i_out": Out(signed(ow)), "q_out": Out(signed(ow)), "stb_out": Out(1), "sof_out": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        core = self.core
        m.submodules.core = EnableInserter({"sync": self.stb_in})(core)
        m.d.comb += [core.i.eq(self.i_in), core.q.eq(self.q_in), core.sof.eq(self.sof_in & self.stb_in)]
        stb_d = Signal()
        m.d.sync += stb_d.eq(self.stb_in)
        m.d.comb += [
            self.i_out.eq(core.oi), self.q_out.eq(core.oq),
            self.stb_out.eq(stb_d & core.live),
            self.sof_out.eq(stb_d & core.live & core.osof),
        ]
        return m
