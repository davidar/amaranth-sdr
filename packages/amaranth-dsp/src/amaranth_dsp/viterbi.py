"""Soft-decision Viterbi decoder for the K = 7 rate-1/2 convolutional code (generators 133, 171 octal), the code of
IEEE 802.11 OFDM and 802.11b's successors. Sliding-window traceback, so frames of any length stream through.

Interface: `start` clears the decoder (taken while waiting for input or idle, i.e. from the clock after `done`); pairs of soft values (a, b) enter on a valid/ready handshake (a positive
soft value means coded bit 0; a punctured position is 0); `finish` (with `terminated`) ends the frame. Decoded
bits leave one per clock on bit/bit_stb, oldest first, and `done` pulses after the last one.

Arithmetic. Path metrics are `metric_width`-bit wrapping integers: a branch adds a +- b (the code bit 0 counting +1),
and every comparison takes the wrapped difference, which equals the exact one while the spread of the 64 metrics
stays below half the range (soft values of 8 bits keep it below 2^12). State 0 starts at 0, the others at -init.
Butterfly j: predecessors 2j and 2j+1 lead to states j (input bit 0) and j + 32 (input bit 1); the decision bit is
1 when the odd predecessor is strictly better (ties go to the even one).

Schedule. `lanes` butterflies per clock: 32 / lanes clocks of add-compare-select plus one clock to swap the metric
banks, per trellis step. Decisions (64 bits per step) go into a RAM of `depth` words. Once `window + out_len` steps
are stored beyond the last output, a traceback from state 0 runs back `window` steps unemitted and then emits the
`out_len` oldest undecided bits (one step per clock; inputs wait meanwhile). At `finish`, the traceback starts at
state 0 (terminated) or at the best state (the first maximum of the metrics relative to state 0's, found by a
64-clock scan) and emits everything not yet emitted. `viterbi_golden` is the bit-exact model.
"""
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

G0, G1 = 0o133, 0o171


def branch_outputs():
    """out[state][input] = (o0, o1) with +1 for code bit 0 and -1 for code bit 1 (register = input << 6 | state)."""
    out = []
    for st in range(64):
        row = []
        for b in range(2):
            reg = (b << 6) | st
            row.append((1 - 2 * (bin(reg & G0).count("1") & 1), 1 - 2 * (bin(reg & G1).count("1") & 1)))
        out.append(row)
    return out


OUTS = branch_outputs()


def _wrap(v, w):
    v &= (1 << w) - 1
    return v - (1 << w) if v & (1 << (w - 1)) else v


def viterbi_golden(soft, terminated=True, metric_width=16, init=4096, window=64, out_len=32):
    """Bit-exact model of Viterbi: soft = [a0, b0, a1, b1, ...]. Returns the list of decoded bits."""
    w = metric_width
    pm = [0] + [_wrap(-init, w)] * 63
    dec, out = [], []
    done = 0

    def traceback(st, n, skip, nout):
        bits = []
        for k in range(n - 1, n - 1 - skip - nout, -1):
            if k < n - skip:
                bits.append(st >> 5)
            st = 2 * (st & 31) + ((dec[k] >> st) & 1)
        out.extend(reversed(bits))
        return nout

    for i in range(len(soft) // 2):
        a, b = int(soft[2 * i]), int(soft[2 * i + 1])
        new = [0] * 64
        word = 0
        for j in range(32):
            for inp, s in ((0, j), (1, j + 32)):
                c0 = _wrap(pm[2 * j] + a * OUTS[2 * j][inp][0] + b * OUTS[2 * j][inp][1], w)
                c1 = _wrap(pm[2 * j + 1] + a * OUTS[2 * j + 1][inp][0] + b * OUTS[2 * j + 1][inp][1], w)
                if _wrap(c1 - c0, w) > 0:
                    new[s] = c1; word |= 1 << s
                else:
                    new[s] = c0
        pm = new
        dec.append(word)
        if len(dec) - done == window + out_len:
            done += traceback(0, len(dec), window, out_len)
    n = len(dec)
    st = 0
    if not terminated:
        best = None
        for s in range(64):
            d = _wrap(pm[s] - pm[0], w)
            if best is None or d > best:
                best, st = d, s
    traceback(st, n, 0, n - done)
    return out


class Viterbi(wiring.Component):
    def __init__(self, soft_width=8, metric_width=16, init=4096, lanes=8, window=64, out_len=32, depth=128,
                 count_width=17):
        assert 32 % lanes == 0 and window + out_len <= depth and depth & (depth - 1) == 0
        self.soft_width, self.metric_width, self.init = soft_width, metric_width, init
        self.lanes, self.window, self.out_len, self.depth = lanes, window, out_len, depth
        self.cw = count_width
        super().__init__({
            "start": In(1), "a": In(signed(soft_width)), "b": In(signed(soft_width)), "valid": In(1), "ready": Out(1),
            "finish": In(1), "terminated": In(1),
            "bit": Out(1), "bit_stb": Out(1), "done": Out(1), "busy": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        W, B = self.metric_width, self.lanes
        C = 32 // B
        cw = self.cw

        m.submodules.dec = dec = memory.Memory(shape=64, depth=self.depth, init=[])
        dwr = dec.write_port()
        drd = dec.read_port()
        m.submodules.rev = rev = memory.Memory(shape=1, depth=self.depth, init=[])
        rwr = rev.write_port()
        rrd = rev.read_port(domain="comb")

        old = [Signal(W, name=f"pm{s}") for s in range(64)]
        new_lo = [Signal(W, name=f"nlo{s}") for s in range(32)]
        new_hi = [Signal(W, name=f"nhi{s}") for s in range(32)]
        word = Signal(64)
        bm = Array([Signal(signed(W), name=f"bm{k}") for k in range(4)])   # index: (o0 == -1) << 1 | (o1 == -1)
        cyc = Signal(range(C + 1))
        n = Signal(cw)            # steps decoded
        upto = Signal(cw)         # steps whose bits are out
        k = Signal(cw)            # traceback step
        kstop = Signal(cw)        # traceback ends after step kstop
        emit_from = Signal(cw)    # steps < emit_from are captured
        st = Signal(6)
        nout = Signal(range(self.depth + 1))
        oi = Signal(range(self.depth + 1))
        fin_req = Signal(); term = Signal()
        best = Signal(signed(W)); bidx = Signal(6); scan = Signal(7)

        def wrapd(a, b):
            return (a - b)[:W].as_signed()

        m.d.comb += [self.ready.eq(0), self.bit_stb.eq(0), self.done.eq(0), dwr.en.eq(0), rwr.en.eq(0)]
        with m.If(self.finish):
            m.d.sync += [fin_req.eq(1), term.eq(self.terminated)]

        with m.FSM():
            with m.State("IDLE"):
                with m.If(self.start):
                    m.d.sync += [n.eq(0), upto.eq(0), fin_req.eq(0)]
                    m.d.sync += [old[0].eq(0)] + [old[s].eq((-self.init) & ((1 << W) - 1)) for s in range(1, 64)]
                    m.next = "WAIT"
            with m.State("WAIT"):
                m.d.comb += self.busy.eq(1)
                with m.If(self.start):
                    m.d.sync += [n.eq(0), upto.eq(0), fin_req.eq(0)]
                    m.d.sync += [old[0].eq(0)] + [old[s].eq((-self.init) & ((1 << W) - 1)) for s in range(1, 64)]
                with m.Elif(n - upto == self.window + self.out_len):
                    m.d.sync += [k.eq(n - 1), kstop.eq(upto), emit_from.eq(n - self.window), st.eq(0),
                                 nout.eq(self.out_len)]
                    m.next = "TB0"
                with m.Elif(fin_req & ~self.valid):
                    m.d.sync += [fin_req.eq(0), scan.eq(0), bidx.eq(0), best.eq(0)]
                    m.next = "FIN"
                with m.Else():
                    m.d.comb += self.ready.eq(1)
                    with m.If(self.valid):
                        a = self.a; b = self.b
                        m.d.sync += [bm[0].eq(a + b), bm[1].eq(a - b), bm[2].eq(-a + b), bm[3].eq(-a - b), cyc.eq(0)]
                        m.next = "ACS"
            with m.State("ACS"):
                m.d.comb += self.busy.eq(1)
                # lane l handles butterfly j = cyc * B + l: reads old[2l], old[2l+1] (the bank shifts by 2B a clock)
                for l in range(B):
                    p0, p1 = old[2 * l], old[2 * l + 1]
                    res = []
                    for inp in range(2):
                        def code(p):
                            # 2-bit branch index of predecessor p (= 2j or 2j+1) for this input, by cycle
                            sel = Signal(2, name=f"sel{l}_{inp}_{p}")
                            with m.Switch(cyc):
                                for c in range(C):
                                    j = c * B + l
                                    o = OUTS[2 * j + p][inp]
                                    with m.Case(c):
                                        m.d.comb += sel.eq(((o[0] < 0) << 1) | (o[1] < 0))
                            return sel
                        c0 = Signal(W, name=f"c0_{l}_{inp}"); c1 = Signal(W, name=f"c1_{l}_{inp}")
                        m.d.comb += [c0.eq(p0 + bm[code(0)]), c1.eq(p1 + bm[code(1)])]
                        d = Signal(name=f"d{l}_{inp}")
                        m.d.comb += d.eq(wrapd(c1, c0) > 0)
                        res.append((Mux(d, c1, c0), d))
                    # new states j (input 0) into new_lo, j + 32 into new_hi, shifting in B per clock
                    m.d.sync += [new_lo[32 - B + l].eq(res[0][0]), new_hi[32 - B + l].eq(res[1][0])]
                    with m.Switch(cyc):
                        for c in range(C):
                            with m.Case(c):
                                m.d.sync += [word[c * B + l].eq(res[0][1]), word[c * B + l + 32].eq(res[1][1])]
                m.d.sync += [new_lo[s].eq(new_lo[s + B]) for s in range(32 - B)]
                m.d.sync += [new_hi[s].eq(new_hi[s + B]) for s in range(32 - B)]
                m.d.sync += [old[s].eq(old[s + 2 * B]) for s in range(64 - 2 * B)]
                m.d.sync += cyc.eq(cyc + 1)
                with m.If(cyc == C - 1):
                    m.next = "SWAP"
            with m.State("SWAP"):
                m.d.comb += self.busy.eq(1)
                m.d.sync += [old[s].eq(new_lo[s]) for s in range(32)] + [old[32 + s].eq(new_hi[s]) for s in range(32)]
                m.d.comb += [dwr.addr.eq(n), dwr.data.eq(word), dwr.en.eq(1)]
                m.d.sync += n.eq(n + 1)
                m.next = "WAIT"
            with m.State("FIN"):
                # best state: scan old[0] while rotating the bank by one (metrics relative to state 0's)
                m.d.comb += self.busy.eq(1)
                with m.If(term):
                    m.d.sync += [k.eq(n - 1), kstop.eq(upto), emit_from.eq(n), st.eq(0), nout.eq(n - upto)]
                    m.next = "TB0"
                with m.Else():
                    ref = Signal(W)
                    with m.If(scan == 0):
                        m.d.sync += ref.eq(old[0])
                    rel = Signal(signed(W))
                    m.d.comb += rel.eq(wrapd(old[0], Mux(scan == 0, old[0], ref)))
                    with m.If((scan == 0) | (rel > best)):
                        m.d.sync += [best.eq(rel), bidx.eq(scan[:6])]
                    m.d.sync += [old[s].eq(old[s + 1]) for s in range(63)] + [old[63].eq(old[0])]
                    m.d.sync += scan.eq(scan + 1)
                    with m.If(scan == 63):
                        m.d.sync += [k.eq(n - 1), kstop.eq(upto), emit_from.eq(n), nout.eq(n - upto)]
                        m.next = "FINB"
            with m.State("FINB"):
                m.d.comb += self.busy.eq(1)
                m.d.sync += st.eq(bidx)
                m.next = "TB0"
            with m.State("TB0"):
                # read decision word k; the state's bit selects as it arrives (address does not depend on st)
                m.d.comb += self.busy.eq(1)
                m.d.comb += drd.addr.eq(k)
                with m.If(n == upto):           # nothing to trace (an empty frame)
                    m.next = "OUT"
                    m.d.sync += oi.eq(0)
                with m.Else():
                    m.next = "TB"
                    m.d.sync += k.eq(k - 1)
            with m.State("TB"):
                m.d.comb += self.busy.eq(1)
                cur = Signal(cw)
                m.d.comb += cur.eq(k + 1)                   # step whose word is on drd.data now
                m.d.comb += drd.addr.eq(k)
                with m.If(cur < emit_from):
                    m.d.comb += [rwr.addr.eq(cur - kstop), rwr.data.eq(st[5]), rwr.en.eq(1)]
                bit = drd.data.bit_select(st, 1)
                m.d.sync += st.eq(Cat(bit, st[:5]))
                m.d.sync += k.eq(k - 1)
                with m.If(cur == kstop):
                    m.d.sync += [oi.eq(0), upto.eq(upto + nout)]
                    m.next = "OUT"
            with m.State("OUT"):
                m.d.comb += self.busy.eq(1)
                with m.If(oi == nout):
                    with m.If(emit_from == n):      # the final traceback
                        m.d.comb += self.done.eq(1)
                        m.next = "IDLE"
                    with m.Else():
                        m.next = "WAIT"
                with m.Else():
                    m.d.comb += [rrd.addr.eq(oi), self.bit.eq(rrd.data), self.bit_stb.eq(1)]
                    m.d.sync += oi.eq(oi + 1)
        return m
