"""ViterbiRt: the K = 7 rate-1/2 soft Viterbi decoder of the AP receiver (aprx.py), bit-exact to
amaranth_dsp.viterbi.viterbi_golden(soft, terminated=True, 16, 4096, window=64, out_len=64) and to
aprx_fixed.viterbi.

Why not amaranth_dsp.viterbi.Viterbi: that block stops taking input while it traces back (one clock per step,
window + out_len steps per out_len bits) and needs 2 clocks of add-compare-select per step even at 32 lanes, about
4 clocks per decoded bit; 54 Mbit/s needs 216 bits per 480-clock OFDM symbol. Here the 64 add-compare-selects run
in one clock (one trellis step per clock) and the traceback runs beside them on the second port of the decision
RAM, so input stalls only when a traceback is still running as the next one becomes due: sustained rate one bit per
two clocks (the traceback reads 128 steps per 64 bits), 432 clocks for a 54 Mbit/s symbol.

Same arithmetic as viterbi_golden: 16-bit wrapping path metrics, state 0 starts at 0 and the others at -4096, a
branch adds +-a +-b (code bit 0 counts +1), decision bit 1 when the odd predecessor is strictly better. A traceback
from state 0 starts each time 128 steps beyond the last emitted bit are stored; it walks back 64 steps and emits
the 64 oldest undecided bits. `finish` waits for every step and traceback, then traces back from state 0 (the frame
is terminated by its tail bits) and emits the rest. Bits leave in order on bit/bit_stb; `done` pulses after the last.
Bits are written into a 512-entry bit RAM by step index and read out in order once a traceback has completed them.
"""
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from amaranth_dsp.viterbi import OUTS

W = 16
INIT = 4096
WIN, OUTL = 64, 64
DEC_D = 256
OUT_D = 512
CW = 17                      # step counters (a frame has at most 16 + 8 x 4095 + 6 = 32782 steps)


class ViterbiRt(wiring.Component):
    def __init__(self, soft_width=8):
        self.sw = soft_width
        super().__init__({
            "start": In(1), "a": In(signed(soft_width)), "b": In(signed(soft_width)), "valid": In(1), "ready": Out(1),
            "finish": In(1),
            "bit": Out(1), "bit_stb": Out(1), "done": Out(1), "busy": Out(1),
            "n": Out(CW),            # steps taken (observation)
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.dec = dec = memory.Memory(shape=64, depth=DEC_D, init=[])
        dw = dec.write_port(); dr = dec.read_port()
        m.submodules.obits = ob = memory.Memory(shape=1, depth=OUT_D, init=[])
        ow = ob.write_port(); orp = ob.read_port()

        pm = [Signal(W, name=f"pm{s}") for s in range(64)]
        A = Signal(signed(self.sw)); B = Signal(signed(self.sw)); av = Signal()
        n = Signal(CW)                       # steps done by the ACS
        trig = Signal(CW)                    # bits emitted once all triggered chunks are done (= next chunk's base)
        pend = Signal(); pend_n = Signal(CW)                 # a chunk waiting for the traceback unit
        tb_act = Signal(); tb_k = Signal(CW); tb_stop = Signal(CW); tb_emit = Signal(CW); tb_end = Signal(CW)
        tb_rv = Signal(); tb_kd = Signal(CW); tb_last = Signal(); st = Signal(6)
        avail = Signal(CW)                   # bits [0, avail) are in the bit RAM
        rd = Signal(CW); rd_v = Signal()
        fin = Signal(); final = Signal(); final_done = Signal()

        def wrapd(x, y):
            return (x - y)[:W].as_signed()

        # ---------------------------------------------------------------- input / ACS
        nxt_trig = (n + 1)[:CW] == (trig + WIN + OUTL)[:CW]                 # this step completes a chunk
        room = ((n - trig)[:CW] < DEC_D - 8) & ((n - rd)[:CW] < OUT_D - 8)
        acs_go = Signal()
        m.d.comb += acs_go.eq(av & ~(nxt_trig & pend) & room)
        m.d.comb += self.ready.eq((~av | acs_go) & ~fin & ~self.start)
        with m.If(self.valid & self.ready):
            m.d.sync += [A.eq(self.a), B.eq(self.b), av.eq(1)]
        with m.Elif(acs_go):
            m.d.sync += av.eq(0)
        bm = {}
        for o0 in (1, -1):
            for o1 in (1, -1):
                bm[(o0, o1)] = Signal(signed(W), name=f"bm{o0 + 1}{o1 + 1}")
                m.d.comb += bm[(o0, o1)].eq((A if o0 > 0 else -A) + (B if o1 > 0 else -B))
        word = Signal(64)
        new = [Signal(W, name=f"nw{s}") for s in range(64)]
        for j in range(32):
            for inp, s in ((0, j), (1, j + 32)):
                c0 = Signal(W, name=f"c0_{s}"); c1 = Signal(W, name=f"c1_{s}")
                m.d.comb += [c0.eq(pm[2 * j] + bm[OUTS[2 * j][inp]]), c1.eq(pm[2 * j + 1] + bm[OUTS[2 * j + 1][inp]])]
                d = wrapd(c1, c0) > 0
                m.d.comb += [word[s].eq(d), new[s].eq(Mux(d, c1, c0))]
        m.d.comb += [dw.addr.eq(n[:8]), dw.data.eq(word), dw.en.eq(acs_go)]
        with m.If(acs_go):
            m.d.sync += [p.eq(q) for p, q in zip(pm, new)]
            m.d.sync += n.eq(n + 1)
            with m.If(nxt_trig):
                m.d.sync += [pend.eq(1), pend_n.eq(n + 1), trig.eq(trig + OUTL)]

        # ---------------------------------------------------------------- traceback
        # issue address k each clock; data for k arrives next clock with tb_rv; st follows
        m.d.sync += tb_rv.eq(0)
        start_tb = Signal()
        m.d.comb += start_tb.eq(~tb_act & ~tb_rv & (pend | (fin & ~av & ~final & ~final_done)))
        with m.If(start_tb):
            with m.If(pend):
                # chunk ending at pend_n: steps pend_n-1 .. pend_n-128, emit those < pend_n - 64
                m.d.sync += [tb_act.eq(1), tb_k.eq(pend_n - 1), tb_stop.eq(pend_n - (WIN + OUTL)),
                             tb_emit.eq(pend_n - WIN), tb_end.eq(pend_n - WIN), pend.eq(0), st.eq(0)]
            with m.Else():
                with m.If(n == avail):
                    m.d.sync += final_done.eq(1)
                with m.Else():
                    m.d.sync += [tb_act.eq(1), tb_k.eq(n - 1), tb_stop.eq(avail), tb_emit.eq(n), tb_end.eq(n),
                                 final.eq(1), st.eq(0)]
        with m.If(tb_act):
            m.d.comb += dr.addr.eq(tb_k[:8])
            m.d.sync += [tb_rv.eq(1), tb_kd.eq(tb_k), tb_last.eq(tb_k == tb_stop), tb_k.eq(tb_k - 1)]
            with m.If(tb_k == tb_stop):
                m.d.sync += tb_act.eq(0)
        m.d.comb += [ow.en.eq(0), ow.addr.eq(tb_kd[:9]), ow.data.eq(st[5])]
        with m.If(tb_rv):
            m.d.comb += ow.en.eq(tb_kd < tb_emit)
            m.d.sync += st.eq(Cat(dr.data.bit_select(st, 1), st[:5]))
            with m.If(tb_last):
                m.d.sync += avail.eq(tb_end)
                with m.If(final):
                    m.d.sync += [final.eq(0), final_done.eq(1)]

        # ---------------------------------------------------------------- in-order output
        m.d.comb += [orp.addr.eq(rd[:9]), self.bit.eq(orp.data), self.bit_stb.eq(rd_v), self.done.eq(0)]
        with m.If(rd != avail):
            m.d.sync += [rd.eq(rd + 1), rd_v.eq(1)]
        with m.Else():
            m.d.sync += rd_v.eq(0)
        with m.If(fin & final_done & (rd == avail) & ~rd_v):
            m.d.comb += self.done.eq(1)
            m.d.sync += [fin.eq(0), final_done.eq(0)]
        with m.If(self.finish):
            m.d.sync += fin.eq(1)
        m.d.comb += [self.busy.eq(fin | av | tb_act | pend), self.n.eq(n)]
        with m.If(self.start):
            m.d.sync += [p.eq(0 if s == 0 else (-INIT) & 0xFFFF) for s, p in enumerate(pm)]
            m.d.sync += [n.eq(0), trig.eq(0), pend.eq(0), tb_act.eq(0), avail.eq(0), rd.eq(0), rd_v.eq(0), fin.eq(0),
                         final.eq(0), final_done.eq(0), av.eq(0)]
        return m
