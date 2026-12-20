"""Streaming half of the Wi-Fi CSI receiver (WIFI_NOTES "Gateware plan"): mixer, third-band decimator, rail bits,
STF detector with noise floor, candidate FIFO, and the writes into the sample buffer and the rail RAM.

Everything here runs on every sample and is bit-exact to fixed.py (mix, decimate, rails, detector).
Input: 60 MS/s 12-bit I/Q with a strobe every second clock of 120 MHz (never closer). One 20 MS/s output every
6 clocks; the detector's pipeline is 9 clocks deep and registered at every stage.

Index conventions (fixed.py): y[N] is the N-th decimator output from reset; the rail bit of N covers input samples
3N .. 3N+2; candidate t = N - 94 for a run of 32 good samples ending at N; its 64-term C sum is taken at N + 40.
Indices are 24-bit and wrap (0.84 s at 20 MS/s); every comparison is a signed 24-bit difference.

Fixed-point widths (the bounds are those of the 16-bit y):
  y: 16 bits (mixer: 12-bit ADC x 65535 >> 13 is below 23171, FIR DC gain 1, saturated).
  prod = y[N-16] conj(y[N]): 33 bits signed; pw = |y|^2 <= 2^31: 32 bits unsigned.
  C, P: 48-term sums: 39 / 38 bits. C64: 64-term sum of C: 45 bits.
  metric: P normalised to 17 bits (shift sh = max(0, bitlen(P) - 17)), C shifted alike and clamped to +-(2^17 - 1);
          25 |C|^2 > 16 P^2 on those (36-bit squares, 41-bit sums).
  floor: min of P over each 16384-sample block; floor = min of the last 8 complete blocks (block 0 excluded);
         power: 8 P > K floor (K 8 bits, cfg).
"""
from amaranth import *
from amaranth.lib import wiring, memory, fifo
from amaranth.lib.wiring import In, Out

from amaranth_dsp.nco import NcoMix
from amaranth_dsp.decimfir import DecimFir

from . import fixed as fx

IDX = 24                     # index width (20 MS/s samples)
SB_BITS = 13                 # sample buffer: 8192 entries
RAIL_WBITS = 12              # rail RAM: 4096 words of 32 bits = 2^17 samples
CW, PW = 39, 38              # C (signed), P (unsigned) widths
C64W = 45
CAND_W = IDX + 2 * C64W


def bitlen(m, v, width, name):
    """Comb: number of significant bits of unsigned v (0 for 0)."""
    bl = Signal(range(width + 1), name=name)
    for i in range(width):
        with m.If(v[i]):
            m.d.comb += bl.eq(i + 1)
    return bl


class WifiFront(wiring.Component):
    def __init__(self, block=fx.FLOOR_BLOCK, nblk=fx.FLOOR_NBLK, cand_depth=16, thr_port=False):
        # thr_port: the metric threshold becomes 25 |C|^2 > (P^2 << thr_sh) with thr_sh an input (the AP receiver,
        # aprx.py, runs it at 2 = |C|/P > 0.4); without it the comparison is the fixed 16 P^2 of fixed.py (netlist unchanged)
        self.block, self.nblk, self.thr_port = block, nblk, thr_port
        assert block & (block - 1) == 0
        self.cand_depth = cand_depth
        super().__init__({
            "i_in": In(signed(12)), "q_in": In(signed(12)), "stb_in": In(1),
            "inc": In(32), "floor_k": In(8),
            # sample buffer / rail RAM write ports (the memories live in WifiCsi)
            "sb_addr": Out(SB_BITS), "sb_data": Out(32), "sb_en": Out(1),
            "rr_addr": Out(RAIL_WBITS), "rr_data": Out(32), "rr_en": Out(1),
            "yn": Out(IDX),          # y samples written so far
            "rn": Out(IDX),          # rail bits written so far (whole words only)
            # candidates
            "cand": Out(CAND_W), "cand_valid": Out(1), "cand_ready": In(1),
            "cand_drops": Out(16),
            # observation (tests)
            "y_i": Out(signed(16)), "y_q": Out(signed(16)), "y_stb": Out(1),
            "good": Out(1), "good_stb": Out(1),
            **({"thr_sh": In(3), "p_now": Out(PW), "p_stb": Out(1)} if thr_port else {}),
        })

    def elaborate(self, platform):
        m = Module()

        # ---- mixer and decimator
        m.submodules.mix = mix = NcoMix(12, 16, fx.MIX_DROP, -1, False, False)
        m.d.comb += [mix.i_in.eq(self.i_in), mix.q_in.eq(self.q_in), mix.stb_in.eq(self.stb_in), mix.inc.eq(self.inc)]
        m.submodules.dec = dec = DecimFir([int(h) for h in fx.DEC_H], 3, 16, 16, fx.DEC_SCALE, period=2)
        m.d.comb += [dec.i_in.eq(mix.i), dec.q_in.eq(mix.q), dec.stb_in.eq(mix.stb)]
        m.d.comb += [self.y_i.eq(dec.i), self.y_q.eq(dec.q), self.y_stb.eq(dec.stb)]

        # ---- rail bits: |v| >= 2047 on either rail, OR of three inputs per 20 MS/s index; whole words to the RAM
        ph3 = Signal(2); racc = Signal(); rword = Signal(32); rn = Signal(IDX)
        hit = (self.i_in >= fx.RAIL) | (self.i_in <= -fx.RAIL) | (self.q_in >= fx.RAIL) | (self.q_in <= -fx.RAIL)
        m.d.comb += [self.rr_en.eq(0), self.rn.eq(Cat(C(0, 5), rn[5:]))]
        with m.If(self.stb_in):
            with m.If(ph3 == 2):
                bit = racc | hit
                m.d.sync += [ph3.eq(0), racc.eq(0), rword.eq(Cat(rword[1:], bit)), rn.eq(rn + 1)]
                with m.If(rn[:5] == 31):
                    m.d.comb += [self.rr_en.eq(1), self.rr_addr.eq(rn[5:5 + RAIL_WBITS]),
                                 self.rr_data.eq(Cat(rword[1:], bit))]
            with m.Else():
                m.d.sync += [ph3.eq(ph3 + 1), racc.eq(racc | hit)]

        # ---- sample buffer write
        yn = Signal(IDX)
        m.d.comb += [self.sb_en.eq(dec.stb), self.sb_addr.eq(yn[:SB_BITS]), self.sb_data.eq(Cat(dec.i, dec.q)),
                     self.yn.eq(yn)]
        with m.If(dec.stb):
            m.d.sync += yn.eq(yn + 1)

        # ---- detector pipeline (one sample every 6 clocks; stage k registered on v[k])
        v = Signal(10)
        m.d.sync += v.eq(Cat(dec.stb, v[:-1]))
        N = [Signal(IDX, name=f"N{k}") for k in range(10)]
        m.d.sync += N[0].eq(yn)
        for k in range(1, 10):
            m.d.sync += N[k].eq(N[k - 1])
        # stage 0: y and y[N-16]
        y0r = Signal(signed(16)); y0i = Signal(signed(16))
        dl_r = [Signal(signed(16), name=f"dlr{k}") for k in range(fx.LAG)]
        dl_i = [Signal(signed(16), name=f"dli{k}") for k in range(fx.LAG)]
        with m.If(dec.stb):
            m.d.sync += [y0r.eq(dec.i), y0i.eq(dec.q), dl_r[0].eq(dec.i), dl_i[0].eq(dec.q)]
            m.d.sync += [dl_r[k].eq(dl_r[k - 1]) for k in range(1, fx.LAG)]
            m.d.sync += [dl_i[k].eq(dl_i[k - 1]) for k in range(1, fx.LAG)]
        d0r = Signal(signed(16)); d0i = Signal(signed(16))
        with m.If(dec.stb):
            m.d.sync += [d0r.eq(dl_r[fx.LAG - 1]), d0i.eq(dl_i[fx.LAG - 1])]
        # stage 1: six products
        p_rr = Signal(signed(32)); p_ii = Signal(signed(32)); p_ir = Signal(signed(32)); p_ri = Signal(signed(32))
        q_rr = Signal(signed(32)); q_ii = Signal(signed(32))
        with m.If(v[0]):
            m.d.sync += [p_rr.eq(d0r * y0r), p_ii.eq(d0i * y0i), p_ir.eq(d0i * y0r), p_ri.eq(d0r * y0i),
                         q_rr.eq(y0r * y0r), q_ii.eq(y0i * y0i)]
        # stage 2: prod, pw; delay RAM read address for N - 48
        pre = Signal(signed(33)); pim = Signal(signed(33)); pw = Signal(32)
        with m.If(v[1]):
            m.d.sync += [pre.eq(p_rr + p_ii), pim.eq(p_ir - p_ri), pw.eq(q_rr + q_ii)]
        m.submodules.dl48 = dl48 = memory.Memory(shape=33 + 33 + 32, depth=64, init=[])
        d48w = dl48.write_port(); d48r = dl48.read_port(domain="sync")
        m.d.comb += [d48r.addr.eq(N[1][:6] - fx.WIN), d48r.en.eq(v[1])]
        # stage 3: moving sums (the RAM's word from before reset is ignored until 48 samples have passed)
        Cr = Signal(signed(CW)); Ci = Signal(signed(CW)); P = Signal(PW)
        fill48 = Signal(range(fx.WIN + 1))
        m.d.comb += [d48w.addr.eq(N[2][:6]), d48w.data.eq(Cat(pre, pim, pw)), d48w.en.eq(v[2])]
        old_r = Signal(signed(33)); old_i = Signal(signed(33)); old_p = Signal(32)
        m.d.comb += [old_r.eq(Mux(fill48 == fx.WIN, d48r.data[0:33].as_signed(), 0)),
                     old_i.eq(Mux(fill48 == fx.WIN, d48r.data[33:66].as_signed(), 0)),
                     old_p.eq(Mux(fill48 == fx.WIN, d48r.data[66:98], 0))]
        with m.If(v[2]):
            m.d.sync += [Cr.eq(Cr + pre - old_r), Ci.eq(Ci + pim - old_i), P.eq(P + pw - old_p)]
            with m.If(fill48 != fx.WIN):
                m.d.sync += fill48.eq(fill48 + 1)
        # C64 (stage 4): 64-term sum of C
        m.submodules.dl64 = dl64 = memory.Memory(shape=2 * CW, depth=64, init=[])
        d64w = dl64.write_port(); d64r = dl64.read_port(domain="sync")
        m.d.comb += [d64r.addr.eq(N[2][:6]), d64r.en.eq(v[2])]          # word written 64 samples ago
        m.d.comb += [d64w.addr.eq(N[3][:6]), d64w.data.eq(Cat(Cr, Ci)), d64w.en.eq(v[3])]
        C64r = Signal(signed(C64W)); C64i = Signal(signed(C64W))
        fill64 = Signal(range(65))
        with m.If(v[3]):
            o64r = Mux(fill64 == 64, d64r.data[0:CW].as_signed(), 0)
            o64i = Mux(fill64 == 64, d64r.data[CW:2 * CW].as_signed(), 0)
            m.d.sync += [C64r.eq(C64r + Cr - o64r), C64i.eq(C64i + Ci - o64i)]
            with m.If(fill64 != 64):
                m.d.sync += fill64.eq(fill64 + 1)
        # stage 4: normalisation shift sh = max(0, bitlen(P) - 17)
        blP = bitlen(m, P, PW, "blP")
        sh = Signal(range(PW + 1)); P4 = Signal(PW); C4r = Signal(signed(CW)); C4i = Signal(signed(CW))
        with m.If(v[3]):
            m.d.sync += [sh.eq(Mux(blP > fx.DET_NORM, blP - fx.DET_NORM, 0)), P4.eq(P), C4r.eq(Cr), C4i.eq(Ci)]
        # stage 5: shifted and clamped
        lim = (1 << 17) - 1
        ps = Signal(18); csr = Signal(signed(18)); csi = Signal(signed(18))
        with m.If(v[4]):
            sr = (C4r >> sh); si = (C4i >> sh)
            m.d.sync += [ps.eq(P4 >> sh),
                         csr.eq(Mux(sr > lim, lim, Mux(sr < -lim, -lim, sr))),
                         csi.eq(Mux(si > lim, lim, Mux(si < -lim, -lim, si)))]
        # stage 6: squares
        a2 = Signal(36); b2 = Signal(36); p2 = Signal(36)
        with m.If(v[5]):
            m.d.sync += [a2.eq(csr * csr), b2.eq(csi * csi), p2.eq(ps * ps)]
        # stage 7: metric
        metric = Signal()
        with m.If(v[6]):
            s = Signal(37)
            m.d.comb += s.eq(a2 + b2)
            if self.thr_port:
                m.d.sync += metric.eq(((s << 4) + (s << 3) + s) > (p2 << self.thr_sh))
            else:
                m.d.sync += metric.eq(((s << 4) + (s << 3) + s) > (p2 << 4))

        if self.thr_port:                    # the 48-sample power for energy detection (CCA)
            m.d.comb += [self.p_now.eq(P4), self.p_stb.eq(v[4])]
        # noise floor (runs on stage 4's P = P4 and index N[4])
        bmin = Signal(PW); hist = [Signal(PW, name=f"hist{k}") for k in range(self.nblk)]
        nblk_done = Signal(range(self.nblk + 2))
        floor = Signal(PW); floor_ok = Signal()
        bb = self.block.bit_length() - 1
        endblk = Signal()
        m.d.comb += endblk.eq(N[4][:bb] == self.block - 1)
        cand_min = Mux((N[4][:bb] == 0) | (P4 < bmin), P4, bmin)
        tree1 = [Signal(PW, name=f"fm1_{k}") for k in range((self.nblk + 1) // 2)]
        upd = Signal(2)
        m.d.sync += upd.eq(Cat(0, upd[0]))
        with m.If(v[4]):
            m.d.sync += bmin.eq(cand_min)
            with m.If(endblk):
                with m.If(nblk_done != 0):          # block 0 is never part of the floor
                    m.d.sync += [hist[0].eq(cand_min)] + [hist[k].eq(hist[k - 1]) for k in range(1, self.nblk)]
                    m.d.sync += upd.eq(Cat(1, 0))
                with m.If(nblk_done != self.nblk + 1):
                    m.d.sync += nblk_done.eq(nblk_done + 1)
        # min over the history, two registered levels (ready long before the next block's first sample)
        with m.If(upd[0]):
            for k in range(len(tree1)):
                a = hist[2 * k]; b = hist[2 * k + 1] if 2 * k + 1 < self.nblk else hist[2 * k]
                m.d.sync += tree1[k].eq(Mux(a < b, a, b))
        with m.If(upd[1]):
            red = tree1[0]
            for t in tree1[1:]:
                red = Mux(t < red, t, red)
            m.d.sync += [floor.eq(red), floor_ok.eq(nblk_done == self.nblk + 1)]
        # power (stage 5..7): 8 P > K floor, aligned with the metric
        power5 = Signal(); power6 = Signal(); power7 = Signal()
        with m.If(v[4]):
            m.d.sync += power5.eq(floor_ok & ((P4 << 3) > floor * self.floor_k))
        with m.If(v[5]):
            m.d.sync += power6.eq(power5)
        with m.If(v[6]):
            m.d.sync += power7.eq(power6)
        # stage 8: run of good samples -> candidate t = N - 94, C64 due at N + 40
        good = Signal(); run = Signal(range(fx.HOLD + 2))
        m.d.comb += [good.eq(metric & power7), self.good.eq(good), self.good_stb.eq(v[7])]
        pend = [Signal(name=f"pend{k}") for k in range(2)]
        pt = [Signal(IDX, name=f"pt{k}") for k in range(2)]
        pdue = [Signal(IDX, name=f"pdue{k}") for k in range(2)]
        trig = Signal(); trig_t = Signal(IDX); trig_due = Signal(IDX)
        m.d.comb += trig.eq(0)
        with m.If(v[7]):
            with m.If(good):
                with m.If(run != fx.HOLD + 1):
                    m.d.sync += run.eq(run + 1)
                with m.If(run == fx.HOLD - 1):
                    m.d.comb += [trig.eq(1), trig_t.eq(N[7] - 94), trig_due.eq(N[7] + fx.CFO_DELAY)]
            with m.Else():
                m.d.sync += run.eq(0)
        # candidate FIFO; a candidate is pushed when stage 4 reaches its due index (C64 of that index is in C64r/i)
        m.submodules.cf = cf = fifo.SyncFIFO(width=CAND_W, depth=self.cand_depth)
        drops = Signal(16)
        m.d.comb += [self.cand.eq(cf.r_data), self.cand_valid.eq(cf.r_rdy), cf.r_en.eq(self.cand_ready),
                     self.cand_drops.eq(drops), cf.w_en.eq(0)]
        due_now = [Signal(name=f"due{k}") for k in range(2)]
        for k in range(2):
            m.d.comb += due_now[k].eq(pend[k] & v[4] & (N[4] == pdue[k]))
        with m.If(due_now[0] | due_now[1]):
            k_t = Mux(due_now[0], pt[0], pt[1])
            m.d.comb += [cf.w_data.eq(Cat(k_t, C64r, C64i)), cf.w_en.eq(1)]
            with m.If(~cf.w_rdy):
                m.d.sync += drops.eq(drops + 1)
        for k in range(2):
            with m.If(due_now[k]):
                m.d.sync += pend[k].eq(0)
        with m.If(trig):
            with m.If(~pend[0] | due_now[0]):
                m.d.sync += [pend[0].eq(1), pt[0].eq(trig_t), pdue[0].eq(trig_due)]
            with m.Else():
                m.d.sync += [pend[1].eq(1), pt[1].eq(trig_t), pdue[1].eq(trig_due)]
        return m
