"""BLE LE 1M GFSK receiver: 4 MS/s complex in, dewhitened PDU bytes out with CRC check.

Structure (one clock domain; needs >= 27 clocks between input strobes; the Ddc gives 30):

  1. Iterative vectoring CORDIC (12 iterations, two clocks each): phase phi[n] (16 bit, pi = 0x8000)
     and magnitude. Amplitude-independent, so no AGC is needed across -30..-3 dBFS.
  2. Symbol-integrated discriminator s[n] = (phi[n] - phi[n-4]) >> 4: the phase advance over one
     symbol (+-pi/2 for h = 0.5 -> +-1024 in s units for a run of equal bits; the alternating
     preamble reaches about +-570 after the Gaussian filter). Carrier offset shows up as a DC level
     (150 kHz -> 614). Phase wraps cancel in 16-bit arithmetic.
  3. s[n] goes into a 256 x 12 ring RAM. After every sample a serial correlator reads the 40 symbol
     taps of preamble + access address (two read ports, 20 reads; one bubble) at that sample phase:
       P   = sum of the 8 preamble taps          -> DC estimate d = P / 8 (the preamble is balanced)
       Cp  = preamble taps correlated with +-1    (alternation energy)
       Caa = AA taps minus d, correlated with +-1 (soft AA match)
       err = AA bits mis-sliced against d         (hard AA match)
     A candidate needs err <= hmax, Cp >= cp_min and Caa >= caa_min. The best Caa + Cp among the
     first qualifying sample and the next two picks the symbol timing (one of four phases) and d.
     The correlator is pipelined so that no stage holds more than one adder plus a small mux:
     address counters, AA bits from a local shift register, RAM -> A -> B1 (s - d, both signs) ->
     B2 (pair sum, bit errors) -> accumulate -> thresholds -> compare with best -> commit.
  4. After sync: one sample in four is sliced against d (no timing or DC tracking within a packet;
     a 255-byte PDU at 50 ppm drifts 0.4 samples), dewhitened, assembled LSB first, and run through
     the CRC-24; the length byte sets where the CRC starts.

`rx_model` in model.py is this algorithm step for step; tests compare the two. What step 4 has to do with the
sliced bits, and what `abort` does, is specified in spec/Link.md (Cryptol), and proved of this block for every
bit stream, sync timing and use of `abort` (formal/, `blerx_link`).
"""
import math

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from amaranth_dsp.logenc import log_encode
from .model import CORDIC_ITERS, CORDIC_ATAN

AA_ADV = 0x8E89BED6


class BleRx(wiring.Component):
    def __init__(self, hmax=4, cp_min=1600, caa_min=9000):
        self.hmax = hmax
        self.cp_min = cp_min
        self.caa_min = caa_min
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
            "access_address": In(32, init=AA_ADV),
            "channel_index": In(6, init=37),
            "crc_init": In(24, init=0x555555),
            "data": Out(8), "stb": Out(1),
            "sof": Out(1), "eof": Out(1), "crc_ok": Out(1),
            "rssi": Out(16),
            "abort": In(1),      # give up on the frame being received: back to sync search at once, no eof after this clock
            # For other GFSK framings (framer.py): the sliced bits after a sync, before dewhitening, and `raw`, which
            # keeps this block from ending the frame by BLE's length byte (it then runs until `abort`; data / stb /
            # eof / crc_ok mean nothing meanwhile). With `raw` low the block is the BLE receiver described above.
            "raw": In(1), "bit": Out(1), "bit_stb": Out(1),
        })

    def elaborate(self, platform):
        m = Module()

        # ---------------------------------------------------------------- 1. CORDIC
        W = 20
        cx = Signal(signed(W)); cy = Signal(signed(W)); cz = Signal(16)
        cit = Signal(range(CORDIC_ITERS)); crun = Signal(); cdone = Signal()
        atan = Array(Const(a, 16) for a in CORDIC_ATAN)
        xi = Signal(signed(W)); yi = Signal(signed(W))
        m.d.comb += [xi.eq(self.i_in << 2), yi.eq(self.q_in << 2)]
        xs = Signal(signed(W)); ys = Signal(signed(W)); at = Signal(16); up = Signal(); chalf = Signal()
        m.d.sync += cdone.eq(0)
        with m.If(self.stb_in):
            neg = self.i_in[-1]
            m.d.sync += [
                cx.eq(Mux(neg, -xi, xi)), cy.eq(Mux(neg, -yi, yi)), cz.eq(Mux(neg, 0x8000, 0)),
                cit.eq(0), crun.eq(1), chalf.eq(0),
            ]
        with m.Elif(crun):
            # two clocks per iteration: (1) barrel shifts and direction registered, (2) add/sub
            m.d.sync += chalf.eq(~chalf)
            with m.If(~chalf):
                m.d.sync += [xs.eq(cx >> cit), ys.eq(cy >> cit), at.eq(atan[cit]), up.eq(~cy[-1])]
            with m.Else():
                with m.If(up):
                    m.d.sync += [cx.eq(cx + ys), cy.eq(cy - xs), cz.eq(cz + at)]
                with m.Else():
                    m.d.sync += [cx.eq(cx - ys), cy.eq(cy + xs), cz.eq(cz - at)]
                m.d.sync += cit.eq(cit + 1)
                with m.If(cit == CORDIC_ITERS - 1):
                    m.d.sync += [crun.eq(0), cdone.eq(1)]

        # ---------------------------------------------------------------- 2. discriminator, rssi
        hist = [Signal(16, name=f"ph{k}") for k in range(4)]
        s = Signal(signed(12)); swr = Signal()
        f4 = Signal(signed(16))
        m.d.comb += f4.eq((cz - hist[3])[:16])
        ema = Signal(signed(22)); ediff = Signal(signed(22)); swr1 = Signal()      # EMA of the magnitude, alpha 1/16
        m.d.sync += [swr.eq(0), swr1.eq(swr)]
        with m.If(cdone):
            m.d.sync += [hist[0].eq(cz)] + [hist[k].eq(hist[k - 1]) for k in range(1, 4)]
            m.d.sync += [s.eq(f4 >> 4), swr.eq(1), ediff.eq(cx - ema)]
        with m.If(swr):
            m.d.sync += ema.eq(ema + (ediff >> 4))       # current sample included from swr + 1

        # ---------------------------------------------------------------- 3. correlator
        m.submodules.mem = mem = memory.Memory(shape=signed(12), depth=256, init=[])
        wp = mem.write_port()
        rda = mem.read_port(domain="sync")
        rdb = mem.read_port(domain="sync")
        wptr = Signal(8); newest = Signal(8)
        m.d.comb += [wp.addr.eq(wptr), wp.data.eq(s), wp.en.eq(swr)]

        searching = Signal(init=1)        # mode: 1 = looking for a packet, 0 = receiving bits
        # Configuration is registered locally: it comes from a far-away register in the top level.
        aa = Signal(32, init=AA_ADV); chn = Signal(6, init=37); ci = Signal(24, init=0x555555)
        m.d.sync += [aa.eq(self.access_address), chn.eq(self.channel_index), ci.eq(self.crc_init)]
        raw = Signal()
        m.d.sync += raw.eq(self.raw)
        a0 = aa[0]

        k = Signal(range(21)); run = Signal(); valid_run = Signal()
        P = Signal(signed(16)); Cp = Signal(signed(17)); Caa = Signal(signed(19)); err = Signal(6)
        # k = 0..3: preamble taps 2k, 2k+1; k = 4: bubble (lets d = P/8 settle); k = 5..20: AA taps.
        # Read addresses are counters (+8 per read, held across the bubble) and the AA bits come out
        # of a local shift register, so no stage has more than one adder plus a small mux.
        ra = Signal(8); rb = Signal(8); aash = Signal(32)
        sph = Signal(2)                   # sample phase (mod 4) of the sample in s / being written
        rph = Signal(2); ema_run = Signal(signed(22))
        with m.If(swr):
            m.d.sync += [sph.eq(sph + 1), rph.eq(sph)]
        with m.If(swr1):
            m.d.sync += ema_run.eq(ema)
            m.d.sync += [wptr.eq(wptr + 1), newest.eq(wptr), k.eq(0), run.eq(1),
                         ra.eq(wptr - 156), rb.eq(wptr - 152), aash.eq(aa),
                         valid_run.eq(searching), P.eq(0), Cp.eq(0), Caa.eq(0), err.eq(0)]
        with m.Elif(run):
            m.d.sync += k.eq(k + 1)
            with m.If(k != 4):
                m.d.sync += [ra.eq(ra + 8), rb.eq(rb + 8)]
            with m.If(k >= 5):
                m.d.sync += aash.eq(aash >> 2)
            with m.If(k == 20):
                m.d.sync += run.eq(0)
        m.d.comb += [rda.addr.eq(ra), rdb.addr.eq(rb)]

        # stage 0 -> A: tags travel with the RAM data
        v0 = Signal(); pre0 = Signal(); t0a = Signal(); t0b = Signal()
        m.d.sync += [v0.eq(run & (k != 4)), pre0.eq(k < 4), t0a.eq(aash[0]), t0b.eq(aash[1])]
        vA = Signal(); preA = Signal(); ta = Signal(); tb = Signal()
        sa = Signal(signed(12)); sb = Signal(signed(12))
        m.d.sync += [vA.eq(v0), preA.eq(pre0), ta.eq(t0a), tb.eq(t0b), sa.eq(rda.data), sb.eq(rdb.data)]

        # stage B1: one subtract per term (both signs computed, the template bit picks one)
        d = Signal(signed(13))
        m.d.comb += d.eq(P >> 3)
        vB = Signal(); preB = Signal(); tBa = Signal(); tBb = Signal()
        pre_sum = Signal(signed(14)); pre_cor = Signal(signed(14))
        va = Signal(signed(14)); vb = Signal(signed(14))
        # preamble bit m = a0 ^ (m & 1): even taps (port a) carry a0, odd taps (port b) carry ~a0
        m.d.sync += [
            vB.eq(vA), preB.eq(preA), tBa.eq(ta), tBb.eq(tb),
            pre_sum.eq(sa + sb),
            pre_cor.eq(Mux(a0, sa - sb, sb - sa)),
            va.eq(Mux(ta, sa - d, d - sa)),
            vb.eq(Mux(tb, sb - d, d - sb)),
        ]
        # stage C (preamble): accumulate straight from B1, so d is final before the first AA term
        with m.If(vB & preB):
            m.d.sync += [P.eq(P + pre_sum), Cp.eq(Cp + pre_cor)]

        # stage B2 (AA): pair sum and bit errors. Sliced bit = (s - d > 0); with v = +-(s - d):
        # template 1 errs when v <= 0, template 0 errs when v < 0.
        vB2 = Signal(); aa_cor = Signal(signed(15)); errs = Signal(2)
        ea_bad = Mux(tBa, va <= 0, va < 0)
        eb_bad = Mux(tBb, vb <= 0, vb < 0)
        m.d.sync += [vB2.eq(vB & ~preB), aa_cor.eq(va + vb), errs.eq(ea_bad + eb_bad)]
        # stage C (AA)
        with m.If(vB2):
            m.d.sync += [Caa.eq(Caa + aa_cor), err.eq(err + errs)]

        # addressed in cycle c -> RAM out c+1 -> A c+2 -> B1 c+3 -> B2 c+4 -> accumulated c+5
        lastA = Signal(); lastB = Signal(); lastC = Signal(); lastD = Signal(); lastE = Signal()
        m.d.sync += [lastA.eq(run & (k == 20)), lastB.eq(lastA), lastC.eq(lastB), lastD.eq(lastC),
                     lastE.eq(lastD)]
        rph_d = Signal(2); ema_d = Signal(signed(22))
        with m.If(lastE):
            m.d.sync += [rph_d.eq(rph), ema_d.eq(ema_run)]

        # decision: thresholds and metric registered, then the comparison with the best so far
        dec0 = Signal(); ok = Signal(); metric = Signal(signed(20)); dcur = Signal(signed(13))
        m.d.sync += [
            dec0.eq(lastE & valid_run),
            ok.eq((err <= self.hmax) & (Cp >= self.cp_min) & (Caa >= self.caa_min)),
            metric.eq(Caa + Cp),
            dcur.eq(d),
        ]
        dec = Signal(); gt = Signal(); ok1 = Signal(); metric1 = Signal(signed(20)); dcur1 = Signal(signed(13))
        best = Signal(signed(20))
        m.d.sync += [dec.eq(dec0), gt.eq(metric > best), ok1.eq(ok), metric1.eq(metric), dcur1.eq(dcur)]

        # ---------------------------------------------------------------- candidate / sync
        cand = Signal(); ccnt = Signal(2)
        bd = Signal(signed(13)); bph = Signal(2)
        dc = Signal(signed(13)); tgt_ph = Signal(2)

        # bit-level state
        wl = Signal(7); crc = Signal(24); sr = Signal(8)
        bitcnt = Signal(3); bytecnt = Signal(9); length = Signal(8)
        in_crc = Signal(); crc_cnt = Signal(5); mism = Signal()

        m.d.sync += [self.stb.eq(0), self.sof.eq(0), self.eof.eq(0)]

        wl_init = Cat(Const(1, 1), chn[5], chn[4], chn[3], chn[2], chn[1], chn[0])
        crc_init_rev = Cat(*[ci[23 - n] for n in range(24)])

        with m.If(dec & searching):
            upd = Signal()
            m.d.comb += upd.eq(ok1 & gt)
            with m.If(~cand):
                with m.If(ok1):
                    m.d.sync += [cand.eq(1), ccnt.eq(1), best.eq(metric1), bph.eq(rph_d), bd.eq(dcur1)]
            with m.Else():
                with m.If(upd):
                    m.d.sync += [best.eq(metric1), bph.eq(rph_d), bd.eq(dcur1)]
                with m.If(ccnt == 2):
                    # commit on sample n0+2. The first PDU bit is at n_best + 4 >= n0 + 4, i.e. the
                    # next sample with the best one's phase; sample n0+3 never has that phase, so
                    # the commit only has to land before sample n0+4 is written.
                    m.d.sync += [
                        cand.eq(0), searching.eq(0), self.sof.eq(1), self.rssi.eq(log_encode(ema_d.as_unsigned()[:21])),
                        dc.eq(Mux(upd, dcur1, bd)), tgt_ph.eq(Mux(upd, rph_d, bph)),
                        wl.eq(wl_init), crc.eq(crc_init_rev), bitcnt.eq(0), bytecnt.eq(0),
                        in_crc.eq(0), crc_cnt.eq(0), mism.eq(0), length.eq(0),
                    ]
                with m.Else():
                    m.d.sync += ccnt.eq(ccnt + 1)

        # ---------------------------------------------------------------- 4. bits
        bv = Signal(); braw = Signal()
        m.d.sync += bv.eq(0)
        with m.If(swr & ~searching & (sph == tgt_ph)):
            m.d.sync += [bv.eq(1), braw.eq(s > dc)]

        m.d.comb += [self.bit.eq(braw), self.bit_stb.eq(bv & ~searching)]
        with m.If(bv & ~searching):
            db = Signal()
            m.d.comb += db.eq(braw ^ wl[6])
            m.d.sync += wl.eq(Cat(wl[6], wl[0], wl[1], wl[2], wl[3] ^ wl[6], wl[4], wl[5]))
            with m.If(~in_crc):
                nb = db ^ crc[0]
                crc_sh = Cat(crc[1:], Const(0, 1))
                m.d.sync += crc.eq(Mux(nb, crc_sh ^ 0xDA6000, crc_sh))   # bit 23 set, then ^ 0x5A6000
                m.d.sync += [sr.eq(Cat(sr[1:], db)), bitcnt.eq(bitcnt + 1)]
                with m.If(bitcnt == 7):
                    byte = Cat(sr[1:], db)
                    m.d.sync += [self.data.eq(byte), self.stb.eq(1), bytecnt.eq(bytecnt + 1)]
                    with m.If(bytecnt == 1):
                        m.d.sync += length.eq(byte)
                        with m.If((byte == 0) & ~raw):
                            m.d.sync += in_crc.eq(1)
                    with m.Elif((bytecnt >= 2) & (bytecnt == length + 1) & ~raw):
                        m.d.sync += in_crc.eq(1)
            with m.Else():
                mm = db ^ crc[0]
                m.d.sync += [crc.eq(crc >> 1), crc_cnt.eq(crc_cnt + 1), mism.eq(mism | mm)]
                with m.If(crc_cnt == 23):
                    m.d.sync += [self.eof.eq(1), self.crc_ok.eq(~(mism | mm)), searching.eq(1)]

        # abort: the caller gives up on the frame (e.g. a length check). Last, so it wins over anything above in the
        # same clock. The ring, its write pointer and the sample phase run on untouched, so the correlator window
        # keeps the true recent past (a reset would re-sync on stale samples); the next commit re-initialises the
        # bit-level state. Ignored while searching: that includes the clock that commits a sync, which would otherwise
        # still raise sof for a frame that never runs (found by the blerx_link proof).
        with m.If(self.abort & ~searching):
            m.d.sync += [searching.eq(1), cand.eq(0)]

        return m
