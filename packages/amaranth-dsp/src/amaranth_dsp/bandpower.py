"""Band power: per-channel received power from the channeliser's bin streams, reported a few times a second.

Two banks feed it (a Premix -> Pfb -> Fft channeliser per bank): 12 bins at 5 MHz for 802.15.4 and 30 bins at 2 MHz for BLE, each a
shared 16-bit i/q bus with one bin per clock in natural order (`stb`, `bin`). For every bin it keeps

  sum   = sum over the interval of x = min((i^2 + q^2) >> 6, 2^24 - 1)      (the receivers' RSSI input, exactly)
  short = the same over a short window of 2^p frames (25.6 us for 802.15.4, 32 us for BLE)
  peak  = the largest short-window mean in the interval

and at the end of an interval of 2^L frames (L = 20 for 802.15.4, about 0.105 s; L = 19 for BLE, about 0.131 s)
emits one word per receiver slot, source 56 (SRC_BAND):

  [31:26] 56   [25:24] kind 0   [23:18] the receiver's own packet source (0-10 802.15.4, 11-39 BLE)
  [17] report was cut short (the previous one was still draining)   [16] partial interval (start-up or L changed)
  [15:8] peak code   [7:0] mean code

and, after the 802.15.4 bank's words, one ADC word (kind 1):

  [23:19] L of the 802.15.4 interval   [18:0] rail samples, scaled: fraction of 60 MS/s samples with |I| or |Q| >= 2047
  = value / 49152 (6 * 2^13; the interval holds 6 * 2^L input samples)

Codes are on the scale of the frame RSSI of the same source, so they compare directly:
- 802.15.4: log_encode(mean of x), the power code amaranth_ieee802154's ZigbeeRx latches (acc >> 6 of its EMA is the mean of x).
- BLE: BleRx (amaranth_ble.rx), the receiver it was designed with, reports log_encode of an EMA of the CORDIC magnitude, 4 * K * |z| (K = 1.64676, 12 iterations). The
  bank reports log_encode(4K * sqrt(mean of i^2 + q^2)): the rms amplitude, which for a constant-envelope signal (a
  tone, GFSK) is the magnitude. For noise the receiver's mean magnitude is sqrt(pi/4) of the rms, 1.4 codes lower.

Reports are low priority: the packet path takes a word only on a clock with no receiver or TX-result word
(in the reference design), and a bank's sequencer waits for each word to be taken. Command CMD_BAND (0x14): [4:0] 802.15.4 L,
[12:8] BLE L (each clamped to [p, 22]), [16] reports on. See docs/BANDPOWER_NOTES.md.
"""
import math
import numpy as np
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from amaranth_dsp.logenc import log_encode, log_encode_np

SRC_BAND = 56
KIND_BAND, KIND_RAIL = 0, 1
CMD_BAND = 0x14
PW_BITS = 24                    # x = min((i^2 + q^2) >> 6, 2^24 - 1), as ZigbeeRx
LMAX = 22                       # longest interval: 2^22 frames (0.42 s for 802.15.4, 1.05 s for BLE)
CORDIC_ITERS = 12               # BleRx
CORDIC_K = math.prod(math.sqrt(1 + 2.0 ** (-2 * k)) for k in range(CORDIC_ITERS))
MAG_FRAC = 10
MAG_SCALE = round(4 * CORDIC_K * (1 << MAG_FRAC))      # BleRx shifts its input left by 2 before the CORDIC
EMA_BIAS = 8                    # BleRx's EMA, e += (mag - e) >> 4, settles 0-15 LSBs under its input: 7.5 on average
RAIL_DEN = 6 << 13              # rail value / RAIL_DEN = fraction of input samples at the rails
RAIL_LEVEL = 2047
DEFAULTS = {"zigbee": dict(short_log2=8, log2n=20), "ble": dict(short_log2=7, log2n=19)}


def isqrt_np(v):
    return math.isqrt(int(v))


def mag_value_np(r2):
    """BLE: receiver-magnitude value from r2 = mean of i^2 + q^2 (as the gateware computes it)."""
    return max(0, ((isqrt_np(r2) * MAG_SCALE) >> MAG_FRAC) - EMA_BIAS)


class BankPower(wiring.Component):
    """Accumulates one bank and reports its slots. slots: [(bin, label)] in report order; label is the 6-bit
    source field of the word. magnitude: report on BleRx's magnitude scale instead of power."""

    def __init__(self, m, slots, short_log2, log2n, magnitude=False, lmax=LMAX):
        assert 6 <= short_log2 <= log2n <= lmax and m >= 4
        self.m, self.slots, self.p, self.magnitude, self.lmax = m, list(slots), short_log2, magnitude, lmax
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1), "idx_in": In(range(m)),
            "log2n": In(5, init=log2n), "enable": In(1, init=1),
            "payload": Out(24), "valid": Out(1), "ready": In(1),
            "done": Out(1),             # one clock at the end of each interval (the last bin written)
            "log2n_eff": Out(5),        # the clamped L in use
        })

    def elaborate(self, platform):
        m = Module()
        M, p, lmax = self.m, self.p, self.lmax
        # x = min(P >> sh, 2^xw - 1), P = i^2 + q^2: (6, 24) is ZigbeeRx's RSSI input; the magnitude bank keeps all
        # the low bits, (0, 31), so its square root is not biased by the truncation at low levels.
        sh, xw = (0, 31) if self.magnitude else (6, PW_BITS)
        SW, SSW, PKW = xw + lmax, xw + p, xw + sh                # peak is kept in units of P

        L0 = min(max(self.log2n.init, p), lmax)
        L = Signal(5, init=L0); L_prev = Signal(5, init=L0); mask = Signal(lmax, init=(1 << L0) - 1)
        lin = self.log2n
        m.d.sync += [L.eq(Mux(lin < p, p, Mux(lin > lmax, lmax, lin))), L_prev.eq(L),
                     mask.eq(((Const(1, lmax + 1) << L) - 1)[:lmax])]
        m.d.comb += self.log2n_eff.eq(L)

        # S1: input register, frame flags (valid for the whole frame, paired with its samples)
        a1 = Signal(signed(16)); b1 = Signal(signed(16)); v1 = Signal(); k1 = Signal(range(M))
        fc = Signal(lmax); lastf = Signal(); wend = Signal()
        m.d.sync += [a1.eq(self.i_in), b1.eq(self.q_in), v1.eq(self.stb_in), k1.eq(self.idx_in)]
        with m.If(self.stb_in & (self.idx_in == 0)):
            m.d.sync += [fc.eq(fc + 1), lastf.eq((fc & mask) == mask), wend.eq(fc[:p] == (1 << p) - 1)]
        # S2: squares (two DSPs)
        pa = Signal(32); pb = Signal(32); v2 = Signal(); k2 = Signal(range(M)); f2 = Signal(2)
        m.d.sync += [pa.eq(a1 * a1), pb.eq(b1 * b1), v2.eq(v1), k2.eq(k1), f2.eq(Cat(lastf, wend))]
        # S3: x, exactly as ZigbeeRx; the accumulator memory is read at k2 so its data lines up with x3
        s = Signal(33); x3 = Signal(xw); v3 = Signal(); k3 = Signal(range(M)); f3 = Signal(2)
        m.d.comb += s.eq(pa + pb)
        m.d.sync += [x3.eq(Mux((s >> (xw + sh)) != 0, (1 << xw) - 1, s[sh:sh + xw])), v3.eq(v2), k3.eq(k2), f3.eq(f2)]
        m.submodules.acc = acc = memory.Memory(shape=SW + SSW + PKW, depth=M, init=[])
        ar = acc.read_port(domain="sync"); aw = acc.write_port()
        m.d.comb += [ar.addr.eq(k2), ar.en.eq(1)]
        o_sum, o_short, o_peak = ar.data[:SW], ar.data[SW:SW + SSW], ar.data[SW + SSW:]
        # S4: add
        sum4 = Signal(SW); short4 = Signal(SSW); peak4 = Signal(PKW); v4 = Signal(); k4 = Signal(range(M)); f4 = Signal(2)
        m.d.sync += [sum4.eq(o_sum + x3), short4.eq(o_short + x3), peak4.eq(o_peak), v4.eq(v3), k4.eq(k3), f4.eq(f3)]
        last4, wend4 = f4[0], f4[1]
        # S5 (combinational into the writes): short-window mean with 6 fraction bits, running peak, clear on ends
        cand = Signal(PKW); pk = Signal(PKW)
        m.d.comb += [cand.eq(short4 >> (p - sh)),
                     pk.eq(Mux(wend4 & (cand > peak4), cand, peak4))]
        m.d.comb += [aw.addr.eq(k4), aw.en.eq(v4),
                     aw.data.eq(Cat(Mux(last4, 0, sum4), Mux(wend4, 0, short4), Mux(last4, 0, pk)))]
        m.submodules.rep = rep = memory.Memory(shape=SW + PKW, depth=M, init=[])
        rw = rep.write_port(); rr = rep.read_port(domain="sync")
        m.d.comb += [rw.addr.eq(k4), rw.en.eq(v4 & last4), rw.data.eq(Cat(sum4, pk))]
        m.d.sync += self.done.eq(v4 & last4 & (k4 == M - 1))

        # partial: the first interval after reset or after L changed is short
        fresh = Signal(init=1); part = Signal(); cut = Signal(); cut_next = Signal()
        with m.If(L != L_prev):
            m.d.sync += fresh.eq(1)

        # ---- sequencer: one word per slot, waiting for each to be taken -------------------------------------
        n = len(self.slots)
        bins = Array(Const(b, range(M)) for b, _ in self.slots)
        labels = Array(Const(l, 6) for _, l in self.slots)
        j = Signal(range(n)); Lr = Signal(5)
        rsum = rr.data[:SW]; rpk = rr.data[SW:]
        vm = Signal(PW_BITS); vp = Signal(PW_BITS)
        m.d.comb += [rr.addr.eq(bins[j]), rr.en.eq(1)]
        # sequential integer square root (BLE): 16 iterations, one per clock
        sq_x = Signal(32); sq_rem = Signal(20); sq_root = Signal(16); sq_n = Signal(range(17)); r_mean = Signal(16)
        sq_x2 = Signal(32)
        rem_s = Signal(20); trial = Signal(20)
        m.d.comb += [rem_s.eq(Cat(sq_x[30:32], sq_rem)), trial.eq(Cat(Const(1, 2), sq_root))]
        prod = Signal(16 + 14)

        with m.FSM() as fsm:
            with m.State("IDLE"):
                with m.If(self.done):
                    m.d.sync += [fresh.eq(0), part.eq(fresh)]
                    with m.If(self.enable):
                        m.d.sync += [j.eq(0), Lr.eq(L), cut.eq(cut_next), cut_next.eq(0)]
                        m.next = "RD"
            with m.State("RD"):                      # report memory address is bins[j]
                m.next = "LD"
            with m.State("LD"):
                if not self.magnitude:
                    mean = rsum >> Lr
                    m.d.sync += [vm.eq(Mux(mean >> PW_BITS != 0, (1 << PW_BITS) - 1, mean)), vp.eq(rpk >> 6)]
                    m.next = "ENC"
                else:
                    r2 = rsum >> (Lr - sh).as_unsigned()[:5]           # mean P
                    m.d.sync += [sq_x.eq(Mux(r2 >> 32 != 0, 0xFFFFFFFF, r2)), sq_x2.eq(rpk),
                                 sq_rem.eq(0), sq_root.eq(0), sq_n.eq(0)]
                    m.next = "SQ_MEAN"
            if self.magnitude:
                for st, nxt in (("SQ_MEAN", "SQ_PEAK"), ("SQ_PEAK", "MUL_MEAN")):
                    with m.State(st):
                        with m.If(rem_s >= trial):
                            m.d.sync += [sq_rem.eq(rem_s - trial), sq_root.eq(Cat(1, sq_root))]
                        with m.Else():
                            m.d.sync += [sq_rem.eq(rem_s), sq_root.eq(Cat(0, sq_root))]
                        m.d.sync += [sq_x.eq(sq_x << 2), sq_n.eq(sq_n + 1)]
                        with m.If(sq_n == 15):
                            m.d.sync += sq_n.eq(0)
                            if st == "SQ_MEAN":
                                # the root is complete after this clock: keep it, start on the peak
                                with m.If(rem_s >= trial):
                                    m.d.sync += r_mean.eq(Cat(1, sq_root))
                                with m.Else():
                                    m.d.sync += r_mean.eq(Cat(0, sq_root))
                                m.d.sync += [sq_x.eq(sq_x2), sq_rem.eq(0), sq_root.eq(0)]
                            m.next = nxt
                with m.State("MUL_MEAN"):
                    m.d.sync += prod.eq(r_mean * MAG_SCALE)
                    m.next = "MUL_PEAK"
                with m.State("MUL_PEAK"):
                    m.d.sync += [vm.eq(Mux(prod >= EMA_BIAS << MAG_FRAC, (prod >> MAG_FRAC) - EMA_BIAS, 0)),
                                 prod.eq(sq_root * MAG_SCALE)]
                    m.next = "MUL_DONE"
                with m.State("MUL_DONE"):
                    m.d.sync += vp.eq(Mux(prod >= EMA_BIAS << MAG_FRAC, (prod >> MAG_FRAC) - EMA_BIAS, 0))
                    m.next = "ENC"
            with m.State("ENC"):
                m.d.sync += [self.payload.eq(Cat(log_encode(vm), log_encode(vp), part, cut, labels[j])),
                             self.valid.eq(1)]
                m.next = "WAIT"
            with m.State("WAIT"):
                with m.If(self.ready):
                    m.d.sync += [self.valid.eq(0), j.eq(j + 1)]
                    m.next = "RD"
                    with m.If(j == n - 1):
                        m.next = "IDLE"
        with m.If(self.done & ~fsm.ongoing("IDLE")):     # a new interval ended before this report drained
            m.d.sync += cut_next.eq(1)
        return m


class BandMon(wiring.Component):
    """Both banks, the ADC rail counter, the CMD_BAND register and a low-priority word output.

    zslots / bslots: [(bin, source)] for the 802.15.4 and BLE banks. The output word is held until `ready`."""

    def __init__(self, zslots, bslots, zm=12, bm=30, zcfg=None, bcfg=None):
        self.zcfg = dict(DEFAULTS["zigbee"], **(zcfg or {}))
        self.bcfg = dict(DEFAULTS["ble"], **(bcfg or {}))
        self.zbank = BankPower(zm, zslots, magnitude=False, **self.zcfg)
        self.bbank = BankPower(bm, bslots, magnitude=True, **self.bcfg)
        super().__init__({
            "zi": In(signed(16)), "zq": In(signed(16)), "zstb": In(1), "zidx": In(range(zm)),
            "bi": In(signed(16)), "bq": In(signed(16)), "bstb": In(1), "bidx": In(range(bm)),
            "adc_i": In(signed(12)), "adc_q": In(signed(12)), "adc_stb": In(1),
            "cmd": In(32), "cmd_stb": In(1),
            "word": Out(32), "valid": Out(1), "ready": In(1),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.zbank = z = self.zbank
        m.submodules.bbank = b = self.bbank
        m.d.comb += [z.i_in.eq(self.zi), z.q_in.eq(self.zq), z.stb_in.eq(self.zstb), z.idx_in.eq(self.zidx),
                     b.i_in.eq(self.bi), b.q_in.eq(self.bq), b.stb_in.eq(self.bstb), b.idx_in.eq(self.bidx)]
        zl = Signal(5, init=self.zcfg["log2n"]); bl = Signal(5, init=self.bcfg["log2n"]); en = Signal(init=1)
        with m.If(self.cmd_stb & (self.cmd[24:32] == CMD_BAND)):
            m.d.sync += [zl.eq(self.cmd[0:5]), bl.eq(self.cmd[8:13]), en.eq(self.cmd[16])]
        m.d.comb += [z.log2n.eq(zl), b.log2n.eq(bl), z.enable.eq(en), b.enable.eq(en)]

        # ADC rails over the 802.15.4 interval
        ai = Signal(signed(12)); aq = Signal(signed(12)); astb = Signal(); rail = Signal()
        m.d.sync += [ai.eq(self.adc_i), aq.eq(self.adc_q), astb.eq(self.adc_stb)]
        m.d.sync += rail.eq(astb & ((ai >= RAIL_LEVEL) | (ai <= -RAIL_LEVEL) | (aq >= RAIL_LEVEL) | (aq <= -RAIL_LEVEL)))
        cw = LMAX + 3 + 1
        cnt = Signal(cw); latched = Signal(cw); rail_val = Signal(19); rail_L = Signal(5)
        rail_calc = Signal(); rail_pend = Signal()
        m.d.sync += rail_calc.eq(0)
        with m.If(z.done):
            m.d.sync += [latched.eq(cnt + rail), cnt.eq(0), rail_calc.eq(en), rail_L.eq(z.log2n_eff)]
        with m.Elif(rail & ~cnt.all()):
            m.d.sync += cnt.eq(cnt + 1)
        scaled = (latched << 13) >> rail_L
        with m.If(rail_calc):
            m.d.sync += rail_val.eq(Mux(scaled >> 19 != 0, (1 << 19) - 1, scaled))

        # output: one held word; rail first, then the 802.15.4 bank, then BLE
        with m.If(~self.valid | self.ready):
            with m.If(rail_pend):
                m.d.sync += [self.word.eq(Cat(rail_val, rail_L, Const(KIND_RAIL, 2), Const(SRC_BAND, 6))),
                             self.valid.eq(1), rail_pend.eq(0)]
            with m.Elif(z.valid):
                m.d.comb += z.ready.eq(1)
                m.d.sync += [self.word.eq(Cat(z.payload, Const(KIND_BAND, 2), Const(SRC_BAND, 6))), self.valid.eq(1)]
            with m.Elif(b.valid):
                m.d.comb += b.ready.eq(1)
                m.d.sync += [self.word.eq(Cat(b.payload, Const(KIND_BAND, 2), Const(SRC_BAND, 6))), self.valid.eq(1)]
            with m.Else():
                m.d.sync += self.valid.eq(0)
        with m.If(rail_calc):
            m.d.sync += rail_pend.eq(1)
        return m


# ---- numpy reference --------------------------------------------------------------------------------------------



def bank_model(frames, short_log2, log2n, magnitude=False):
    """frames: array (n_frames, m) complex (integer i/q). Returns one list of (mean code, peak code) per bin for every
    complete interval of 2^log2n frames, counting frames from 0 (the gateware's counter starts at reset)."""
    f = np.asarray(frames)
    nf, M = f.shape
    sh, xw = (0, 31) if magnitude else (6, PW_BITS)
    x = (np.real(f).astype(np.int64) ** 2 + np.imag(f).astype(np.int64) ** 2) >> sh
    x = np.minimum(x, (1 << xw) - 1)
    N, P = 1 << log2n, 1 << short_log2
    out = []
    for s in range(0, nf - N + 1, N):
        blk = x[s:s + N]
        tot = blk.sum(axis=0)
        shorts = blk.reshape(N // P, P, M).sum(axis=1) >> (short_log2 - sh)    # in units of P
        peak = shorts.max(axis=0)
        rep = []
        for k in range(M):
            if magnitude:
                vm = mag_value_np(min(int(tot[k]) >> (log2n - sh), 0xFFFFFFFF))
                vp = mag_value_np(int(peak[k]))
            else:
                vm = min(int(tot[k]) >> log2n, (1 << PW_BITS) - 1)
                vp = int(peak[k]) >> 6
            rep.append((log_encode_np(vm), log_encode_np(vp)))
        out.append(rep)
    return out

