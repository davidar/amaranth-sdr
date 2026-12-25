"""ZigbeeRxBank: one pipelined 802.15.4 receiver serving every bin of a channeliser bank in turn (a folded ZigbeeRx).

A `ChannelBank("zigbee")` delivers its 12 bins as one time-multiplexed bus, one bin per clock, each bin every 12
clocks (10 MS/s per bin at 120 MHz): exactly ZigbeeRx's sample rate. One ZigbeeRx per bin latches one clock in 12
and spends the rest idling or running its serial symbol evaluator. ZigbeeRxBank takes one (bin, sample) per clock
through one datapath and keeps everything a ZigbeeRx holds in registers per bin in RAM (amaranth_dsp.fold). Per bin
the result is ZigbeeRx: the same integer arithmetic, the same decisions at the same sample indices, so the same
frames, bytes, CRC verdicts and RSSI (tests/test_fold.py runs N ZigbeeRx and one ZigbeeRxBank on the same bins and
compares every event, and checks the bank against `model.rx_model`).

Pipeline (clock numbers from the input register; one adder level per stage, like ZigbeeRx's own pipeline):

   0      input register: i, q, bin, valid, the bin's hold bit
   0-1    per-bin front state (BinState "front": delay-line phase, fill, sample index, delay-valid): read at 0,
          written at 1
   1-2    delay line: a 5-deep ring per bin (RAM, address = bin and phase), x[n-5] read at 1, x[n] written at 2
   3-5    four multipliers in parallel (ZigbeeRx time-shares one): q[n] i[n-5], i[n] q[n-5], i[n]^2, q[n]^2
   6-7    frequency sign b[n] (the 32-bit compare split in two halves), saturated power
   6-7    bit history (BinState "hist", 162 bits): read at 6, the new bit shifted in and written at 7
   6-10   RSSI filter (BinState "acc"): read at 6, written at 8; log-encoded at 9; the per-bin `energy` output at 10
   8-12   search correlator: 155-bit match against symbol 0, every sample (the same 3-stage popcount)
   12-14  search delay ring: the match count of sample n written at 12, the count of sample n - DELAY read at 13
   7-12   symbol evaluator, ONE STEP PER VISIT: the snapshot RAM (162 bits per bin, written at 8 when the sample
          is a symbol end + 1) and the evaluator state (BinState "eval": step, best count / symbol / offset) are
          read at 7; one of the 48 (symbol, offset) matches is computed (window select, pattern, popcount) and
          compared with the best so far; written at 12. The 48th step's result is the symbol decision.
   13-15  frame machine (BinState "ctl", about 130 bits: search window, preamble / SFD / PHR / PSDU states, target,
          resume point, CRC, byte counters, RSSI candidate): read at 13, comparisons and the CRC step at 14,
          updated and written at 15. The per-bin `busy` / `carrier` outputs are written at 15.
   16     the next sample's symbol-end flag (BinState "trig", read at 6) written from the new target
   16-17  outputs: one record per clock for SOF and bytes (tag, sof, stb, length, rssi, data) at 16, the frame end
          one clock later on its own lane (eof_tag, eof, crc_ok, ack_req, seq) at 17, as ZigbeeRx raises eof one
          clock after the last byte

Folding ZigbeeRx's evaluator one step per visit makes every symbol decision 48 samples after the symbol end (ZigbeeRx's
48 serial steps take 48 clocks, under 5 samples). Nothing queues, so the extra latency is a constant: about
4.4 us at 10 MS/s. The search window is moved by the same amount (it reads the match counts DELAY samples late), so
that an abort's resume point (the symbol end + RESUME = 32 samples) is still ahead of the search when the decision
lands, and so that every output, `busy` and `carrier` included, is ZigbeeRx's delayed by one constant per kind.
`LATENCY` gives the constants in clocks (the bank's period m = 12 assumed for the conversion).

The read-to-write distance of every per-bin state is at most 10 clocks ("trig": read at 6, written at 16), so the
same bin must not come back within 11 clocks: banks with m >= 11 (the 12-bin bank) are served.

`hold` is one bit per bin: a held bin is a ZigbeeRx in reset (its state is cleared on every visit and its outputs
read 0). After a hold the delay line, the search delay ring and the snapshot are ignored until they have been
refilled (fill counters), so the bin restarts exactly as a freshly reset ZigbeeRx.

Differences from N separate ZigbeeRx, all deliberate:
  - every event is later by a constant (per kind): about 4.4 us (see `LATENCY`); `energy` by a few clocks only.
  - the sample index is per bin and 16 bits wide, as ZigbeeRx's; nothing else is shared between bins.
  - a frame end raised in the clock after the bin's last byte is reported even when the bin is held in that clock
    (a ZigbeeRx's reset would swallow it).
"""
from amaranth import *
from amaranth.lib import data, memory, wiring
from amaranth.lib.wiring import In, Out

from amaranth_dsp.fold import BinState, check_schedule
from amaranth_dsp.logenc import log_encode

from . import model as M
from .rx import SEARCH, PRE, SFD2, PHR0, PHR1, D0, D1, crc16_byte, popcount_pipe

L = M.SYM_LEN                      # 160 samples per symbol
EVAL_STEPS = 16 * len(M.OFFSETS)   # 48 (symbol, offset) matches per symbol decision
DELAY = 44                         # samples the search window runs behind the bit history (see the module docstring)
HMAX = M.NBITS - M.T_ACQ           # search hit: at most 49 mismatches
SAT = HMAX + 1                     # the search delay ring stores min(count, 50): larger counts never matter

FRONT = data.StructLayout({"ph": 3, "fill": 3, "cnt": 16, "dok": 1})
EVAL = data.StructLayout({"run": 1, "k": 6, "bh": 8, "bsym": 4, "bo": 2})
CTL = data.StructLayout({
    "state": 3, "armed": 1, "resume": 16, "inwin": 1, "best_h": 6, "bestn": 16, "wcnt": 2, "target": 16,
    "zeros": 4, "nib": 4, "cnt": 7, "length": 7, "crc": 16, "ar": 1, "seq": 8, "cand": 8, "rssi_hold": 8,
})
# early_carrier: one more bit per bin, "symbol 0 passed the keep-lock threshold at this symbol end" (see ZigbeeRxBank)
CTL_EARLY = data.StructLayout(dict(CTL.members, early=1))

def _expand(p32):
    return Cat(*[p32[p // M.SPS] for p in range(L)])


def _delay(m, sig, n, name):
    """sig delayed by n clocks; the last register is called `name`."""
    for k in range(n):
        r = Signal.like(sig, name=name if k == n - 1 else f"{name}_p{k + 1}")
        m.d.sync += r.eq(sig)
        sig = r
    return sig


class ZigbeeRxBank(wiring.Component):
    """Folded 802.15.4 receiver for an m-bin bank (ChannelBank("zigbee").m = 12).

    Inputs: the bank's bus (i_in, q_in, stb_in, bin_in) and `hold` (one bit per bin, high = that bin in reset).
    Event outputs (one record per clock and lane, a tag says which bin):
      main lane   tag, sof (with length, rssi), stb (with data)
      eof lane    eof_tag, eof (with crc_ok, ack_req, seq)
    Per-bin outputs (registers, what CCA and energy detection read): energy[b], busy[b], carrier[b].

    early_carrier (default False): `carrier` rises without the fold's latency, for carrier-sense CCA: 0.4 to 0.6 us
    BEFORE a ZigbeeRx's on the same bus (EARLY_CARRIER_LEAD), where it would otherwise be 4.42 us after it. A ZigbeeRx raises carrier at its first preamble decision: the best of the 48 (symbol, offset)
    matches is symbol 0 and passes the keep-lock threshold (T_SYM). The fold reaches that decision 48 visits after the
    symbol end. But the search correlator computes the symbol-0 match of every sample without that delay, and the
    three samples target - 1, target, target + 1 are exactly the three offsets the evaluator tries for symbol 0. With
    early_carrier the frame machine notes, while in the preamble before its first zero, whether one of those three
    search counts passes T_SYM, and `carrier` follows that note at once. The symbol decision 48 visits later then
    confirms it (zeros = 1: carrier stays) or aborts (busy and carrier fall). Only the carrier rise moves (by about
    -LATENCY["carrier_up"]); busy, frames and every other output are unchanged. The difference from ZigbeeRx's carrier:
    the note does not check that symbol 0 is the BEST of the 16 symbols, so where another symbol would have won (noise
    acquisitions only: the 16 patterns are far apart) the bank shows carrier for the 48 visits until the decision.
    """

    def __init__(self, m=12, delay=DELAY, early_carrier=False):
        assert m >= 11, "the per-bin state is read and written up to 10 clocks apart: a bin may come back after 11"
        assert EVAL_STEPS + 1 - M.RESUME < delay < L - M.WIN - 2, delay
        self.m = m
        self.delay = delay
        self.early_carrier = early_carrier
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1), "bin_in": In(range(m)),
            "hold": In(m),
            "tag": Out(range(m)), "sof": Out(1), "stb": Out(1), "length": Out(7), "rssi": Out(16), "data": Out(8),
            "eof_tag": Out(range(m)), "eof": Out(1), "crc_ok": Out(1), "ack_req": Out(1), "seq": Out(8),
            "energy": Out(data.ArrayLayout(8, m)), "busy": Out(m), "carrier": Out(m),
        })

    def elaborate(self, platform):
        m = Module()
        MB = self.m
        D = self.delay
        EC = self.early_carrier
        CL = CTL_EARLY if EC else CTL
        bb = max(1, (MB - 1).bit_length())
        NST = 18
        v = [Signal(name="v0")]; b = [Signal(range(MB), name="b0")]; h = [Signal(name="h0")]
        m.d.sync += [v[0].eq(self.stb_in), b[0].eq(self.bin_in), h[0].eq(self.hold.bit_select(self.bin_in, 1))]
        for k in range(1, NST):
            v.append(Signal(name=f"v{k}")); b.append(Signal(range(MB), name=f"b{k}")); h.append(Signal(name=f"h{k}"))
            m.d.sync += [v[k].eq(v[k - 1]), b[k].eq(b[k - 1]), h[k].eq(h[k - 1])]
        i0 = Signal(signed(16)); q0 = Signal(signed(16))
        m.d.sync += [i0.eq(self.i_in), q0.eq(self.q_in)]

        # ---------------------------------------------------------------- 1. front state (clocks 0-1)
        m.submodules.front = fr = BinState(FRONT, MB, name="front")
        check_schedule(0, 1, MB)
        m.d.comb += fr.rd_bin.eq(b[0])
        F = fr.rd                                                     # during clock 1
        dok_now = Signal()
        m.d.comb += dok_now.eq(F.dok | (F.cnt == D))
        m.d.comb += [fr.wr_bin.eq(b[1]), fr.wr_en.eq(v[1])]
        with m.If(~h[1]):
            m.d.comb += [fr.wr.ph.eq(Mux(F.ph == M.SPS - 1, 0, F.ph + 1)),
                         fr.wr.fill.eq(Mux(F.fill == M.SPS, M.SPS, F.fill + 1)),
                         fr.wr.cnt.eq(F.cnt + 1), fr.wr.dok.eq(dok_now)]
        i1 = _delay(m, i0, 1, "i1"); q1 = _delay(m, q0, 1, "q1")
        ph2 = Signal(3); x5ok2 = Signal(); cnt2 = Signal(16); dok2 = Signal()
        i2 = Signal(signed(16)); q2 = Signal(signed(16))
        m.d.sync += [ph2.eq(F.ph), x5ok2.eq(F.fill == M.SPS), cnt2.eq(F.cnt), dok2.eq(dok_now), i2.eq(i1), q2.eq(q1)]

        # ---------------------------------------------------------------- 2. delay line (clocks 1-2)
        m.submodules.dl = dl = memory.Memory(shape=32, depth=8 << bb, init=[])
        check_schedule(1, 2, M.SPS * MB)
        dlr = dl.read_port(domain="sync"); dlw = dl.write_port()
        m.d.comb += [dlr.addr.eq(Cat(F.ph, b[1])),
                     dlw.addr.eq(Cat(ph2, b[2])), dlw.data.eq(Cat(i2, q2)), dlw.en.eq(v[2])]
        oi = Signal(signed(16)); oq = Signal(signed(16))
        m.d.comb += [oi.eq(Mux(x5ok2, dlr.data[0:16], 0)), oq.eq(Mux(x5ok2, dlr.data[16:32], 0))]

        # ---------------------------------------------------------------- 3. products (clocks 3-5), sign and power (6-7)
        xi3 = Signal(signed(16)); xq3 = Signal(signed(16)); oi3 = Signal(signed(16)); oq3 = Signal(signed(16))
        m.d.sync += [xi3.eq(i2), xq3.eq(q2), oi3.eq(oi), oq3.eq(oq)]
        pr = [Signal(signed(32), name=f"prod{k}") for k in range(4)]
        m.d.sync += [pr[0].eq(xq3 * oi3), pr[1].eq(xi3 * oq3), pr[2].eq(xi3 * xi3), pr[3].eq(xq3 * xq3)]
        p = [Signal(signed(32), name=f"p{k}") for k in range(4)]     # during clock 5
        m.d.sync += [p[k].eq(pr[k]) for k in range(4)]
        gt_hi = Signal(); eq_hi = Signal(); gt_lo = Signal(); pws = Signal(33)
        m.d.sync += [gt_hi.eq(p[0][16:].as_signed() > p[1][16:].as_signed()), eq_hi.eq(p[0][16:] == p[1][16:]),
                     gt_lo.eq(p[0][:16] > p[1][:16]), pws.eq(p[2] + p[3])]
        bit7 = Signal(); pw7 = Signal(24)
        m.d.sync += [bit7.eq(gt_hi | (eq_hi & gt_lo)), pw7.eq(Mux(pws[30:] != 0, 0xFFFFFF, pws[6:30]))]
        cnt = {2: cnt2}
        dok = {2: dok2}
        for k in range(3, NST):
            cnt[k] = _delay(m, cnt[k - 1], 1, f"cnt{k}")
            dok[k] = _delay(m, dok[k - 1], 1, f"dok{k}")

        # ---------------------------------------------------------------- 4. bit history (clocks 6-7)
        m.submodules.hist = hs = BinState({"h": L + 2}, MB, name="hist")
        check_schedule(6, 7, MB)
        hn = Signal(L + 2)
        m.d.comb += [hs.rd_bin.eq(b[6]), hn.eq(Cat(hs.rd.h[1:], bit7)),
                     hs.wr_bin.eq(b[7]), hs.wr_en.eq(v[7]), hs.wr.h.eq(Mux(h[7], 0, hn))]
        hn8 = Signal(L + 2)
        m.d.sync += hn8.eq(hn)

        # ---------------------------------------------------------------- 5. RSSI filter and energy (clocks 6-10)
        m.submodules.acc = ac = BinState({"acc": 30}, MB, name="acc")
        check_schedule(6, 8, MB)
        m.d.comb += ac.rd_bin.eq(b[6])
        dlt8 = Signal(signed(26)); acc8 = Signal(30)
        m.d.sync += [dlt8.eq(pw7 - ac.rd.acc[6:]), acc8.eq(ac.rd.acc)]
        acc_new = Signal(30)
        m.d.comb += [acc_new.eq(acc8 + dlt8), ac.wr_bin.eq(b[8]), ac.wr_en.eq(v[8]), ac.wr.acc.eq(Mux(h[8], 0, acc_new))]
        accn9 = Signal(24); le10 = Signal(8)
        m.d.sync += [accn9.eq(acc_new[6:30]), le10.eq(log_encode(accn9))]
        with m.If(v[10]):
            m.d.sync += self.energy[b[10]].eq(Mux(h[10], 0, le10))
        le = {10: le10}
        for k in range(11, NST):
            le[k] = _delay(m, le[k - 1], 1, f"le{k}")

        # ---------------------------------------------------------------- 6. search correlator (clocks 8-12)
        emask = Const(M.EMASK, L)
        sx9 = Signal(L)
        m.d.sync += sx9.eq((hn8[2:] ^ _expand(Const(M.FPAT[0], 32))) & emask)
        sh12, _ = popcount_pipe(m, sx9, [], "srch")

        # ---------------------------------------------------------------- 7. search delay ring (clocks 12-14)
        m.submodules.sdel = sdel = memory.Memory(shape=6, depth=64 << bb, init=[])
        check_schedule(12, 13 + D * MB, (D + 1) * MB)       # entry of sample n, read for sample n + D
        sdr = sdel.read_port(domain="sync"); sdw = sdel.write_port()
        nd13 = Signal(16)
        m.d.comb += [nd13.eq(cnt[13] - D),
                     sdw.addr.eq(Cat(cnt[12][0:6], b[12])), sdw.data.eq(Mux(sh12 > SAT, SAT, sh12)), sdw.en.eq(v[12]),
                     sdr.addr.eq(Cat(nd13[0:6], b[13]))]
        nd14 = _delay(m, nd13, 1, "nd14")
        dc14 = sdr.data                                      # count of sample nd14, during clock 14

        # ---------------------------------------------------------------- 8. symbol evaluator (clocks 6-13)
        m.submodules.trig = tg = BinState({"t": 1}, MB, name="trig")
        check_schedule(6, 16, MB)
        m.d.comb += tg.rd_bin.eq(b[6])
        trig8 = Signal()
        m.d.sync += trig8.eq(tg.rd.t & ~h[7])
        m.submodules.snap = sn = memory.Memory(shape=L + 2, depth=1 << bb, init=[])
        snr = sn.read_port(domain="sync"); snw = sn.write_port()
        m.d.comb += [snr.addr.eq(b[7]), snw.addr.eq(b[8]), snw.data.eq(hn8), snw.en.eq(v[8] & trig8)]
        m.submodules.eval = ev = BinState(EVAL, MB, name="eval")
        check_schedule(7, 12, MB)
        m.d.comb += ev.rd_bin.eq(b[7])
        E8 = ev.rd; snap = snr.data                          # during clock 8
        eo = E8.k[4:6]; es = E8.k[0:4]
        win = Mux(eo == 0, snap[1:L + 1], Mux(eo == 1, snap[0:L], snap[2:L + 2]))
        pats = Array([_expand(Const(pp, 32)) for pp in M.FPAT])
        ex9 = Signal(L)
        m.d.sync += ex9.eq((win ^ pats[es]) & emask)
        E9 = Signal(EVAL); trig9 = Signal()
        m.d.sync += [E9.eq(E8), trig9.eq(trig8)]
        ec12, _ = popcount_pipe(m, ex9, [], "eval")
        E12 = _delay(m, E9, 3, "E12"); trig12 = _delay(m, trig9, 3, "trig12")
        k12 = E12.k
        take = (k12 == 0) | (ec12 < E12.bh)
        nbh = Mux(take, ec12, E12.bh); nbs = Mux(take, k12[0:4], E12.bsym); nbo = Mux(take, k12[4:6], E12.bo)
        last = E12.run & (k12 == EVAL_STEPS - 1)
        m.d.comb += [ev.wr_bin.eq(b[12]), ev.wr_en.eq(v[12])]
        with m.If(h[12]):
            m.d.comb += ev.wr.eq(0)
        with m.Elif(trig12):
            m.d.comb += [ev.wr.run.eq(1), ev.wr.k.eq(0)]
        with m.Elif(E12.run):
            m.d.comb += [ev.wr.run.eq(~last), ev.wr.k.eq(k12 + 1), ev.wr.bh.eq(nbh), ev.wr.bsym.eq(nbs), ev.wr.bo.eq(nbo)]
        dec13 = Signal(); bh13 = Signal(8); bsym13 = Signal(4); bo13 = Signal(2)
        m.d.sync += [dec13.eq(last & ~h[12] & ~trig12), bh13.eq(nbh), bsym13.eq(nbs), bo13.eq(nbo)]
        dec14 = _delay(m, dec13, 1, "dec14"); bh14 = _delay(m, bh13, 1, "bh14")
        bsym14 = _delay(m, bsym13, 1, "bsym14"); bo14 = _delay(m, bo13, 1, "bo14")

        # ---------------------------------------------------------------- 9. frame machine (clocks 13-15)
        m.submodules.ctl = ct = BinState(CL, MB, init={"armed": 1}, name="ctl")
        check_schedule(13, 15, MB)
        m.d.comb += ct.rd_bin.eq(b[13])
        C = ct.rd                                            # during clock 14
        # clock 14: comparisons, sums and the CRC step, registered with the state
        cur = Signal(CL)
        r_res = Signal(); hit = Signal(); better = Signal(); eqt = Signal(); weak = Signal()
        tsum = Signal(16); acq_nd = Signal(16); acq_bn = Signal(16); rsm = Signal(16)
        byte = Signal(8); crcn = Signal(16); lenhit = Signal(); ln = Signal(7)
        dcnt15 = Signal(6); nd15 = Signal(16); bsym15 = Signal(4)
        m.d.sync += [
            cur.eq(C), r_res.eq(nd14 == C.resume), hit.eq(dc14 <= HMAX), better.eq(dc14 < C.best_h),
            eqt.eq(cnt[14] == C.target), weak.eq(bh14 > M.NBITS - M.T_SYM),
            tsum.eq(C.target + Mux(bo14 == 1, L - 1, Mux(bo14 == 2, L + 1, L))),
            acq_nd.eq(nd14 + L), acq_bn.eq(C.bestn + L), rsm.eq(C.target + M.RESUME),
            byte.eq(Cat(C.nib, bsym14)), crcn.eq(crc16_byte(C.crc, Cat(C.nib, bsym14))),
            lenhit.eq(C.cnt + 1 == C.length), ln.eq(Cat(C.nib, bsym14[:3])),
            dcnt15.eq(dc14), nd15.eq(nd14), bsym15.eq(bsym14),
        ]
        dec15 = _delay(m, dec14, 1, "dec15")
        if EC:      # early_carrier: the undelayed symbol-0 match of this sample, at one of the three offsets of target
            sh14 = _delay(m, sh12, 2, "sh14")
            ehit = Signal()
            m.d.sync += ehit.eq(((cnt[14] - C.target + 1)[0:16] < 3) & (sh14 <= M.NBITS - M.T_SYM))

        # clock 15: one ZigbeeRx sample for bin b[15]
        nxt = Signal(CL)
        m.d.comb += nxt.eq(cur)
        o_sof = Signal(); o_stb = Signal(); o_eof = Signal(); o_ok = Signal(); o_ar = Signal(); o_seq = Signal(8)
        with m.If(eqt):
            m.d.comb += nxt.cand.eq(le[15])

        def abort():
            return [nxt.state.eq(SEARCH), nxt.armed.eq(0), nxt.resume.eq(rsm), nxt.inwin.eq(0)] + (
                [nxt.early.eq(0)] if EC else [])

        with m.If(h[15]):
            m.d.comb += nxt.eq(CL.const({"armed": 1}))
        with m.Elif(cur.state == SEARCH):
            with m.If(dok[15] & (cur.armed | r_res)):
                m.d.comb += nxt.armed.eq(1)
                with m.If(~cur.inwin):
                    with m.If(hit):
                        m.d.comb += [nxt.inwin.eq(1), nxt.best_h.eq(dcnt15), nxt.bestn.eq(nd15), nxt.wcnt.eq(0)]
                with m.Else():
                    with m.If(better):
                        m.d.comb += [nxt.best_h.eq(dcnt15), nxt.bestn.eq(nd15)]
                    m.d.comb += nxt.wcnt.eq(cur.wcnt + 1)
                    with m.If(cur.wcnt == M.WIN - 1):
                        m.d.comb += [nxt.inwin.eq(0), nxt.state.eq(PRE), nxt.zeros.eq(0),
                                     nxt.target.eq(Mux(better, acq_nd, acq_bn))] + ([nxt.early.eq(0)] if EC else [])
        with m.Elif(dec15):
            m.d.comb += nxt.target.eq(tsum)
            with m.Switch(cur.state):
                with m.Case(PRE):
                    with m.If(weak):
                        m.d.comb += abort()
                    with m.Elif(bsym15 == 0):
                        m.d.comb += nxt.zeros.eq(cur.zeros + 1)
                        with m.If(cur.zeros == M.MAX_ZEROS):
                            m.d.comb += abort()
                    with m.Elif((bsym15 == (M.SFD & 0xF)) & (cur.zeros != 0)):
                        m.d.comb += nxt.state.eq(SFD2)
                    with m.Else():
                        m.d.comb += abort()
                with m.Case(SFD2):
                    with m.If((bsym15 == (M.SFD >> 4)) & ~weak):
                        m.d.comb += [nxt.state.eq(PHR0), nxt.rssi_hold.eq(cur.cand)]
                    with m.Else():
                        m.d.comb += abort()
                with m.Case(PHR0):
                    m.d.comb += [nxt.nib.eq(bsym15), nxt.state.eq(PHR1)]
                with m.Case(PHR1):
                    m.d.comb += [o_sof.eq(1), nxt.length.eq(ln), nxt.cnt.eq(0), nxt.crc.eq(0), nxt.ar.eq(0),
                                 nxt.seq.eq(0)]
                    with m.If(ln == 0):
                        m.d.comb += [o_eof.eq(1)] + abort()
                    with m.Else():
                        m.d.comb += nxt.state.eq(D0)
                with m.Case(D0):
                    m.d.comb += [nxt.nib.eq(bsym15), nxt.state.eq(D1)]
                with m.Case(D1):
                    m.d.comb += [o_stb.eq(1), nxt.crc.eq(crcn), nxt.cnt.eq(cur.cnt + 1), nxt.state.eq(D0)]
                    with m.If(cur.cnt == 0):
                        m.d.comb += nxt.ar.eq(byte[5])
                    with m.If(cur.cnt == 2):
                        m.d.comb += nxt.seq.eq(byte)
                    with m.If(lenhit):
                        m.d.comb += [o_eof.eq(1)] + abort()
        if EC:
            with m.If(~h[15] & ~dec15 & ehit & (cur.state == PRE) & (cur.zeros == 0)):
                m.d.comb += nxt.early.eq(1)
        m.d.comb += [o_ok.eq((nxt.crc == 0) & (nxt.length >= M.MIN_LEN_CRC)), o_ar.eq(nxt.ar), o_seq.eq(nxt.seq)]
        m.d.comb += [ct.wr_bin.eq(b[15]), ct.wr_en.eq(v[15]), ct.wr.eq(nxt)]
        live = v[15]
        nbusy = nxt.state != SEARCH
        with m.If(live):
            m.d.sync += [self.busy.bit_select(b[15], 1).eq(nbusy),
                         self.carrier.bit_select(b[15], 1).eq(nbusy & (
                             ((nxt.state != PRE) | (nxt.zeros != 0) | nxt.early) if EC else
                             ((nxt.state != PRE) | (nxt.zeros != 0))))]

        # ---------------------------------------------------------------- 10. next symbol end (clock 16), outputs
        st16 = Signal(3); tgt16 = Signal(16)
        m.d.sync += [st16.eq(nxt.state), tgt16.eq(nxt.target)]
        check_schedule(6, 16, MB)
        m.d.comb += [tg.wr_bin.eq(b[16]), tg.wr_en.eq(v[16]),
                     tg.wr.t.eq(~h[16] & (st16 != SEARCH) & (tgt16 == cnt[16]))]
        m.d.sync += [self.tag.eq(b[15]), self.sof.eq(live & o_sof), self.stb.eq(live & o_stb),
                     self.length.eq(nxt.length), self.rssi.eq(cur.rssi_hold), self.data.eq(byte)]
        e_tag = Signal(range(MB)); e_v = Signal(); e_ok = Signal(); e_ar = Signal(); e_seq = Signal(8)
        m.d.sync += [e_tag.eq(b[15]), e_v.eq(live & o_eof), e_ok.eq(o_ok), e_ar.eq(o_ar), e_seq.eq(o_seq)]
        m.d.sync += [self.eof_tag.eq(e_tag), self.eof.eq(e_v), self.crc_ok.eq(e_ok), self.ack_req.eq(e_ar),
                     self.seq.eq(e_seq)]
        return m


# Clocks by which each output is later than a ZigbeeRx's on the same bus (bank period 12, measured and checked by
# tests/test_fold.py): frame events 530 clocks = 4.42 us at 120 MHz (48 visits of the folded evaluator against
# ZigbeeRx's 48 back-to-back clocks); busy rises one clock later than it falls (a rise comes from the search window,
# DELAY whole samples late, a fall from a symbol decision); energy is 2 clocks EARLIER (a shorter pipeline).
LATENCY = {"sof": 530, "stb": 530, "eof": 530, "busy_up": 531, "busy_down": 530, "carrier_up": 530,
           "carrier_down": 530, "energy": -2}
# early_carrier: a ZigbeeRx raises carrier after its 48 serial evaluator clocks, which start one sample after the symbol
# end; the bank raises it from the search count of the first of the three offset samples that passes (target - 1,
# target or target + 1), 15 clocks after that sample. So the bank's carrier rise comes EARLIER than a ZigbeeRx's: 70
# clocks when the target - 1 sample passes (every frame measured: tests/test_fold.py test_early_carrier_rises_with_zigbeerx
# and the recorded-air bench), 58 / 46 when only target / target + 1 does (one sample = 12 clocks less each).
EARLY_CARRIER_LEAD = (46, 70)
