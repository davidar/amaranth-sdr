"""IEEE 802.15.4 2.4 GHz O-QPSK receiver: 10 MS/s complex samples in, PSDU bytes out.

Non-coherent (the bit-exact reference is `model.rx_model`; read its comments for the algorithm):

  x[n] -> b[n] = sign Im(x[n] conj(x[n-5]))          one time-shared multiplier, 4 products/sample
       -> 162-bit history of b                         (one symbol = 160 samples, +2 for timing)
       -> search: 155-bit match against symbol 0 every sample; first hit >= T_ACQ opens a 4-sample
          window, its peak fixes the symbol timing
       -> sync: at each symbol end (and one sample either side) snapshot the history, then match
          16 symbols x 3 offsets serially (one per clock) and keep the best; the offset of the best
          match steers the timing by one sample per symbol (tracks the +-80 ppm clock error)
       -> preamble zeros, SFD (7, A), PHR, PSDU nibbles; CRC-16 checked in-line.

Needs at least 4 clocks between input strobes (12 in the system at 120 MHz / 10 MS/s). All adders
are <= 8 bits except the 16/22-bit RSSI and timing counters (one adder between registers each); the
32-bit compare after the multiplier is split into two registered 16-bit halves.
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from amaranth_ieee802154 import model as M
from amaranth_dsp.logenc import log_encode

SEARCH, PRE, SFD2, PHR0, PHR1, D0, D1 = range(7)


def _crc16_byte_map():
    """For each next-state bit, the set of (crc bit indices, byte bit indices) it XORs."""
    st = [(frozenset([b]), frozenset()) for b in range(16)]
    for k in range(8):
        fb = (st[0][0], st[0][1] ^ frozenset([k]))
        nxt = [st[b + 1] if b < 15 else (frozenset(), frozenset()) for b in range(16)]
        for b in range(16):
            if (0x8408 >> b) & 1:
                nxt[b] = (nxt[b][0] ^ fb[0], nxt[b][1] ^ fb[1])
        st = nxt
    return st


_CRC_MAP = _crc16_byte_map()


def crc16_byte(crc, byte):
    """Reflected CRC-16 (0x8408), one byte, LSB first: combinational, flattened to one XOR per bit."""
    bits = []
    for cs, bs in _CRC_MAP:
        terms = [crc[c] for c in sorted(cs)] + [byte[b] for b in sorted(bs)]
        v = Const(0, 1)
        for t in terms:
            v = v ^ t
        bits.append(v)
    return Cat(*bits)


def popcount_pipe(m, x, carry, name):
    """Three-stage pipelined popcount of `x` (<= 160 bits). `carry` is a list of signals delayed
    alongside. Returns (count, delayed_carry): both valid 3 clocks after x/carry."""
    w = len(x)
    groups = [x[k:min(k + 8, w)] for k in range(0, w, 8)]
    s1 = [Signal(4, name=f"{name}_s1_{k}") for k in range(len(groups))]
    m.d.sync += [s.eq(sum(g[b] for b in range(len(g)))) for s, g in zip(s1, groups)]
    s2 = []
    for k in range(0, len(s1), 4):
        s = Signal(6, name=f"{name}_s2_{k // 4}")
        m.d.sync += s.eq(sum(s1[k:k + 4]))
        s2.append(s)
    s3 = Signal(8, name=f"{name}_cnt")
    m.d.sync += s3.eq(sum(s2))
    out = []
    for c in carry:
        prev = c
        for st in range(3):
            d = Signal.like(c, name=f"{name}_{c.name}_d{st}")
            m.d.sync += d.eq(prev)
            prev = d
        out.append(prev)
    return s3, out


class ZigbeeRx(wiring.Component):
    """Ports follow amaranth_dsp.ddc's naming: the sample stream comes in as i_in/q_in/stb_in, the
    byte stream goes out as data/stb (the spec's `stb` for bytes)."""

    def __init__(self):
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
            "data": Out(8), "stb": Out(1),
            "sof": Out(1), "length": Out(7),
            "eof": Out(1), "crc_ok": Out(1), "ack_req": Out(1), "seq": Out(8),
            "rssi": Out(16),
            "busy": Out(1),          # locked to a frame (from acquisition to abort/eof)
            "energy": Out(8),        # the RSSI filter's output every sample, log-encoded like rssi (for CCA)
            "carrier": Out(1),       # busy past the first confirmed preamble symbol (CCA carrier sense; false
                                     # acquisitions in noise, ~1300/s, almost never get that far)
        })

    def elaborate(self, platform):
        m = Module()
        L = M.SYM_LEN

        # ---------------- front end: one shared multiplier ----------------
        vs = Signal(13)                       # vs[k]: stb_in was high k+1 clocks ago
        m.d.sync += vs.eq(Cat(self.stb_in, vs[:-1]))

        dl_i = [Signal(signed(16), name=f"dl_i{k}") for k in range(M.SPS)]
        dl_q = [Signal(signed(16), name=f"dl_q{k}") for k in range(M.SPS)]
        xi = Signal(signed(16)); xq = Signal(signed(16))
        oi = Signal(signed(16)); oq = Signal(signed(16))
        with m.If(self.stb_in):
            m.d.sync += [xi.eq(self.i_in), xq.eq(self.q_in), oi.eq(dl_i[-1]), oq.eq(dl_q[-1])]
            m.d.sync += [dl_i[0].eq(self.i_in), dl_q[0].eq(self.q_in)]
            m.d.sync += [dl_i[k].eq(dl_i[k - 1]) for k in range(1, M.SPS)]
            m.d.sync += [dl_q[k].eq(dl_q[k - 1]) for k in range(1, M.SPS)]

        # Operand select -> opa/opb; then a plain DSP pipeline: ma/mb (input regs, feed only the
        # multiplier) -> prod (product reg) -> prod_r (output reg). Product of operands selected at
        # vs[k] is in prod_r during vs[k+4].
        opa = Signal(signed(16)); opb = Signal(signed(16))
        ma = Signal(signed(16)); mb = Signal(signed(16))
        prod = Signal(signed(32)); prod_r = Signal(signed(32))
        m.d.sync += [ma.eq(opa), mb.eq(opb), prod.eq(ma * mb), prod_r.eq(prod)]
        with m.If(vs[0]):
            m.d.sync += [opa.eq(xq), opb.eq(oi)]
        with m.If(vs[1]):
            m.d.sync += [opa.eq(xi), opb.eq(oq)]
        with m.If(vs[2]):
            m.d.sync += [opa.eq(xi), opb.eq(xi)]
        with m.If(vs[3]):
            m.d.sync += [opa.eq(xq), opb.eq(xq)]
        p1 = Signal(signed(32)); p2 = Signal(signed(32)); p3 = Signal(signed(32)); p4 = Signal(signed(32))
        gt_hi = Signal(); eq_hi = Signal(); gt_lo = Signal()       # p1 > p2, split in two 16-bit halves
        with m.If(vs[4]):
            m.d.sync += p1.eq(prod_r)           # q[n] i[n-5]
        with m.If(vs[5]):
            m.d.sync += p2.eq(prod_r)           # i[n] q[n-5]
        with m.If(vs[6]):
            m.d.sync += [p3.eq(prod_r), gt_hi.eq(p1[16:].as_signed() > p2[16:].as_signed()),
                         eq_hi.eq(p1[16:] == p2[16:]), gt_lo.eq(p1[:16] > p2[:16])]
        bit = gt_hi | (eq_hi & gt_lo)
        with m.If(vs[7]):
            m.d.sync += p4.eq(prod_r)

        # bit history: hist[p] = b[tag - 161 + p], newest at the top
        hist = Signal(L + 2)
        tag = Signal(16)                      # sample index of hist[-1]
        ncnt = Signal(16)
        with m.If(vs[7]):
            m.d.sync += [hist.eq(Cat(hist[1:], bit)), tag.eq(ncnt), ncnt.eq(ncnt + 1)]

        # RSSI: acc += min((i^2+q^2) >> 6, 2^24-1) - (acc >> 6); reported log-encoded (amaranth_dsp.logenc)
        pws = Signal(33); pw = Signal(24); dlt = Signal(signed(26)); acc = Signal(30)
        nr = Signal(16); cand = Signal(16); latch = Signal()
        target = Signal(16); tgt1 = Signal(16)
        tgt_upd = Signal(); tgt_ok = Signal()      # tgt1 = target + 1 follows one clock later
        with m.If(vs[8]):
            m.d.sync += pws.eq(p3 + p4)
        with m.If(vs[9]):
            m.d.sync += pw.eq(Mux(pws[30:] != 0, 0xFFFFFF, pws[6:30]))
        with m.If(vs[10]):
            m.d.sync += dlt.eq(pw - acc[6:])
        acc_new = Signal(30)
        m.d.comb += acc_new.eq(acc + dlt)
        with m.If(vs[11]):
            m.d.sync += [acc.eq(acc_new), nr.eq(nr + 1)]
            m.d.sync += latch.eq(nr == target)
        le = Signal(8)
        m.d.comb += le.eq(log_encode(acc[6:]))
        with m.If(vs[12] & latch):                 # acc now holds the sum after sample `target`
            m.d.sync += cand.eq(le)
        with m.If(vs[12]):
            m.d.sync += self.energy.eq(le)

        # ---------------- search correlator (symbol 0, every sample) ----------------
        fp = [Const(p, 32) for p in M.FPAT]

        def expand(p32):
            return Cat(*[p32[p // M.SPS] for p in range(L)])

        emask = Const(M.EMASK, L)
        sv = Signal(); stg = Signal(16)
        m.d.comb += [sv.eq(vs[8]), stg.eq(tag)]
        s_h, (s_v, s_tag) = popcount_pipe(m, (hist[2:] ^ expand(fp[0])) & emask, [sv, stg], "srch")

        # ---------------- symbol evaluator (sync) ----------------
        state = Signal(range(7), init=SEARCH)
        snap = Signal(L + 2)
        eval_run = Signal(); eo = Signal(2); es = Signal(4)
        with m.If(vs[8] & (state != SEARCH) & tgt_ok & (tag == tgt1)):
            m.d.sync += [snap.eq(hist), eval_run.eq(1), eo.eq(0), es.eq(0)]
        with m.Elif(eval_run):
            m.d.sync += es.eq(es + 1)
            with m.If(es == 15):
                m.d.sync += eo.eq(eo + 1)
                with m.If(eo == 2):
                    m.d.sync += eval_run.eq(0)

        fpa = Array(fp)
        ex = Signal(L); e_v = Signal(); e_s = Signal(4); e_o = Signal(2); e_last = Signal()
        win = Mux(eo == 0, snap[1:L + 1], Mux(eo == 1, snap[0:L], snap[2:L + 2]))
        m.d.sync += [
            ex.eq((win ^ expand(fpa[es])) & emask),
            e_v.eq(eval_run), e_s.eq(es), e_o.eq(eo), e_last.eq(eval_run & (eo == 2) & (es == 15)),
        ]
        e_h, (d_v, d_s, d_o, d_last) = popcount_pipe(m, ex, [e_v, e_s, e_o, e_last], "eval")

        bh = Signal(8, init=255); bsym = Signal(4); bo = Signal(2)
        dec = Signal()
        m.d.sync += dec.eq(0)
        with m.If(d_v):
            first = (d_s == 0) & (d_o == 0)
            with m.If(first | (e_h < bh)):
                m.d.sync += [bh.eq(e_h), bsym.eq(d_s), bo.eq(d_o)]
            with m.If(d_last):
                m.d.sync += dec.eq(1)

        # ---------------- frame state machine ----------------
        armed = Signal(init=1); resume = Signal(16)
        inwin = Signal(); best_h = Signal(8); bestn = Signal(16); wcnt = Signal(2)
        zeros = Signal(4); nib = Signal(4); cnt = Signal(7)
        crc = Signal(16); b0 = Signal(8); b2 = Signal(8); rssi_hold = Signal(16)
        pend_eof = Signal()

        m.d.sync += [self.stb.eq(0), self.sof.eq(0), self.eof.eq(0), pend_eof.eq(0)]
        m.d.comb += self.busy.eq(state != SEARCH)
        m.d.comb += self.carrier.eq((state != SEARCH) & ((state != PRE) | (zeros != 0)))

        def set_target(v):
            return [target.eq(v), tgt_upd.eq(1), tgt_ok.eq(0)]

        m.d.sync += tgt_upd.eq(0)
        with m.If(tgt_upd):
            m.d.sync += [tgt1.eq(target + 1), tgt_ok.eq(1)]

        # acquisition: the window's peak is registered first, the target is computed a clock later
        acq_go = Signal()
        m.d.sync += acq_go.eq(0)
        with m.If(acq_go):
            m.d.sync += set_target(bestn + L)

        # search
        # one more register stage: the threshold and resume compares leave the popcount output
        r_v = Signal(); r_h = Signal(8); r_tag = Signal(16); r_hit = Signal(); r_res = Signal()
        m.d.sync += [r_v.eq(s_v), r_h.eq(s_h), r_tag.eq(s_tag),
                     r_hit.eq(s_h <= M.NBITS - M.T_ACQ), r_res.eq(s_tag == resume)]
        with m.If(r_v & (state == SEARCH)):
            with m.If(armed | r_res):
                m.d.sync += armed.eq(1)
                with m.If(~inwin):
                    with m.If(r_hit):
                        m.d.sync += [inwin.eq(1), best_h.eq(r_h), bestn.eq(r_tag), wcnt.eq(0)]
                with m.Else():
                    better = r_h < best_h
                    with m.If(better):
                        m.d.sync += [best_h.eq(r_h), bestn.eq(r_tag)]
                    m.d.sync += wcnt.eq(wcnt + 1)
                    with m.If(wcnt == M.WIN - 1):
                        m.d.sync += [inwin.eq(0), state.eq(PRE), zeros.eq(0), acq_go.eq(1),
                                     tgt_ok.eq(0)]

        # symbol decisions
        weak = bh > (M.NBITS - M.T_SYM)

        def abort():
            return [state.eq(SEARCH), armed.eq(0), resume.eq(target + M.RESUME), inwin.eq(0)]

        with m.If(dec):
            m.d.sync += set_target(target + Mux(bo == 1, L - 1, Mux(bo == 2, L + 1, L)))
            with m.Switch(state):
                with m.Case(PRE):
                    with m.If(weak):
                        m.d.sync += abort()
                    with m.Elif(bsym == 0):
                        m.d.sync += zeros.eq(zeros + 1)
                        with m.If(zeros == M.MAX_ZEROS):
                            m.d.sync += abort()
                    with m.Elif((bsym == (M.SFD & 0xF)) & (zeros != 0)):
                        m.d.sync += state.eq(SFD2)
                    with m.Else():
                        m.d.sync += abort()
                with m.Case(SFD2):
                    with m.If((bsym == (M.SFD >> 4)) & ~weak):
                        m.d.sync += [state.eq(PHR0), rssi_hold.eq(cand)]
                    with m.Else():
                        m.d.sync += abort()
                with m.Case(PHR0):
                    m.d.sync += [nib.eq(bsym), state.eq(PHR1)]
                with m.Case(PHR1):
                    ln = Cat(nib, bsym[:3])
                    m.d.sync += [self.sof.eq(1), self.length.eq(ln), self.rssi.eq(rssi_hold),
                                 cnt.eq(0), crc.eq(0), b0.eq(0), b2.eq(0)]
                    with m.If(ln == 0):
                        m.d.sync += [pend_eof.eq(1)] + abort()
                    with m.Else():
                        m.d.sync += state.eq(D0)
                with m.Case(D0):
                    m.d.sync += [nib.eq(bsym), state.eq(D1)]
                with m.Case(D1):
                    byte = Cat(nib, bsym)
                    m.d.sync += [self.data.eq(byte), self.stb.eq(1), crc.eq(crc16_byte(crc, byte)),
                                 cnt.eq(cnt + 1), state.eq(D0)]
                    with m.If(cnt == 0):
                        m.d.sync += b0.eq(byte)
                    with m.If(cnt == 2):
                        m.d.sync += b2.eq(byte)
                    with m.If(cnt + 1 == self.length):
                        m.d.sync += [pend_eof.eq(1)] + abort()

        with m.If(pend_eof):
            m.d.sync += [self.eof.eq(1), self.crc_ok.eq((crc == 0) & (self.length >= M.MIN_LEN_CRC)),
                         self.ack_req.eq(b0[5]), self.seq.eq(b2)]
        return m
