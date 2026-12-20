r"""DsssRx: streaming 802.11 DSSS receiver of the access point (1 and 2 Mbit/s, long and short preamble; CCK 5.5/11
Mbit/s header only). Bit-exact to dsss_fixed.py (DsssRxModel); DSSS_NOTES.md has the design.

    y (20 MS/s, 16-bit, shared with the OFDM receiver) -> Barker correlator -> |z| -> per-phase boxcar E, sum S
      -> idle: hit / blocks / acquisition
      -> frame: per-symbol window, masked differential rake d -> phase reference R, decision -> descrambler
         -> SFD -> PHY header (CRC-16) -> RXSTART -> PSDU bytes (CRC-32, RA) -> RXEND (+ ack request)

Timing: one sync domain (120 MHz), input strobe y_stb never closer than 6 clocks (WifiFront's decimator output).
The sample pipeline is 7 clocks deep; the per-symbol processor takes at most ~12 clocks and a symbol window is at
least 8 samples (48 clocks), so nothing ever waits.

Index convention (dsss_fixed): n counts y samples from reset (24-bit, wraps; only differences and equalities are
used). Every event carries ev_n = the n of the sample at whose window end (or CCK countdown end) it happened.

Ports
  in:  y_i, y_q, y_stb; det_r (8, DET_R/8 = max/mean), det_run (4), s_min (16: S >= s_min << 8), rake (2), mac (48,
       octet 0 = bits 7:0), dq_conj (1), blank (1: hold idle; sampled at block and window ends)
  out: n (24), busy (frame in progress, CCA for the AP's MAC), ev_n (24)
       rx_start (pulse) + rate (2: 1, 2, 5.5, 11), short, length_us (16), nbytes (12), service (8)
       byte_stb (pulse) + byte (8)
       rx_end (pulse) + fcs_ok, ra_match, ack, cck
       ack_req (pulse, with rx_end when ack) + ack_ra (48, octet 0 = bits 7:0), ack_dur (16)
       counters: acq, sync_timeout, hdr_crc, hdr_bad, frames, fcs_ok, cck, ack_req (16 bits each, wrapping)

Implemented from IEEE Std 802.11-2024.
"""
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from . import dsss_fixed as M

IDX = 24
ACC_W = 46
CW = 20                       # correlator full width before >> 3 (|sum| <= 20 x 2^15)


def _sx(v, w):
    """sign-extend-safe slice helper: v.as_signed() of width w."""
    return v[:w].as_signed()


class DsssRx(wiring.Component):
    def __init__(self):
        sig = {
            "y_i": In(signed(16)), "y_q": In(signed(16)), "y_stb": In(1),
            "det_r": In(8, init=M.DET_R), "det_run": In(4, init=M.DET_RUN), "s_min": In(16, init=M.S_MIN >> 8),
            "rake": In(2, init=M.RAKE), "mac": In(48), "dq_conj": In(1), "blank": In(1),
            "n": Out(IDX), "busy": Out(1), "ev_n": Out(IDX),
            "rx_start": Out(1), "rate": Out(2), "short": Out(1), "length_us": Out(16), "nbytes": Out(12),
            "service": Out(8),
            "byte_stb": Out(1), "byte": Out(8),
            "rx_end": Out(1), "fcs_ok": Out(1), "ra_match": Out(1), "ack": Out(1), "cck": Out(1), "lost": Out(1),
            "ack_req": Out(1), "ack_ra": Out(48), "ack_dur": Out(16),
        }
        for k in M.CNT:
            sig["cnt_" + k] = Out(16)
        super().__init__(sig)

    def elaborate(self, platform):
        m = Module()
        SPS = M.SPS

        # ------------------------------------------------------------------ sample counter, phase, delay line
        n = Signal(IDX); ph = Signal(range(SPS))
        dr = [Signal(signed(16), name=f"dyr{k}") for k in range(SPS)]     # dr[k] = y[n - k] after the strobe
        di = [Signal(signed(16), name=f"dyi{k}") for k in range(SPS)]
        n0 = Signal(IDX); ph0 = Signal(range(SPS))
        with m.If(self.y_stb):
            m.d.sync += [dr[0].eq(self.y_i), di[0].eq(self.y_q), n.eq(n + 1), n0.eq(n), ph0.eq(ph),
                         ph.eq(Mux(ph == SPS - 1, 0, ph + 1))]
            m.d.sync += [dr[k].eq(dr[k - 1]) for k in range(1, SPS)] + [di[k].eq(di[k - 1]) for k in range(1, SPS)]
        m.d.comb += self.n.eq(n)
        v = Signal(9)
        m.d.sync += v.eq(Cat(self.y_stb, v[:-1]))
        N = [Signal(IDX, name=f"N{k}") for k in range(9)]
        P = [Signal(range(SPS), name=f"P{k}") for k in range(9)]
        m.d.comb += [N[0].eq(n0), P[0].eq(ph0)]
        for k in range(1, 9):
            m.d.sync += [N[k].eq(N[k - 1]), P[k].eq(P[k - 1])]

        # ------------------------------------------------------------------ stage 1-2: correlator
        # z[n] = (sum_j b_j y[n-19+j]) >> 3; y[n-19+j] = d[19-j]
        coef = M.COEF
        groups = [range(0, 5), range(5, 10), range(10, 15), range(15, 20)]
        pr_ = [Signal(signed(CW), name=f"cpr{g}") for g in range(4)]
        pi_ = [Signal(signed(CW), name=f"cpi{g}") for g in range(4)]
        with m.If(v[0]):
            for g, js in enumerate(groups):
                sr = 0; si = 0
                for j in js:
                    if coef[j] > 0:
                        sr = sr + dr[SPS - 1 - j]; si = si + di[SPS - 1 - j]
                    else:
                        sr = sr - dr[SPS - 1 - j]; si = si - di[SPS - 1 - j]
                m.d.sync += [pr_[g].eq(sr), pi_[g].eq(si)]
        zr = Signal(signed(M.Z_W)); zi = Signal(signed(M.Z_W))
        with m.If(v[1]):
            m.d.sync += [zr.eq((pr_[0] + pr_[1] + pr_[2] + pr_[3]) >> M.Z_SHIFT),
                         zi.eq((pi_[0] + pi_[1] + pi_[2] + pi_[3]) >> M.Z_SHIFT)]
        # warm-up counters (memories are not reset)
        fill = Signal(range(M.NB * SPS + 1))
        with m.If(v[2] & (fill != M.NB * SPS)):
            m.d.sync += fill.eq(fill + 1)
        # ------------------------------------------------------------------ stage 3: |z|, histories, products
        # z history: 32 deep, async read of z[n - 20]
        m.submodules.zh = zh = memory.Memory(shape=2 * M.Z_W, depth=32, init=[])
        zhw = zh.write_port(); zhr = zh.read_port(domain="comb")
        m.d.comb += [zhw.addr.eq(N[2][:5]), zhw.data.eq(Cat(zr, zi)), zhw.en.eq(v[2]),
                     zhr.addr.eq(N[2][:5] - SPS)]
        z20r = Signal(signed(M.Z_W)); z20i = Signal(signed(M.Z_W))
        old_ok = Signal()
        m.d.comb += old_ok.eq(fill >= SPS)
        a3 = Signal(M.A_W); z3r = Signal(signed(M.Z_W)); z3i = Signal(signed(M.Z_W))
        with m.If(v[2]):
            m.d.sync += [a3.eq(Mux(zr < 0, -zr, zr) + Mux(zi < 0, -zi, zi)), z3r.eq(zr), z3i.eq(zi),
                         z20r.eq(Mux(old_ok, zhr.data[:M.Z_W].as_signed(), 0)),
                         z20i.eq(Mux(old_ok, zhr.data[M.Z_W:].as_signed(), 0))]
        # a history: 512 deep, a[n - 320] (sync read issued at stage 2)
        m.submodules.ah = ah = memory.Memory(shape=M.A_W, depth=512, init=[])
        ahw = ah.write_port(); ahr = ah.read_port(domain="sync")
        m.d.comb += [ahr.addr.eq(N[2][:9] - M.NB * SPS), ahr.en.eq(v[2]),
                     ahw.addr.eq(N[3][:9]), ahw.data.eq(a3), ahw.en.eq(v[3])]
        aold_ok = Signal()
        with m.If(v[2]):
            m.d.sync += aold_ok.eq(fill == M.NB * SPS)
        # E per phase: 32-deep LUT RAM, async read at stage 3
        m.submodules.em = em = memory.Memory(shape=M.E_W, depth=32, init=[])
        emw = em.write_port(); emr = em.read_port(domain="comb")
        eold_ok = Signal()
        with m.If(v[2]):
            m.d.sync += eold_ok.eq(old_ok)
        m.d.comb += emr.addr.eq(P[3])
        # products
        p_rr = Signal(signed(2 * M.Z_W)); p_ii = Signal(signed(2 * M.Z_W))
        p_ir = Signal(signed(2 * M.Z_W)); p_ri = Signal(signed(2 * M.Z_W))
        E4 = Signal(M.E_W); Eph4 = Signal(M.E_W)
        with m.If(v[3]):
            eph = Mux(eold_ok, emr.data, 0)
            aold = Mux(aold_ok, ahr.data, 0)
            enew = eph + a3 - aold
            m.d.sync += [p_rr.eq(z3r * z20r), p_ii.eq(z3i * z20i), p_ir.eq(z3i * z20r), p_ri.eq(z3r * z20i),
                         E4.eq(enew), Eph4.eq(eph)]
        m.d.comb += [emw.addr.eq(P[3]), emw.data.eq(Mux(eold_ok, emr.data, 0) + a3 - Mux(aold_ok, ahr.data, 0)),
                     emw.en.eq(v[3])]
        # ------------------------------------------------------------------ stage 5: S, prod sums
        S5 = Signal(M.S_W); E5 = Signal(M.E_W)
        pr5 = Signal(signed(2 * M.Z_W + 1)); pi5 = Signal(signed(2 * M.Z_W + 1))
        Sacc = Signal(M.S_W)
        with m.If(v[4]):
            snew = Sacc + E4 - Eph4
            m.d.sync += [Sacc.eq(snew), S5.eq(snew), E5.eq(E4), pr5.eq(p_rr + p_ii), pi5.eq(p_ir - p_ri)]
        # ------------------------------------------------------------------ stage 6: detection product, shift
        sh = Signal(range(2 * M.E_W + 1))
        dS6 = Signal(M.S_W + 8); E6 = Signal(M.E_W); S6 = Signal(M.S_W); warm6 = Signal()
        prs6r = Signal(signed(2 * M.Z_W + 1)); prs6i = Signal(signed(2 * M.Z_W + 1))
        with m.If(v[5]):
            m.d.sync += [dS6.eq(S5 * self.det_r), E6.eq(E5), S6.eq(S5), prs6r.eq(pr5 >> sh), prs6i.eq(pi5 >> sh),
                         warm6.eq(aold_ok)]
        # ------------------------------------------------------------------ stage 7: hit, FSM
        hit = Signal()
        m.d.comb += hit.eq((E6 * M.DET_MUL >= dS6) & (S6 >= (self.s_min << 8)) & warm6)
        stb7 = v[6]
        n7 = N[6]; ph7 = P[6]
        E7 = E6

        # block statistics (always)
        bmax = Signal(M.E_W); bmin = Signal(M.E_W); barg = Signal(IDX); bany = Signal()
        first_b = ph7 == 0
        bmax_f = Signal(M.E_W); bmin_f = Signal(M.E_W); barg_f = Signal(IDX); bany_f = Signal()
        m.d.comb += [
            bmax_f.eq(Mux(first_b | (E7 > bmax), E7, bmax)),
            barg_f.eq(Mux(first_b | (E7 > bmax), n7, barg)),
            bmin_f.eq(Mux(first_b | (E7 < bmin), E7, bmin)),
            bany_f.eq(Mux(first_b, hit, bany | hit)),
        ]
        with m.If(stb7):
            m.d.sync += [bmax.eq(bmax_f), bmin.eq(bmin_f), barg.eq(barg_f), bany.eq(bany_f)]

        # states
        IDLE, GAP, FRAME, CCK = range(4)
        st = Signal(2)
        SY, HD, PS = range(3)          # frame sub-state (owned by the symbol processor)
        sub = Signal(2)
        run = Signal(4)
        gap_until = Signal(IDX); cck_until = Signal(IDX)
        t = Signal(IDX); wend = Signal(IDX)
        emax = Signal(M.E_W); emin = Signal(M.E_W)
        cmax = Signal(M.E_W); cmin = Signal(M.E_W); carg = Signal(IDX); wfirst = Signal()
        accr = Signal(signed(ACC_W)); acci = Signal(signed(ACC_W))
        locked = Signal()
        m.d.comb += self.busy.eq((st == FRAME) | (st == CCK))

        # counters
        cnt = {k: Signal(16, name="c_" + k) for k in M.CNT}
        for k in M.CNT:
            m.d.comb += getattr(self, "cnt_" + k).eq(cnt[k])

        # symbol processor interface
        go = Signal(); go_dr = Signal(signed(M.D_W)); go_di = Signal(signed(M.D_W)); go_n = Signal(IDX)
        pend_end = Signal()            # processor asks the sample FSM to go to GAP (frame over)
        pend_end_n = Signal(IDX)
        pend_cck = Signal(); pend_cck_until = Signal(IDX)
        m.d.sync += go.eq(0)

        idle_now = (st == IDLE) | ((st == GAP) & (n7 == gap_until))
        # bitlen of bmax_f for sh
        bl = Signal(range(M.E_W + 1))
        for i in range(M.E_W):
            with m.If(bmax_f[i]):
                m.d.comb += bl.eq(i + 1)

        def sat(x, w):
            hi = (1 << (w - 1)) - 1
            return Mux(x > hi, hi, Mux(x < -hi - 1, -hi - 1, x))

        # window values including this sample
        mask = Signal()
        dE = Signal(signed(M.E_W + 2))
        m.d.comb += dE.eq(E7 - emin)
        m.d.comb += mask.eq((dE << self.rake) >= (emax - emin))
        accr_f = Signal(signed(ACC_W)); acci_f = Signal(signed(ACC_W))
        m.d.comb += [accr_f.eq(Mux(wfirst, 0, accr) + Mux(mask, prs6r, 0)),
                     acci_f.eq(Mux(wfirst, 0, acci) + Mux(mask, prs6i, 0))]
        cmax_f = Signal(M.E_W); cmin_f = Signal(M.E_W); carg_f = Signal(IDX)
        m.d.comb += [cmax_f.eq(Mux(wfirst | (E7 > cmax), E7, cmax)), carg_f.eq(Mux(wfirst | (E7 > cmax), n7, carg)),
                     cmin_f.eq(Mux(wfirst | (E7 < cmin), E7, cmin))]
        o = Signal(signed(IDX))
        m.d.comb += o.eq(carg_f - t)
        delta = Signal(signed(6))
        with m.If(locked):
            m.d.comb += delta.eq(Mux(o > 0, 1, Mux(o < 0, -1, 0)))
        with m.Else():
            m.d.comb += delta.eq(Mux(o > M.DMAX_ACQ_HI, M.DMAX_ACQ_HI, Mux(o < M.DMAX_ACQ_LO, M.DMAX_ACQ_LO, o)))
        tnew = Signal(IDX)
        m.d.comb += tnew.eq(t + SPS + delta)

        ev_n_sample = Signal(IDX)
        # outputs default
        m.d.sync += [self.rx_start.eq(0), self.byte_stb.eq(0), self.rx_end.eq(0), self.ack_req.eq(0)]

        cck_end_now = Signal()
        m.d.comb += cck_end_now.eq(0)
        with m.If(stb7):
            with m.Switch(st):
                with m.Case(FRAME):
                    m.d.sync += [accr.eq(accr_f), acci.eq(acci_f), cmax.eq(cmax_f), cmin.eq(cmin_f),
                                 carg.eq(carg_f), wfirst.eq(0)]
                    with m.If(n7 == wend):
                        with m.If(self.blank):
                            m.d.sync += [st.eq(GAP), gap_until.eq(n7 + M.IDLE_GAP), run.eq(0)]
                        with m.Else():
                            m.d.sync += [emax.eq(cmax_f), emin.eq(cmin_f), t.eq(tnew), wend.eq(tnew + M.WPOST),
                                         wfirst.eq(1), go.eq(1), go_dr.eq(sat(accr_f, M.D_W)),
                                         go_di.eq(sat(acci_f, M.D_W)), go_n.eq(n7)]
                with m.Case(CCK):
                    with m.If(n7 == cck_until):
                        m.d.comb += cck_end_now.eq(1)
                        m.d.sync += [st.eq(GAP), gap_until.eq(n7 + M.IDLE_GAP), run.eq(0),
                                     self.rx_end.eq(1), self.fcs_ok.eq(0), self.ra_match.eq(0), self.ack.eq(0),
                                     self.cck.eq(1), self.lost.eq(0), self.ev_n.eq(n7)]
                with m.Default():
                    with m.If(idle_now):
                        m.d.sync += st.eq(IDLE)
                        with m.If(ph7 == SPS - 1):
                            with m.If(self.blank):
                                m.d.sync += run.eq(0)
                            with m.Elif(bany_f):
                                with m.If(run + 1 >= self.det_run):
                                    # acquire
                                    near = (n7 - barg_f)[:IDX] < 8
                                    tt = barg_f + Mux(near, SPS, 2 * SPS)
                                    m.d.sync += [st.eq(FRAME), run.eq(0), emax.eq(bmax_f), emin.eq(bmin_f),
                                                 sh.eq(Mux(2 * bl > M.SH_K, 2 * bl - M.SH_K, 0)),
                                                 t.eq(tt), wend.eq(tt + M.WPOST), wfirst.eq(1), locked.eq(0),
                                                 cnt["acq"].eq(cnt["acq"] + 1)]
                                with m.Else():
                                    m.d.sync += run.eq(run + 1)
                            with m.Else():
                                m.d.sync += run.eq(0)

        # ------------------------------------------------------------------ symbol processor
        R_r = Signal(signed(M.R_W), init=M.R_INIT); R_i = Signal(signed(M.R_W))
        desc = Signal(7); sr24 = Signal(24); nsym = Signal(8); short = Signal()
        lastb = Signal(); lastv = Signal(); rl = Signal(5); seen = Signal(); weak = Signal(4)
        hdr = Signal(48); hcnt = Signal(6); crc16 = Signal(16)
        rate = Signal(2); nbytes = Signal(12); nbit = Signal(15); byte = Signal(8); nby = Signal(12)
        crc32 = Signal(32); ra_ok = Signal()
        fc0 = Signal(8); fc1 = Signal(8); dur = Signal(16); qos = Signal(8); ta = Signal(48)
        pdr = Signal(signed(M.D_W)); pdi = Signal(signed(M.D_W)); pn = Signal(IDX)
        ur = Signal(signed(2 * M.D_W + 2)); ui = Signal(signed(2 * M.D_W + 2))
        m_rr = Signal(signed(M.D_W + 18)); m_ii = Signal(signed(M.D_W + 18))
        m_ir = Signal(signed(M.D_W + 18)); m_ri = Signal(signed(M.D_W + 18))
        rbits = Signal(2); nrb = Signal(2); bidx = Signal(2)
        dqs = Signal()
        Rr8 = Signal(signed(18)); Ri8 = Signal(signed(18))
        m.d.comb += [Rr8.eq(R_r >> M.R_DROP), Ri8.eq(R_i >> M.R_DROP)]

        PI, PMUL, PSUM, PDEC, PBIT, PHDR, PEND, PTO = range(8)
        ps = Signal(3)

        # acquisition resets the processor state
        acq_now = Signal()
        m.d.comb += acq_now.eq(stb7 & idle_now & (st != FRAME) & (st != CCK) & (ph7 == SPS - 1) & ~self.blank &
                               bany_f & (run + 1 >= self.det_run))
        with m.If(acq_now):
            m.d.sync += [lastv.eq(0), rl.eq(0), seen.eq(0), weak.eq(0)]
            m.d.sync += [R_r.eq(M.R_INIT), R_i.eq(0), desc.eq(0), sr24.eq(0), nsym.eq(0), sub.eq(SY),
                         short.eq(0), ps.eq(PI)]

        def end_frame(nn):
            return [st.eq(GAP), gap_until.eq(nn + M.IDLE_GAP), run.eq(0), ps.eq(PI)]

        dq_now = Signal()
        m.d.comb += dq_now.eq(((sub == HD) & short) | ((sub == PS) & (rate == 1)))
        with m.Switch(ps):
            with m.Case(PI):
                with m.If(go & (st == FRAME)):
                    m.d.sync += [pdr.eq(go_dr), pdi.eq(go_di), pn.eq(go_n), ps.eq(PMUL), dqs.eq(dq_now)]
            with m.Case(PMUL):
                m.d.sync += [m_rr.eq(pdr * Rr8), m_ii.eq(pdi * Ri8), m_ir.eq(pdi * Rr8), m_ri.eq(pdr * Ri8),
                             ps.eq(PSUM)]
            with m.Case(PSUM):
                m.d.sync += [ur.eq(m_rr + m_ii), ui.eq(m_ir - m_ri), ps.eq(PDEC)]
            with m.Case(PDEC):
                # carrier lost (after the SFD): |d| < |R| >> (R_LEAK + LOST_SH) for LOST_N symbols in a row
                admag = Mux(pdr < 0, -pdr, pdr) + Mux(pdi < 0, -pdi, pdi)
                armag = (Mux(R_r < 0, -R_r, R_r) + Mux(R_i < 0, -R_i, R_i)) >> (M.R_LEAK + M.LOST_SH)
                isweak = (sub != SY) & (admag < armag)
                weak_n = Mux(isweak, weak + 1, 0)
                lost = (sub != SY) & (weak_n == M.LOST_N)
                aur = Mux(ur < 0, -ur, ur); aui = Mux(ui < 0, -ui, ui)
                q = Signal(2)
                with m.If(~dqs):
                    m.d.comb += q.eq(Mux(ur < 0, 2, 0))
                with m.Elif(aur >= aui):
                    m.d.comb += q.eq(Mux(ur >= 0, 0, 2))
                with m.Else():
                    m.d.comb += q.eq(Mux(ui >= 0, 1, 3))
                cr = Signal(signed(M.D_W + 1)); ci = Signal(signed(M.D_W + 1))
                with m.Switch(q):
                    with m.Case(0):
                        m.d.comb += [cr.eq(pdr), ci.eq(pdi)]
                    with m.Case(1):
                        m.d.comb += [cr.eq(pdi), ci.eq(-pdr)]
                    with m.Case(2):
                        m.d.comb += [cr.eq(-pdr), ci.eq(-pdi)]
                    with m.Case(3):
                        m.d.comb += [cr.eq(-pdi), ci.eq(pdr)]
                nrr = Signal(signed(M.R_W + 2)); nri = Signal(signed(M.R_W + 2))
                m.d.comb += [nrr.eq(R_r - (R_r >> M.R_LEAK) + cr), nri.eq(R_i - (R_i >> M.R_LEAK) + ci)]
                m.d.sync += [R_r.eq(sat(nrr, M.R_W)), R_i.eq(sat(nri, M.R_W)), weak.eq(weak_n),
                             nsym.eq(Mux(nsym == 255, 255, nsym + 1)), bidx.eq(0), ps.eq(PBIT)]
                with m.If(lost):
                    m.d.sync += [cnt["lost"].eq(cnt["lost"] + 1), R_r.eq(R_r), R_i.eq(R_i), nsym.eq(nsym)] + end_frame(pn)
                    with m.If(sub == PS):
                        m.d.sync += [self.rx_end.eq(1), self.fcs_ok.eq(0), self.ra_match.eq(ra_ok & (nby >= 10)),
                                     self.ack.eq(0), self.cck.eq(0), self.lost.eq(1), self.ev_n.eq(pn)]
                qq = Mux(self.dq_conj, -q, q)[:2]
                # dibit (d0 first): 0 -> 00, 1 -> 01, 2 -> 11, 3 -> 10 ; rbits[0] = first bit
                with m.If(~dqs):
                    m.d.sync += [rbits.eq(Mux(q == 2, 1, 0)), nrb.eq(1)]
                with m.Else():
                    d0 = qq[1]
                    d1 = qq[1] ^ qq[0]
                    m.d.sync += [rbits.eq(Cat(d0, d1)), nrb.eq(2)]
            with m.Case(PBIT):
                r = rbits.bit_select(bidx, 1)
                b = Signal()
                m.d.comb += b.eq(r ^ desc[3] ^ desc[6])
                m.d.sync += [desc.eq(Cat(r, desc[:6])), bidx.eq(bidx + 1)]
                last_bit = (bidx + 1) == nrb
                with m.Switch(sub):
                    with m.Case(SY):
                        s24 = Signal(24)
                        m.d.comb += s24.eq(Cat(sr24[1:], b))
                        m.d.sync += sr24.eq(s24)
                        same = lastv & (b == lastb)
                        rln = Mux(same, Mux(rl == 31, 31, rl + 1), 1)
                        m.d.sync += [rl.eq(rln), lastb.eq(b), lastv.eq(1), seen.eq(seen | (rln >= M.SYNC_RUN))]
                        seen_n = seen | (rln >= M.SYNC_RUN)
                        with m.If((s24 == M.PAT_LONG) | (s24 == M.PAT_SHORT)):
                            m.d.sync += [sub.eq(HD), short.eq(s24 == M.PAT_SHORT), locked.eq(1), hcnt.eq(0),
                                         crc16.eq(0xFFFF)]
                            with m.If(last_bit):
                                m.d.sync += ps.eq(PI)
                        with m.Elif(last_bit):
                            with m.If(nsym >= M.SYNC_MAX):
                                m.d.sync += [cnt["sync_timeout"].eq(cnt["sync_timeout"] + 1)] + end_frame(pn)
                            with m.Elif((nsym == M.NOSYNC_AT) & ~seen_n):
                                m.d.sync += [cnt["no_sync"].eq(cnt["no_sync"] + 1)] + end_frame(pn)
                            with m.Else():
                                m.d.sync += ps.eq(PI)
                    with m.Case(HD):
                        m.d.sync += [hdr.eq(Cat(hdr[1:], b)), hcnt.eq(hcnt + 1)]
                        fb = crc16[15] ^ b
                        with m.If(hcnt < 32):
                            m.d.sync += crc16.eq(Cat(C(0, 1), crc16[:15]) ^ Mux(fb, 0x1021, 0))
                        with m.If(hcnt == 47):
                            m.d.sync += ps.eq(PHDR)
                        with m.Elif(last_bit):
                            m.d.sync += ps.eq(PI)
                    with m.Case(PS):
                        fb32 = crc32[0] ^ b
                        m.d.sync += crc32.eq((crc32 >> 1) ^ Mux(fb32, 0xEDB88320, 0))
                        nb7 = nbit[:3]
                        newbyte = Signal(8)
                        m.d.comb += newbyte.eq(byte | (b << nb7))
                        m.d.sync += nbit.eq(nbit + 1)
                        with m.If(nb7 == 7):
                            m.d.sync += [byte.eq(0), nby.eq(nby + 1), self.byte.eq(newbyte), self.byte_stb.eq(1),
                                         self.ev_n.eq(pn)]
                            with m.If((nby >= 4) & (nby < 10)):
                                macb = self.mac.word_select((nby - 4)[:3], 8)
                                with m.If(newbyte != macb):
                                    m.d.sync += ra_ok.eq(0)
                            with m.Switch(nby):
                                with m.Case(0):
                                    m.d.sync += fc0.eq(newbyte)
                                with m.Case(1):
                                    m.d.sync += fc1.eq(newbyte)
                                with m.Case(2):
                                    m.d.sync += dur[:8].eq(newbyte)
                                with m.Case(3):
                                    m.d.sync += dur[8:].eq(newbyte)
                                with m.Case(24):
                                    m.d.sync += qos.eq(newbyte)
                                for k in range(6):
                                    with m.Case(10 + k):
                                        m.d.sync += ta[8 * k:8 * k + 8].eq(newbyte)
                            with m.If(nby + 1 == nbytes):
                                m.d.sync += ps.eq(PEND)
                            with m.Elif(last_bit):
                                m.d.sync += ps.eq(PI)
                        with m.Else():
                            m.d.sync += byte.eq(newbyte)
                            with m.If(last_bit):
                                m.d.sync += ps.eq(PI)
            with m.Case(PHDR):
                sig_ = hdr[0:8]; svc = hdr[8:16]; ln = hdr[16:32]; rx_crc = hdr[32:48]
                # transmitted x^15 first: rx_crc bit k = crc register bit 15 - k (complemented)
                want = Signal(16)
                m.d.comb += want.eq(~crc16)
                crc_ok = Signal()
                m.d.comb += crc_ok.eq(Cat(*[rx_crc[15 - k] for k in range(16)]) == want)
                rcode = Signal(2); rvalid = Signal()
                with m.Switch(sig_):
                    for code, rc in M.SIG_RATES.items():
                        with m.Case(code):
                            m.d.comb += [rcode.eq(rc), rvalid.eq(1)]
                l11 = Signal(21)
                m.d.comb += l11.eq((ln << 3) + (ln << 1) + ln)
                nb = Signal(18); nbok = Signal()
                with m.Switch(rcode):
                    with m.Case(0):
                        m.d.comb += [nb.eq(ln >> 3), nbok.eq(ln[:3] == 0)]
                    with m.Case(1):
                        m.d.comb += [nb.eq(ln >> 2), nbok.eq(ln[:2] == 0)]
                    with m.Case(2):
                        m.d.comb += [nb.eq(l11 >> 4), nbok.eq(1)]
                    with m.Case(3):
                        m.d.comb += [nb.eq((l11 >> 3) - svc[7]), nbok.eq(1)]
                with m.If(~crc_ok):
                    m.d.sync += [cnt["hdr_crc"].eq(cnt["hdr_crc"] + 1)] + end_frame(pn)
                with m.Elif(~rvalid | ~nbok | (nb < 14) | (nb > M.MAX_BYTES)):
                    m.d.sync += [cnt["hdr_bad"].eq(cnt["hdr_bad"] + 1)] + end_frame(pn)
                with m.Else():
                    m.d.sync += [self.rx_start.eq(1), self.rate.eq(rcode), self.short.eq(short),
                                 self.length_us.eq(ln), self.nbytes.eq(nb), self.service.eq(svc), self.ev_n.eq(pn),
                                 rate.eq(rcode), nbytes.eq(nb), ps.eq(PI)]
                    with m.If(rcode >= 2):
                        m.d.sync += [cnt["cck"].eq(cnt["cck"] + 1), st.eq(CCK),
                                     cck_until.eq(pn + (ln << 4) + (ln << 2))]
                    with m.Else():
                        m.d.sync += [sub.eq(PS), nbit.eq(0), byte.eq(0), nby.eq(0), crc32.eq(0xFFFFFFFF),
                                     ra_ok.eq(1)]
            with m.Case(PEND):
                fcs_ok = crc32 == M.CRC_MAGIC
                ftype = fc0[2:4]; subt = fc0[4:8]
                need = Signal()
                qos_case = (ftype == 2) & subt[3] & ~(fc1[:2] == 3) & (nbytes >= 30)
                m.d.comb += need.eq(((ftype == 0) | (ftype == 2)) & (~qos_case | (qos[5:7] == 0)))
                ackv = fcs_ok & ra_ok & need
                mf = fc1[2]
                dsub = Signal(signed(18))
                m.d.comb += dsub.eq(dur - (M.SIFS_US + M.ACK_US_LONG))
                m.d.sync += [self.rx_end.eq(1), self.fcs_ok.eq(fcs_ok), self.ra_match.eq(ra_ok), self.ack.eq(ackv),
                             self.cck.eq(0), self.lost.eq(0), self.ev_n.eq(pn),
                             self.ack_req.eq(ackv), self.ack_ra.eq(ta),
                             self.ack_dur.eq(Mux(mf & ~dur[15] & (dsub > 0), dsub, 0)),
                             cnt["frames"].eq(cnt["frames"] + 1),
                             cnt["fcs_ok"].eq(cnt["fcs_ok"] + fcs_ok),
                             cnt["ack_req"].eq(cnt["ack_req"] + ackv)] + end_frame(pn)
        return m


def main(argv=None):
    """python -m amaranth_wifi.dsssrx OUTDIR: Yosys synth_xilinx (xc7) out-of-context estimate of DsssRx.
    yosys on PATH, AMARANTH_USE_YOSYS=system."""
    import os, subprocess, sys
    from amaranth.back import rtlil
    argv = sys.argv[1:] if argv is None else argv
    out = argv[0]
    os.makedirs(out, exist_ok=True)
    il = os.path.join(out, "dsssrx.il")
    with open(il, "w") as f:
        f.write(rtlil.convert(DsssRx(), name="dsssrx"))
    log = os.path.join(out, "dsssrx.xc7.log")
    subprocess.run([os.environ.get("YOSYS", "yosys"), "-q", "-l", log, "-p",
                    f"read_rtlil {il}; synth_xilinx -family xc7 -top dsssrx; stat"], check=True,
                   stdout=subprocess.DEVNULL)
    print(log)


if __name__ == "__main__":
    main()
