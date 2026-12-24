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
    """cck: build option, CCK PSDU decode (5.5 and 11 Mbit/s; DSSS_NOTES "CCK decode"). Off (the default): the
    header-only receiver, netlist unchanged."""

    def __init__(self, cck=False, capture=False):
        self.cck_decode = bool(cck)
        self.capture = bool(capture)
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
        dec = self.cck_decode
        cap = self.capture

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
        far = Signal()
        if cap:
            # capture: a window peak >= CAP_D samples off the tracked timing is not this frame's; hold the timing,
            # and after CAP_N such symbols in a row end the frame (lost) and acquire the new peak
            m.d.comb += far.eq(locked & ((o >= M.CAP_D) | (o <= -M.CAP_D)))
        with m.If(locked):
            m.d.comb += delta.eq(Mux(o > 0, 1, Mux(o < 0, -1, 0)))
        with m.Else():
            m.d.comb += delta.eq(Mux(o > M.DMAX_ACQ_HI, M.DMAX_ACQ_HI, Mux(o < M.DMAX_ACQ_LO, M.DMAX_ACQ_LO, o)))
        if cap:
            with m.If(far):
                m.d.comb += delta.eq(0)
        tnew = Signal(IDX)
        m.d.comb += tnew.eq(t + SPS + delta)
        capn = Signal(range(M.CAP_N + 1)); cap_now = Signal(); blc = Signal(range(M.E_W + 1))
        elock = Signal(M.E_W); jump = Signal()
        if cap:
            m.d.comb += jump.eq(locked & (cmax_f >= (elock << M.CAP_JUMP)))
            m.d.comb += cap_now.eq(stb7 & (st == FRAME) & (n7 == wend) & ~self.blank & (far | jump) &
                                   (capn + 1 == M.CAP_N))
            for i in range(M.E_W):
                with m.If(cmax_f[i]):
                    m.d.comb += blc.eq(i + 1)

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
                            if cap:
                                m.d.sync += capn.eq(Mux(far | jump, capn + 1, 0))
                                with m.If(cap_now):
                                    nearc = (n7 - carg_f)[:IDX] < 8
                                    tc = carg_f + Mux(nearc, SPS, 2 * SPS)
                                    m.d.sync += [go.eq(0), capn.eq(0), t.eq(tc), wend.eq(tc + M.WPOST), locked.eq(0),
                                                 sh.eq(Mux(2 * blc > M.SH_K, 2 * blc - M.SH_K, 0)),
                                                 cnt["acq"].eq(cnt["acq"] + 1), cnt["lost"].eq(cnt["lost"] + 1)]
                with m.Case(CCK):
                    with m.If((n7 == cck_until) if not dec else C(0, 1)):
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
        if dec:
            rbits = Signal(8); nrb = Signal(4); bidx = Signal(3)
        else:
            rbits = Signal(2); nrb = Signal(2); bidx = Signal(2)
        # CCK symbols from the chip engine (dec only)
        ce_on = Signal(); ce_start = Signal(); ce_start_n = Signal(IDX); ce_short = Signal()
        cgo = Signal(); cgo_dr = Signal(signed(M.D_W)); cgo_di = Signal(signed(M.D_W)); cgo_n = Signal(IDX)
        cgo_bits = Signal(6); cgo_first = Signal(); cgo_odd = Signal(); cgo_take = Signal()
        csym = Signal(); cfirst = Signal(); codd = Signal(); cbits_r = Signal(6)
        if dec:
            m.d.sync += ce_start.eq(0)
        dqs = Signal()
        Rr8 = Signal(signed(18)); Ri8 = Signal(signed(18))
        m.d.comb += [Rr8.eq(R_r >> M.R_DROP), Ri8.eq(R_i >> M.R_DROP)]

        PI, PMUL, PSUM, PDEC, PBIT, PHDR, PEND, PTO = range(8)
        ps = Signal(3)

        # acquisition resets the processor state
        acq_now = Signal()
        m.d.comb += acq_now.eq(stb7 & idle_now & (st != FRAME) & (st != CCK) & (ph7 == SPS - 1) & ~self.blank &
                               bany_f & (run + 1 >= self.det_run))
        if cap:
            with m.If(cap_now):
                m.d.sync += [lastv.eq(0), rl.eq(0), seen.eq(0), weak.eq(0)]
                m.d.sync += [R_r.eq(M.R_INIT), R_i.eq(0), desc.eq(0), sr24.eq(0), nsym.eq(0), sub.eq(SY),
                             short.eq(0), ps.eq(PI)] + ([ce_on.eq(0)] if dec else [])
                with m.If(sub == PS):
                    m.d.sync += [self.rx_end.eq(1), self.fcs_ok.eq(0), self.ra_match.eq(ra_ok & (nby >= 10)),
                                 self.ack.eq(0), self.cck.eq(0), self.lost.eq(1), self.ev_n.eq(n7)]
        with m.If(acq_now):
            m.d.sync += [lastv.eq(0), rl.eq(0), seen.eq(0), weak.eq(0)]
            m.d.sync += [R_r.eq(M.R_INIT), R_i.eq(0), desc.eq(0), sr24.eq(0), nsym.eq(0), sub.eq(SY),
                         short.eq(0), ps.eq(PI)]

        def end_frame(nn):
            return [st.eq(GAP), gap_until.eq(nn + M.IDLE_GAP), run.eq(0), ps.eq(PI)] + ([ce_on.eq(0)] if dec else [])

        dq_now = Signal()
        m.d.comb += dq_now.eq(((sub == HD) & short) | ((sub == PS) & (rate == 1)))
        with m.Switch(ps):
            with m.Case(PI):
                with m.If(go & (st == FRAME)):
                    m.d.sync += [pdr.eq(go_dr), pdi.eq(go_di), pn.eq(go_n), ps.eq(PMUL), dqs.eq(dq_now)]
                    if dec:
                        m.d.sync += csym.eq(0)
                if dec:
                    with m.Elif(cgo & (st == CCK)):
                        m.d.comb += cgo_take.eq(1)
                        m.d.sync += [pdr.eq(cgo_dr), pdi.eq(cgo_di), pn.eq(cgo_n), ps.eq(PMUL), dqs.eq(1), csym.eq(1),
                                     cfirst.eq(cgo_first), codd.eq(cgo_odd), cbits_r.eq(cgo_bits)]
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
                if dec:
                    seed = csym & cfirst              # the first CCK symbol re-seeds R on its own scale
                    m.d.sync += [R_r.eq(Mux(seed, sat(cr << M.R_LEAK, M.R_W), sat(nrr, M.R_W))),
                                 R_i.eq(Mux(seed, sat(ci << M.R_LEAK, M.R_W), sat(nri, M.R_W)))]
                else:
                    m.d.sync += [R_r.eq(sat(nrr, M.R_W)), R_i.eq(sat(nri, M.R_W))]
                m.d.sync += [weak.eq(weak_n),
                             nsym.eq(Mux(nsym == 255, 255, nsym + 1)), bidx.eq(0), ps.eq(PBIT)]
                with m.If(lost):
                    m.d.sync += [cnt["lost"].eq(cnt["lost"] + 1), R_r.eq(R_r), R_i.eq(R_i), nsym.eq(nsym)] + end_frame(pn)
                    with m.If(sub == PS):
                        m.d.sync += [self.rx_end.eq(1), self.fcs_ok.eq(0), self.ra_match.eq(ra_ok & (nby >= 10)),
                                     self.ack.eq(0), self.cck.eq(0), self.lost.eq(1), self.ev_n.eq(pn)]
                qq = Mux(self.dq_conj, -q, q)[:2]
                # dibit (d0 first): 0 -> 00, 1 -> 01, 2 -> 11, 3 -> 10 ; rbits[0] = first bit
                if dec:
                    qd = Signal(2)
                    m.d.comb += qd.eq(q ^ Cat(C(0, 1), codd))          # odd CCK symbols carry an extra pi
                    with m.If(csym):
                        m.d.sync += [rbits.eq(Cat(qd[1], qd[1] ^ qd[0], cbits_r)), nrb.eq(Mux(rate == 3, 8, 4))]
                    with m.Elif(~dqs):
                        m.d.sync += [rbits.eq(Mux(q == 2, 1, 0)), nrb.eq(1)]
                    with m.Else():
                        m.d.sync += [rbits.eq(Cat(qq[1], qq[1] ^ qq[0])), nrb.eq(2)]
                else:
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
                            if cap:
                                m.d.sync += elock.eq(emax)                 # Emax of the SFD's window
                            m.d.sync += [sub.eq(HD), short.eq(s24 == M.PAT_SHORT), locked.eq(1), hcnt.eq(0),
                                         crc16.eq(0xFFFF)]
                            if dec:
                                m.d.sync += [ce_start.eq(1), ce_on.eq(1), ce_start_n.eq(pn),
                                             ce_short.eq(s24 == M.PAT_SHORT)]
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
                        if dec:
                            m.d.sync += [sub.eq(PS), nbit.eq(0), byte.eq(0), nby.eq(0), crc32.eq(0xFFFFFFFF),
                                         ra_ok.eq(1)]
                    with m.Else():
                        m.d.sync += [sub.eq(PS), nbit.eq(0), byte.eq(0), nby.eq(0), crc32.eq(0xFFFFFFFF),
                                     ra_ok.eq(1)]
                        if dec:
                            m.d.sync += ce_on.eq(0)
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
        if dec:
            self._chip_engine(m, n, st, rate, ce_on, ce_start, ce_start_n, ce_short, cgo, cgo_dr, cgo_di,
                              cgo_n, cgo_bits, cgo_first, cgo_odd, cgo_take,
                              lambda nn: [st.eq(GAP), gap_until.eq(nn + M.IDLE_GAP), run.eq(0), ps.eq(PI), ce_on.eq(0)],
                              CCK)
        return m

    # ---------------------------------------------------------------------------------------------- CCK (cck=True)
    def _chip_engine(self, m, n, st, rate, ce_on, ce_start, ce_start_n, ce_short, cgo, cgo_dr, cgo_di,
                     cgo_n, cgo_bits, cgo_first, cgo_odd, cgo_take, abort_frame, CCK):
        """Chip clock, interpolator, header early/late, CCK codeword search; bit-exact to DsssRxModel's _ce_* and
        _cck_step. Symbols leave through cgo (held until the symbol processor takes them)."""
        CF = M.CF
        TW = IDX + CF
        kill = Signal()
        m.d.comb += kill.eq(ce_start | ~ce_on)
        # y ring (32 samples) and the blank flag of each sample
        m.submodules.cyr = cyr = memory.Memory(shape=32, depth=32, init=[])
        cyw = cyr.write_port(); cyrd = cyr.read_port(domain="comb")
        m.d.comb += [cyw.addr.eq(n[:5]), cyw.data.eq(Cat(self.y_i, self.y_q)), cyw.en.eq(self.y_stb)]
        m.submodules.cbk = cbk = memory.Memory(shape=1, depth=32, init=[])
        cbw = cbk.write_port(); cbr = cbk.read_port(domain="comb")
        m.d.comb += [cbw.addr.eq(n[:5]), cbw.data.eq(self.blank), cbw.en.eq(self.y_stb)]
        # interpolator taps, ROM [p][m] at address p * 8 + m
        m.submodules.ctap = ctap = memory.Memory(shape=signed(16), depth=M.NPH * M.NTAP,
                                                 init=[h for row in M.H_TAPS for h in row])
        ctr = ctap.read_port(domain="comb")

        # ---------------------------------------------------------------- chip clock and issue
        tau = Signal(TW); kc = Signal(4); ctype = Signal(); hsym = Signal(6); nh = Signal(6)
        scnt = Signal(2); sidx = Signal(2)                 # symbols issued (saturating at 2), index mod 4
        corr = [Signal(signed(CF), name=f"ccorr{k}") for k in range(4)]
        pend = Signal()                                     # a whole symbol issued, not yet handed to the stage
        corr_a = Signal(signed(CF))
        m.d.comb += corr_a.eq(Mux((kc == 0) & (scnt == 2), Array(corr)[(sidx - 2)[:2]], 0))
        tau_e = Signal(TW); tr = Signal(TW)
        m.d.comb += [tau_e.eq(tau + corr_a), tr.eq(tau_e + (1 << (CF - 5)))]
        i0 = Signal(IDX); ph = Signal(4)
        m.d.comb += [i0.eq(tr[CF:]), ph.eq(tr[CF - 4:CF])]
        dav = Signal(IDX)
        m.d.comb += dav.eq(n - i0 - (M.TAP_LEAD + 1))
        mbusy = Signal(); mcnt = Signal(3)
        j_i0 = Signal(IDX); j_p = Signal(4); j_kc = Signal(4); j_type = Signal(); j_lab = Signal(IDX)
        last_k = Mux(ctype, 7, 10)
        issue = Signal()
        m.d.comb += issue.eq(~kill & ~mbusy & ~dav[-1] & ((kc != 0) | ~pend))
        with m.If(ce_start):
            m.d.sync += [tau.eq(((ce_start_n - M.WPOST) << CF) + M.TAU0), kc.eq(0), ctype.eq(0), hsym.eq(0),
                         nh.eq(Mux(ce_short, 24, 48)), scnt.eq(0), sidx.eq(0), pend.eq(0), mbusy.eq(0)]
        with m.Elif(issue):
            m.d.sync += [tau.eq(tau_e + M.TAU_INC), j_i0.eq(i0), j_p.eq(ph), j_kc.eq(kc), j_type.eq(ctype),
                         j_lab.eq(i0 + M.TAP_LEAD), mbusy.eq(1), mcnt.eq(0)]
            with m.If(kc == last_k):
                m.d.sync += [kc.eq(0), pend.eq(1), sidx.eq(sidx + 1), scnt.eq(Mux(scnt == 2, 2, scnt + 1))]
                with m.If(~ctype):
                    m.d.sync += hsym.eq(hsym + 1)
                    with m.If(hsym + 1 == nh):
                        m.d.sync += ctype.eq(1)
            with m.Else():
                m.d.sync += kc.eq(kc + 1)
        with m.Elif(mbusy):
            m.d.sync += mcnt.eq(mcnt + 1)
            with m.If(mcnt == M.NTAP - 1):
                m.d.sync += mbusy.eq(0)
        # ---------------------------------------------------------------- MAC: 8 taps, two multipliers
        m.d.comb += [cyrd.addr.eq((j_i0 - 3 + mcnt)[:5]), ctr.addr.eq(Cat(mcnt, j_p))]
        a_v = Signal(); a_first = Signal(); a_last = Signal(); a_yi = Signal(signed(16)); a_yq = Signal(signed(16))
        a_h = Signal(signed(16))
        b_v = Signal(); b_first = Signal(); b_last = Signal()
        b_pi = Signal(signed(32)); b_pq = Signal(signed(32))
        acc_i = Signal(signed(36)); acc_q = Signal(signed(36)); c_done = Signal()
        a_meta = Signal(4 + 1 + IDX); b_meta = Signal(4 + 1 + IDX); c_meta = Signal(4 + 1 + IDX)
        m.d.sync += [a_v.eq(mbusy & ~kill), a_first.eq(mcnt == 0), a_last.eq(mcnt == M.NTAP - 1),
                     a_yi.eq(cyrd.data[:16]), a_yq.eq(cyrd.data[16:]), a_h.eq(ctr.data),
                     a_meta.eq(Cat(j_kc, j_type, j_lab))]
        m.d.sync += [b_v.eq(a_v & ~kill), b_first.eq(a_first), b_last.eq(a_last), b_pi.eq(a_h * a_yi),
                     b_pq.eq(a_h * a_yq), b_meta.eq(a_meta)]
        m.d.sync += c_done.eq(b_v & b_last & ~kill)
        with m.If(b_v):
            m.d.sync += [acc_i.eq(Mux(b_first, 0, acc_i) + b_pi), acc_q.eq(Mux(b_first, 0, acc_q) + b_pq)]
            with m.If(b_last):
                m.d.sync += c_meta.eq(b_meta)
        RM = M.R_CMAX

        def satc(x):
            return Mux(x > RM, RM, Mux(x < -RM, -RM, x))
        ch_v = Signal(); ch_r = Signal(signed(18)); ch_i = Signal(signed(18))
        ch_kc = Signal(4); ch_type = Signal(); ch_lab = Signal(IDX)
        m.d.sync += [ch_v.eq(c_done & ~kill), ch_r.eq(satc(acc_i >> M.H_SHIFT)), ch_i.eq(satc(acc_q >> M.H_SHIFT)),
                     Cat(ch_kc, ch_type, ch_lab).eq(c_meta)]

        # ---------------------------------------------------------------- chip consumer: Z/E-L sums, CCK chip buffer
        zr = Signal(signed(22)); zi = Signal(signed(22)); er = Signal(signed(23)); ei = Signal(signed(23))
        pr_r = Signal(signed(18)); pr_i = Signal(signed(18))
        cb = [[Signal(signed(18), name=f"cb{k}{c}") for c in "ri"] for k in range(8)]
        full = Signal(); f_type = Signal(); f_lab = Signal(IDX)
        f_zr = Signal(signed(22)); f_zi = Signal(signed(22)); f_er = Signal(signed(23)); f_ei = Signal(signed(23))
        bk = Array([C(1 if b > 0 else 0, 1) for b in M.BARKER])
        b_now = bk[ch_kc]; b_prev = bk[(ch_kc - 1)[:4]]

        def pm(pos, x):
            return Mux(pos, x, -x)
        nzr = Signal(signed(22)); nzi = Signal(signed(22)); ner = Signal(signed(23)); nei = Signal(signed(23))
        k0 = ch_kc == 0
        m.d.comb += [nzr.eq(Mux(k0, 0, zr) + pm(b_now, ch_r)), nzi.eq(Mux(k0, 0, zi) + pm(b_now, ch_i)),
                     ner.eq(Mux(k0, 0, er + pm(b_prev, ch_r) - pm(b_now, pr_r))),
                     nei.eq(Mux(k0, 0, ei + pm(b_prev, ch_i) - pm(b_now, pr_i)))]
        # carrier offset: V over the header's chip pairs (all symbols but the last), phi = Im V / Re V by a
        # sequential division during the last header symbol, CCK chips times (1 - j theta_k) one clock later.
        # Four multipliers, shared: header rq_k conj(rq_(k-1)), CCK theta x chip.
        chs = Signal(6)                                     # header symbols whose chips have passed
        vacc_r = Signal(signed(40)); vacc_i = Signal(signed(40))
        phi = Signal(signed(10)); th = Signal(signed(14))
        m.d.comb += th.eq((Cat(C(1, 1), ch_kc[:3]) - 8) * phi)     # (2k - 7) phi
        rq_r = Signal(signed(13)); rq_i = Signal(signed(13)); pq_r = Signal(signed(13)); pq_i = Signal(signed(13))
        m.d.comb += [rq_r.eq(ch_r >> M.V_SH), rq_i.eq(ch_i >> M.V_SH), pq_r.eq(pr_r >> M.V_SH),
                     pq_i.eq(pr_i >> M.V_SH)]
        ma = [Signal(signed(18), name=f"cva{k}") for k in range(4)]
        mb = [Signal(signed(14), name=f"cvb{k}") for k in range(4)]
        mq = [Signal(signed(32), name=f"cvp{k}") for k in range(4)]
        with m.If(ch_type):
            m.d.comb += [ma[0].eq(ch_i), mb[0].eq(th), ma[1].eq(ch_r), mb[1].eq(th)]
        with m.Else():
            m.d.comb += [ma[0].eq(rq_r), mb[0].eq(pq_r), ma[1].eq(rq_i), mb[1].eq(pq_i),
                         ma[2].eq(rq_i), mb[2].eq(pq_r), ma[3].eq(rq_r), mb[3].eq(pq_i)]
        m.d.sync += [mq[k].eq(ma[k] * mb[k]) for k in range(4)]
        v_v = Signal(); v_pos = Signal()
        m.d.sync += [v_v.eq(ch_v & ~ch_type & (ch_kc != 0) & (chs < nh - 1) & ~kill), v_pos.eq(b_now == b_prev)]
        vsr = Signal(signed(33)); vsi = Signal(signed(33))
        m.d.comb += [vsr.eq(mq[0] + mq[1]), vsi.eq(mq[2] - mq[3])]
        with m.If(v_v):
            m.d.sync += [vacc_r.eq(vacc_r + Mux(v_pos, vsr, -vsr)), vacc_i.eq(vacc_i + Mux(v_pos, vsi, -vsi))]
        d_v = Signal(); d_kc = Signal(3); d_lab = Signal(IDX); d_r = Signal(signed(18)); d_i = Signal(signed(18))
        m.d.sync += [d_v.eq(ch_v & ch_type & ~kill), d_kc.eq(ch_kc[:3]), d_lab.eq(ch_lab), d_r.eq(ch_r), d_i.eq(ch_i)]
        rr2 = Signal(signed(20)); ri2 = Signal(signed(20))
        m.d.comb += [rr2.eq(d_r + (mq[0] >> (M.PH_F + 1))), ri2.eq(d_i - (mq[1] >> (M.PH_F + 1)))]
        # division: |Im V| << PH_F / Re V, quotient bits 8..0 after a saturation test
        dv_go = Signal(); dv_run = Signal(); dv_b = Signal(4); dv_rem = Signal(56); dv_den = Signal(40)
        dv_neg = Signal(); dv_q = Signal(9)
        with m.If(ch_v & ~ch_type & (ch_kc == 10)):
            m.d.sync += chs.eq(chs + 1)
        dv_go1 = Signal()
        m.d.sync += [dv_go1.eq(ch_v & ~ch_type & (ch_kc == 10) & (chs == nh - 2) & ~kill), dv_go.eq(dv_go1 & ~kill)]
        sat_go = Signal(); avi = Signal(40)
        m.d.comb += [avi.eq(Mux(vacc_i < 0, -vacc_i, vacc_i)), sat_go.eq((avi << M.PH_F) >= (vacc_r << 9))]
        with m.If(dv_go):                                  # the symbol's last pair is in V (two clocks after it)
            with m.If(vacc_r <= 0):
                m.d.sync += phi.eq(0)
            with m.Elif(sat_go):
                m.d.sync += phi.eq(Mux(vacc_i < 0, -M.PHI_MAX, M.PHI_MAX))
            with m.Else():
                m.d.sync += [dv_run.eq(1), dv_b.eq(8), dv_q.eq(0), dv_neg.eq(vacc_i < 0), dv_den.eq(vacc_r),
                             dv_rem.eq(avi << M.PH_F)]
        with m.If(dv_run):
            sh = Signal(56)
            m.d.comb += sh.eq(dv_den << dv_b)
            nq = Signal(9)
            m.d.comb += nq.eq(dv_q | Mux(dv_rem >= sh, C(1, 9) << dv_b, 0))
            with m.If(dv_rem >= sh):
                m.d.sync += dv_rem.eq(dv_rem - sh)
            m.d.sync += [dv_q.eq(nq), dv_b.eq(dv_b - 1)]
            with m.If(dv_b == 0):
                m.d.sync += [dv_run.eq(0), phi.eq(Mux(dv_neg, -nq, nq))]
        with m.If(kill):
            m.d.sync += [chs.eq(0), vacc_r.eq(0), vacc_i.eq(0), dv_run.eq(0), phi.eq(0)]
        with m.If(ch_v):
            m.d.sync += [pr_r.eq(ch_r), pr_i.eq(ch_i)]
            with m.If(~ch_type):
                m.d.sync += [zr.eq(nzr), zi.eq(nzi), er.eq(ner), ei.eq(nei)]
                with m.If(ch_kc == 10):
                    m.d.sync += [full.eq(1), f_type.eq(0), f_zr.eq(nzr), f_zi.eq(nzi), f_er.eq(ner), f_ei.eq(nei)]
        with m.If(d_v):
            for k in range(8):
                with m.If(d_kc == k):
                    m.d.sync += [cb[k][0].eq(satc(rr2)), cb[k][1].eq(satc(ri2))]
            with m.If(d_kc == 7):
                m.d.sync += [full.eq(1), f_type.eq(1), f_lab.eq(d_lab)]

        # ---------------------------------------------------------------- symbol stage
        sb = [[Signal(signed(18), name=f"sb{k}{c}") for c in "ri"] for k in range(8)]
        s_lab = Signal(IDX)
        hdone = Signal(6); ssidx = Signal(2)               # header symbols done; symbol index mod 4 (for corr)
        prev_r = Signal(signed(18)); prev_i = Signal(signed(18)); shc = Signal(range(2 * 18 + 1))
        ck = Signal(); ckodd = Signal()                     # first CCK symbol done; odd symbol
        # two multipliers, shared by the steps: mp = ma * mb one clock later
        ma0 = Signal(signed(18)); mb0 = Signal(signed(18)); ma1 = Signal(signed(18)); mb1 = Signal(signed(18))
        mp0 = Signal(signed(36)); mp1 = Signal(signed(36))
        m.d.sync += [mp0.eq(ma0 * mb0), mp1.eq(ma1 * mb1)]
        # codeword search, two stages: C of candidate cc, then the metric against the best so far
        cc = Signal(6); c1_v = Signal(); c1_c = Signal(6); c1_r = Signal(signed(22)); c1_i = Signal(signed(22))
        bm = Signal(23); bcand = Signal(6); bc_r = Signal(signed(22)); bc_i = Signal(signed(22))
        r11 = rate == 3

        def cand(c, sfx):
            a = Signal(2, name="p2" + sfx); b = Signal(2, name="p3" + sfx); d = Signal(2, name="p4" + sfx)
            with m.If(r11):
                m.d.comb += [a.eq(c[4:6]), b.eq(c[2:4]), d.eq(c[0:2])]
            with m.Else():                               # 5.5: phi2 = pi/2 + d2 pi, phi3 = 0, phi4 = d3 pi
                m.d.comb += [a.eq(Cat(C(1, 1), c[1])), b.eq(0), d.eq(Cat(C(0, 1), c[0]))]
            return a, b, d

        def exps(a, b, c):
            return [(a + b + c)[:2], (b + c)[:2], (a + c)[:2], c, (a + b)[:2], b, a, C(0, 2)]

        def rotc(re, im, e):
            # (re + j im) j^-e
            orr = Signal(signed(19)); oi = Signal(signed(19))
            with m.Switch(e):
                with m.Case(0): m.d.comb += [orr.eq(re), oi.eq(im)]
                with m.Case(1): m.d.comb += [orr.eq(im), oi.eq(-re)]
                with m.Case(2): m.d.comb += [orr.eq(-re), oi.eq(-im)]
                with m.Case(3): m.d.comb += [orr.eq(-im), oi.eq(re)]
            return orr, oi
        ex = exps(*cand(cc, "s"))
        acr = 0; aci = 0
        for k in range(8):
            vr, vi = rotc(sb[k][0], sb[k][1], ex[k])
            if M.CCK_COVER[k] > 0:
                acr = acr + vr; aci = aci + vi
            else:
                acr = acr - vr; aci = aci - vi
        ncand = Mux(r11, 63, 3)
        mabs_r = Signal(22); mabs_i = Signal(22); mt = Signal(23)
        m.d.comb += [mabs_r.eq(Mux(c1_r < 0, -c1_r, c1_r)), mabs_i.eq(Mux(c1_i < 0, -c1_i, c1_i)),
                     mt.eq(Mux(mabs_r >= mabs_i, mabs_r + (mabs_i >> 1), mabs_i + (mabs_r >> 1)))]
        better = c1_v & ((mt > bm) | (c1_c == 0))
        # early/late of the chosen codeword, sequential over k = 1..7
        bex = Array(exps(*cand(bcand, "b")))
        cov = Array([C(1 if c > 0 else 0, 1) for c in M.CCK_COVER])
        dk = Signal(3); dmr = Signal(signed(22)); dmi = Signal(signed(22))
        sbr = Array([sb[k][0] for k in range(8)]); sbi = Array([sb[k][1] for k in range(8)])
        km1 = Signal(3)
        m.d.comb += km1.eq(dk - 1)
        ar_, ai_ = rotc(sbr[dk], sbi[dk], bex[km1])
        br_, bi_ = rotc(sbr[km1], sbi[km1], bex[dk])
        cq_r = Signal(signed(18)); cq_i = Signal(signed(18))
        m.d.comb += [cq_r.eq(bc_r >> M.CQ_SH), cq_i.eq(bc_i >> M.CQ_SH)]
        esum = Signal(signed(37))
        m.d.comb += esum.eq(mp0 + mp1)
        dsh = Signal(signed(37))
        m.d.comb += dsh.eq(esum >> shc)
        DH = (1 << (M.D_W - 1)) - 1

        def satd(x):
            return Mux(x > DH, DH, Mux(x < -DH - 1, -DH - 1, x))
        bl = Signal(range(19))
        zq_r = Signal(signed(18)); zq_i = Signal(signed(18))
        azr = Signal(18); azi = Signal(18); maxz = Signal(18)
        m.d.comb += [azr.eq(Mux(zq_r < 0, -zq_r, zq_r)), azi.eq(Mux(zq_i < 0, -zq_i, zq_i)),
                     maxz.eq(Mux(azr >= azi, azr, azi))]
        for i in range(18):
            with m.If(maxz[i]):
                m.d.comb += bl.eq(i + 1)

        def step(x, mag):
            return Mux(x > 0, mag, Mux(x < 0, -mag, 0))
        with m.FSM(name="cksym") as fsm:
            with m.State("IDLE"):
                with m.If(full & ~kill):
                    m.d.sync += [full.eq(0), pend.eq(0)]
                    with m.If(~f_type):
                        m.d.sync += [ma0.eq(f_zr >> M.ZQ_SH), mb0.eq(f_er >> M.ZD_SH),
                                     ma1.eq(f_zi >> M.ZQ_SH), mb1.eq(f_ei >> M.ZD_SH),
                                     zq_r.eq(f_zr >> M.ZQ_SH), zq_i.eq(f_zi >> M.ZQ_SH)]
                        m.next = "HM"
                    with m.Else():
                        m.d.sync += [s_lab.eq(f_lab)] + [sb[k][c].eq(cb[k][c]) for k in range(8) for c in range(2)]
                        m.next = "CWAIT"
            with m.State("HM"):                          # products in flight
                m.next = "HE"
            with m.State("HE"):
                m.d.sync += [Array(corr)[ssidx].eq(step(esum, M.STEP_HDR)), ssidx.eq(ssidx + 1),
                             hdone.eq(hdone + 1)]
                with m.If(hdone + 1 == nh):
                    m.d.sync += [prev_r.eq(zq_r), prev_i.eq(zq_i),
                                 shc.eq(Mux(2 * bl > M.SHC_K, 2 * bl - M.SHC_K, 0)), ck.eq(0), ckodd.eq(0)]
                m.next = "IDLE"
            with m.State("CWAIT"):                       # the header's rate decides 5.5 / 11
                with m.If(st == CCK):
                    m.d.sync += [cc.eq(0), c1_v.eq(0)]
                    m.next = "SEARCH"
            with m.State("SEARCH"):
                m.d.sync += [c1_v.eq(1), c1_c.eq(cc), c1_r.eq(acr), c1_i.eq(aci)]
                with m.If(better):
                    m.d.sync += [bm.eq(mt), bcand.eq(c1_c), bc_r.eq(c1_r), bc_i.eq(c1_i)]
                with m.If(cc == ncand):
                    m.next = "SLAST"
                with m.Else():
                    m.d.sync += cc.eq(cc + 1)
            with m.State("SLAST"):
                with m.If(better):
                    m.d.sync += [bm.eq(mt), bcand.eq(c1_c), bc_r.eq(c1_r), bc_i.eq(c1_i)]
                m.d.sync += [dk.eq(1), dmr.eq(0), dmi.eq(0)]
                m.next = "EL"
            with m.State("EL"):
                ta = Mux(cov[km1], ar_, -ar_); tb = Mux(cov[dk], br_, -br_)
                tai = Mux(cov[km1], ai_, -ai_); tbi = Mux(cov[dk], bi_, -bi_)
                m.d.sync += [dmr.eq(dmr + ta - tb), dmi.eq(dmi + tai - tbi), dk.eq(dk + 1)]
                with m.If(dk == 7):
                    m.next = "M1"
            with m.State("M1"):
                m.d.sync += [ma0.eq(cq_r), mb0.eq(dmr >> M.CD_SH), ma1.eq(cq_i), mb1.eq(dmi >> M.CD_SH)]
                m.next = "M2"
            with m.State("M2"):
                m.d.sync += [ma0.eq(cq_r), mb0.eq(prev_r), ma1.eq(cq_i), mb1.eq(prev_i)]
                m.next = "M3"
            with m.State("M3"):                          # mp = the early/late products
                m.d.sync += [Array(corr)[ssidx].eq(step(esum, M.STEP_CCK)), ssidx.eq(ssidx + 1),
                             ma0.eq(cq_i), mb0.eq(prev_r), ma1.eq(-cq_r), mb1.eq(prev_i)]
                m.next = "M4"
            with m.State("M4"):                          # d_r
                m.d.sync += cgo_dr.eq(satd(dsh))
                m.next = "M5"
            with m.State("M5"):                          # d_i
                m.d.sync += [cgo_di.eq(satd(dsh)), prev_r.eq(cq_r), prev_i.eq(cq_i)]
                m.next = "BLANK"
            with m.State("BLANK"):
                m.d.comb += cbr.addr.eq(s_lab[:5])
                with m.If(cbr.data):
                    m.d.sync += abort_frame(s_lab)
                    m.next = "IDLE"
                with m.Else():
                    with m.If(r11):
                        m.d.sync += cgo_bits.eq(Cat(bcand[5], bcand[4], bcand[3], bcand[2], bcand[1], bcand[0]))
                    with m.Else():
                        m.d.sync += cgo_bits.eq(Cat(bcand[1], bcand[0], C(0, 4)))
                    m.d.sync += [cgo.eq(1), cgo_n.eq(s_lab + M.CCK_LAG), cgo_first.eq(~ck), cgo_odd.eq(ckodd)]
                    m.next = "GO"
            with m.State("GO"):
                with m.If(cgo_take):
                    m.d.sync += [cgo.eq(0), ck.eq(1), ckodd.eq(~ckodd)]
                    m.next = "IDLE"
        with m.If(kill):
            m.d.sync += [full.eq(0), cgo.eq(0), hdone.eq(0), ssidx.eq(0), fsm.state.eq(0)]


def main(argv=None):
    """python -m amaranth_wifi.dsssrx OUTDIR [--cck] [--capture]: Yosys synth_xilinx (xc7) out-of-context estimate of
    DsssRx (with the options given). yosys on PATH, AMARANTH_USE_YOSYS=system."""
    import os, subprocess, sys
    from amaranth.back import rtlil
    argv = sys.argv[1:] if argv is None else argv
    kw = {k: True for k in ("cck", "capture") if "--" + k in argv}
    out = [a for a in argv if not a.startswith("--")][0]
    os.makedirs(out, exist_ok=True)
    il = os.path.join(out, "dsssrx.il")
    with open(il, "w") as f:
        f.write(rtlil.convert(DsssRx(**kw), name="dsssrx"))
    log = os.path.join(out, "dsssrx.xc7.log")
    subprocess.run([os.environ.get("YOSYS", "yosys"), "-q", "-l", log, "-p",
                    f"read_rtlil {il}; synth_xilinx -family xc7 -top dsssrx; stat"], check=True,
                   stdout=subprocess.DEVNULL)
    print(log)


if __name__ == "__main__":
    main()
