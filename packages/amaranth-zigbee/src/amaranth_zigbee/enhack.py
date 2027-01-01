"""EnhAck: the Enhanced Acknowledgment of IEEE 802.15.4-2015, built in gateware inside the ACK turnaround.

A frame-version-2 frame that asks for an acknowledgment is answered with an Enh-ACK that depends on the frame: it
goes to the frame's source address, repeats its sequence number, may carry header IEs, and is secured when the frame
was. The turnaround is 12 symbols (192 us), too short for a host on the far side of USB, so the whole ACK is composed
here. What this block does, per received frame:

  capture   per receiver ("slot"), the first 32 PSDU bytes of the current frame in RAM: every MHR field up to the
            key index of a key-id-mode-1 auxiliary security header;
  parse     when the ACK is scheduled (`ack_start`): frame control, sequence number, PAN ids and the source address
            by the addressing and PAN-id-compression rules of 802.15.4-2015 7.2.1, the security control and key index;
  decide    Frame Pending eligibility (`fp_elig`, with `src_req` for a source-match table that answers on
            `pending`), and for a version-2 frame whether an Enh-ACK can be built; if not, the ACK is withheld
            (`ack_drop`) and an event gives the reason;
  build     the Enh-ACK into a 64-byte RAM: frame control, sequence number, PAN id, destination = the frame's source,
            auxiliary security header (our frame counter, the frame's key index), a CSL IE, the peer's header-IE bytes
            with up to two bytes replaced by values looked up from the frame's RSSI;
  patch     when the transmitter is granted (`ack_go`): the CSL phase for the real air time, then the CCM* MIC-32
            over the finished ACK (AES-128, `amaranth_crypto.aes`);
  session   the built ACK through fire, grant and air, and one event for how it ended.

The transmitter reads the ACK as bytes: `ack_count` of them from `ack_rd` -> `ack_byte` (byte 0 is the PHR).

What is the standard's and what is a profile's. The header walk, the ACK's fields, CCM* and the CSL IE are
802.15.4-2015. Fixed here to what Thread uses: secured frames must have security level 5 (ENC-MIC-32) and key id
mode 1, anything else is refused; the ACK carries a MIC-32 and no encrypted payload; there are three key slots
(previous, current, next key of a rotating key sequence) with a frame counter input for the current key and one for
the others' shared counter; the per-peer IE bytes and their RSSI look-up are shaped for a vendor IE that reports
link metrics. 2003/2006 frames are left to the caller's immediate-ACK path; for them this block only gives
Frame Pending eligibility.

Configuration is plain ports, held by the caller (registers of its own):
  enh_en, sec_en, fp_data, csl_en, csl_all, gate     enables: Enh-ACKs at all; secured ones; Frame Pending for data
                                                     frames of 2006 peers; CSL IE; CSL IE to every peer; and `gate`,
                                                     ACKs only to frames whose SFD came while `win` was high
  ext                 our extended address (frame byte order), for the nonce
  period              CSL period in CSL units (10 symbols), as it goes into the IE
  keys[k], kidx[k], kval[k]     three key slots: the key, its key index, valid
  fcnt, fcnt2         frame counters: `fcnt` for key slot 1, `fcnt2` for slot 0; `fcnt_inc` / `fcnt2_inc` pulse when
                      one is used (the caller owns and increments them). Slot 2 (the next key) always uses counter
                      value 0: a second ACK under it repeats the nonce, so the caller should move that key to
                      slot 1 as soon as it sees it used (`ev_kix`).
  ie_mode[e], ie_addr[e], ie_csl[e], ie_len[e], ie_patch[e]     `n_ie` peers: source addressing mode (2 short,
                      3 extended) and address; CSL IE for this peer; number of IE bytes; the two patch positions
                      ([3:0] / [11:8] byte index, [5:4] / [13:12] look-up table select, 0 = none)
  blob_w_*            write port of the peers' IE bytes (address = entry * 16 + byte)
  lut_w_*             write port of the look-up tables (address = table select * 256 + RSSI byte)
Time: `t32`, a 32-bit sample counter; `t_next` / `pt`, the next CSL sample time and the period in samples
(`CslSchedule` gives them); `win`, the CSL window.

Events (`ev_stb` for one clock): `ev_status` (ENH_*), `ev_slot`, `ev_seq`, `ev_flags` ([0] peer in the IE table,
[1] Frame Pending, [2] CSL IE, [3] secured; zero for a refusal before the build), and with `ev_ext` the frame
counter and key index used (`ev_fcnt`, `ev_kix`, valid in that clock).

`csl_unit`: samples per CSL unit (160 us). `ack_mhr_offset`: samples from the grant to the first MHR symbol on the
air (the transmitter's latency plus SHR and PHR), which is the instant the CSL phase refers to.
"""
from amaranth import *
from amaranth.lib import memory

from amaranth_crypto.aes import AesCoreLut32

__all__ = ["EnhAck", "CslSchedule", "ENH_NAMES", "CAP_LEN", "ACK_LEN",
           "ENH_SENT", "ENH_LATE", "ENH_SUPERSEDED", "ENH_KILLED", "ENH_NOSEQ", "ENH_NOSRC", "ENH_SECLEVEL",
           "ENH_NOKEY", "ENH_BUSY", "ENH_NOTREADY"]

ENH_SENT, ENH_LATE, ENH_SUPERSEDED, ENH_KILLED, ENH_NOSEQ, ENH_NOSRC, ENH_SECLEVEL, ENH_NOKEY, ENH_BUSY, ENH_NOTREADY = range(10)
ENH_NAMES = ("sent", "late", "superseded", "killed", "no_seq", "no_src", "sec_level", "no_key", "busy", "not_ready")
CAP_LEN = 32           # captured PSDU bytes per slot
ACK_LEN = 64           # ACK RAM bytes (an Enh-ACK is at most 1 + 2 + 1 + 2 + 8 + 6 + 6 + 12 + 4 = 42)


def _alen(mode):
    return Mux(mode == 3, 8, Mux(mode == 2, 2, 0))


class CslSchedule(Elaboratable):
    """The CSL receive schedule: the next sample time, advancing by the period by itself, and the window around it.

    set_stb with set_t (a 32-bit sample time) starts it. pt: the period in samples (0: one window, then stop).
    before_s / after_s: the window's reach before and after the sample time, in samples. `tick`: the clocks in which
    t32 advances. Out: t_next, and win = enable & running & (t_next - before_s <= t32 <= t_next + after_s)."""

    def __init__(self):
        self.t32 = Signal(32); self.tick = Signal()
        self.set_stb = Signal(); self.set_t = Signal(32)
        self.pt = Signal(30); self.before_s = Signal(26); self.after_s = Signal(26); self.enable = Signal()
        self.t_next = Signal(32); self.win = Signal()

    def elaborate(self, platform):
        m = Module()
        t32, tn, pt, before_s, after_s = self.t32, self.t_next, self.pt, self.before_s, self.after_s
        sched = Signal()
        diff = Signal(signed(33))
        m.d.comb += diff.eq(t32.as_signed() - tn.as_signed())     # wraps as 32-bit stamps do: sign from bit 31
        dsig = Signal(signed(32))
        m.d.comb += dsig.eq(diff[0:32])
        with m.If(self.set_stb):
            m.d.sync += [tn.eq(self.set_t), sched.eq(1)]
        with m.Elif(sched & self.tick & (dsig > after_s.as_signed())):
            with m.If(pt != 0):
                m.d.sync += tn.eq(tn + pt)
            with m.Else():
                m.d.sync += sched.eq(0)                          # one-shot window (period 0) is over
        m.d.comb += self.win.eq(sched & self.enable & (dsig >= -before_s.as_signed()) & (dsig <= after_s.as_signed()))
        return m


class EnhAck(Elaboratable):
    """nz: receivers (slots). fold: the receivers' bytes arrive as one tagged stream (rx_slot, rx_msof, rx_mstb,
    rx_mdata, at most one event per clock) and the capture is one RAM; else per-slot rx_sof / rx_stb / rx_data.
    sof_lag: the SOF comes this many clocks after the time it stands for (a folded receiver's latency): the window
    flag latched at SOF is `win` as it was that many clocks earlier."""

    def __init__(self, nz, n_ie=4, fold=False, sof_lag=0, csl_unit=9600, ack_mhr_offset=0):
        assert 1 <= n_ie <= 4 and 1 <= nz <= 16 and 2 <= csl_unit < 1 << 14
        self.nz, self.n_ie, self.fold, self.sof_lag = nz, n_ie, fold, sof_lag
        self.csl_unit, self.ack_mhr_offset = csl_unit, ack_mhr_offset
        # receivers
        self.rx_slot = Signal(4); self.rx_msof = Signal(); self.rx_mstb = Signal(); self.rx_mdata = Signal(8)
        self.rx_sof = Signal(nz); self.rx_stb = Signal(nz)
        self.rx_data = [Signal(8, name=f"rx_data{n}") for n in range(nz)]
        self.rx_rssi = [Signal(16, name=f"rx_rssi{n}") for n in range(nz)]
        # configuration
        self.enh_en = Signal(); self.sec_en = Signal(); self.fp_data = Signal()
        self.csl_en = Signal(); self.csl_all = Signal(); self.gate = Signal()
        self.ext = Signal(64); self.period = Signal(16)
        self.keys = [Signal(128, name=f"key{k}") for k in range(3)]
        self.kidx = [Signal(8, name=f"kidx{k}") for k in range(3)]; self.kval = Signal(3)
        self.fcnt = Signal(32); self.fcnt2 = Signal(32); self.fcnt_inc = Signal(); self.fcnt2_inc = Signal()
        self.ie_mode = [Signal(2, name=f"ie{e}_mode") for e in range(n_ie)]
        self.ie_csl = [Signal(name=f"ie{e}_csl") for e in range(n_ie)]
        self.ie_len = [Signal(4, name=f"ie{e}_len") for e in range(n_ie)]
        self.ie_addr = [Signal(64, name=f"ie{e}_addr") for e in range(n_ie)]
        self.ie_patch = [Signal(16, name=f"ie{e}_patch") for e in range(n_ie)]
        self.blob_w_addr = Signal(range(n_ie * 16)); self.blob_w_data = Signal(8); self.blob_w_en = Signal()
        self.lut_w_addr = Signal(10); self.lut_w_data = Signal(8); self.lut_w_en = Signal()
        # time and the CSL schedule
        self.t32 = Signal(32); self.t_next = Signal(32); self.pt = Signal(30); self.win = Signal()
        # the caller's automatic-ACK machinery
        self.ack_start = Signal(); self.ack_slot = Signal(4); self.ack_dreq = Signal()
        self.fp_elig = Signal(); self.src_req = Signal(); self.pending = Signal()
        self.ack_fire = Signal()               # the ACK's turnaround elapsed
        self.ack_drop = Signal()               # comb: withhold this ACK (no ACK at all)
        self.ack_enh = Signal()                # comb: the ACK RAM holds this frame's Enh-ACK, not yet fired
        self.ack_count = Signal(8)             # bytes the transmitter sends from the ACK RAM (PHR + MPDU w/o FCS)
        self.ack_rd = Signal(6); self.ack_byte = Signal(8)      # comb read port for the transmitter
        self.ack_go = Signal()                 # the Enh-ACK got the transmitter
        self.ack_sent = Signal()               # ... and the transmitter finished it
        self.ack_deny = Signal()               # ... or it was dropped waiting
        self.kill = Signal()                   # the transmit chain was reset
        self.ack_ok = Signal(nz, init=(1 << nz) - 1)   # per slot: automatic ACKs allowed (`gate`)
        # events
        self.ev_stb = Signal(); self.ev_status = Signal(4); self.ev_slot = Signal(4); self.ev_seq = Signal(8)
        self.ev_flags = Signal(4); self.ev_ext = Signal(); self.ev_fcnt = Signal(32); self.ev_kix = Signal(8)

    def elaborate(self, platform):
        m = Module()
        nz, n_ie = self.nz, self.n_ie
        f_enh, f_sec, f_fpd, f_csl, f_csl_all = self.enh_en, self.sec_en, self.fp_data, self.csl_en, self.csl_all
        period, keys, kidx, kval = self.period, self.keys, self.kidx, self.kval
        fcnt, fcnt2, fcnt_inc, fcnt2_inc = self.fcnt, self.fcnt2, self.fcnt_inc, self.fcnt2_inc
        ie_mode, ie_csl, ie_len, ie_addr, ie_patch = self.ie_mode, self.ie_csl, self.ie_len, self.ie_addr, self.ie_patch
        t32, tn, pt = self.t32, self.t_next, self.pt

        # ---- the per-peer IE bytes and the look-up tables ------------------------------------------------------------
        m.submodules.blob = blob = memory.Memory(shape=8, depth=n_ie * 16, init=[])
        bw = blob.write_port(); br = blob.read_port(domain="comb")
        m.submodules.lut = lut = memory.Memory(shape=8, depth=1024, init=[])
        lw = lut.write_port(); lr = lut.read_port(domain="sync")
        m.d.comb += [bw.addr.eq(self.blob_w_addr), bw.data.eq(self.blob_w_data), bw.en.eq(self.blob_w_en),
                     lw.addr.eq(self.lut_w_addr), lw.data.eq(self.lut_w_data), lw.en.eq(self.lut_w_en)]

        # ---- capture: the first CAP_LEN bytes of each slot's frame; window flag at SOF ------------------------------
        win_sof = self.win
        if self.sof_lag:
            win_d = Signal(self.sof_lag, reset_less=True)        # win_d[k] = the window k + 1 clocks ago
            m.d.sync += win_d.eq(Cat(self.win, win_d[:-1]))
            win_sof = win_d[-1]
        cap_a = Signal(5); cap_rd = []
        wflag = Signal(nz)
        for n in range(nz if not self.fold else 0):
            mem = memory.Memory(shape=8, depth=CAP_LEN, init=[])
            m.submodules[f"cap{n}"] = mem
            wp_ = mem.write_port(); rp_ = mem.read_port(domain="comb")
            ci = Signal(6, name=f"cap{n}_idx")
            with m.If(self.rx_sof[n]):
                m.d.sync += [ci.eq(0), wflag[n].eq(win_sof)]
            with m.Elif(self.rx_stb[n] & (ci != CAP_LEN)):
                m.d.sync += ci.eq(ci + 1)
            m.d.comb += [wp_.addr.eq(ci[0:5]), wp_.data.eq(self.rx_data[n]),
                         wp_.en.eq(self.rx_stb[n] & ~self.rx_sof[n] & (ci != CAP_LEN)), rp_.addr.eq(cap_a)]
            cap_rd.append(rp_.data)
            m.d.comb += self.ack_ok[n].eq(~self.gate | wflag[n])
        if self.fold:                       # one capture RAM (slot, byte) and one byte-counter RAM for every slot
            mem = memory.Memory(shape=8, depth=nz * CAP_LEN, init=[])
            m.submodules.cap = mem
            cnt = memory.Memory(shape=6, depth=nz, init=[0] * nz)
            m.submodules.cap_idx = cnt
            wp_ = mem.write_port(); rp_ = mem.read_port(domain="comb")
            cw = cnt.write_port(); cr = cnt.read_port(domain="comb")
            ci = Signal(6, name="cap_idx")
            m.d.comb += [cr.addr.eq(self.rx_slot), ci.eq(cr.data), cw.addr.eq(self.rx_slot)]
            with m.If(self.rx_msof):
                m.d.comb += [cw.data.eq(0), cw.en.eq(1)]
            with m.Elif(self.rx_mstb & (ci != CAP_LEN)):
                m.d.comb += [cw.data.eq(ci + 1), cw.en.eq(1)]
            m.d.comb += [wp_.addr.eq(Cat(ci[0:5], self.rx_slot)), wp_.data.eq(self.rx_mdata),
                         wp_.en.eq(self.rx_mstb & ~self.rx_msof & (ci != CAP_LEN))]
            for n in range(nz):
                with m.If(self.rx_msof & (self.rx_slot == n)):
                    m.d.sync += wflag[n].eq(win_sof)
                m.d.comb += self.ack_ok[n].eq(~self.gate | wflag[n])

        # ---- the ACK RAM -------------------------------------------------------------------------------------------
        m.submodules.ackram = ackram = memory.Memory(shape=8, depth=ACK_LEN, init=[])
        aw = ackram.write_port(); ar_tx = ackram.read_port(domain="comb"); ar_mic = ackram.read_port(domain="comb")
        m.d.comb += [ar_tx.addr.eq(self.ack_rd), self.ack_byte.eq(ar_tx.data)]

        # ---- enh: parser + Enh-ACK builder -------------------------------------------------------------------------
        slot = Signal(4); fc0 = Signal(8); fc1 = Signal(8)
        idx = Signal(6); rssi8 = Signal(8); dreq = Signal()
        cap = Signal(8)
        if self.fold:
            m.d.comb += [rp_.addr.eq(Cat(cap_a, slot)), cap.eq(Mux(slot < nz, rp_.data, 0)), cap_a.eq(idx[0:5])]
        else:
            m.d.comb += [cap.eq(Array(cap_rd)[slot]), cap_a.eq(idx[0:5])]
        ftype = fc0[0:3]; sec = fc0[3]; comp = fc0[6]
        seqsup = fc1[0]; dmode = fc1[2:4]; ver = fc1[4:6]; smode = fc1[6:8]
        v2 = ver == 2
        seqp = ~(seqsup & v2)
        dp = dmode[1]; sp = smode[1]; both_ext = (dmode == 3) & (smode == 3)
        dpan_c = Mux(v2, Mux(dp & sp, Mux(both_ext, ~comp, 1), Mux(dp, ~comp, Mux(sp, 0, comp))), dp)
        span_c = Mux(v2, sp & ~comp & ~(dp & both_ext), sp & ~comp)
        dpan_p = Signal(); span_p = Signal()
        o_dpan = Signal(6); o_span = Signal(6); o_src = Signal(6); o_aux = Signal(6); o_kid = Signal(6)
        seq = Signal(8); dpan = Signal(16); span = Signal(16); src_b = [Signal(8, name=f"src{k}") for k in range(8)]
        secctl = Signal(8); keyix = Signal(8)
        # decisions
        drop_flag = Signal(); drop_why = Signal(4)
        ie_hit = Signal(); ie_e = Signal(2); csl_inc = Signal(); blen = Signal(4)
        pv0 = Signal(8); pv1 = Signal(8); p0 = Signal(4); p1 = Signal(4); s0 = Signal(2); s1 = Signal(2)
        ksel = Signal(2); a_fcnt = Signal(32)
        pan_p = Signal(); pan_v = Signal(16)
        wp = Signal(6); sub = Signal(4)
        # session (the ACK RAM's contents)
        S_FREE, S_BUILT, S_FIRED, S_ONAIR = range(4)
        sess = Signal(2)
        s_seq = Signal(8); s_slot = Signal(4); s_sec = Signal(); s_csl = Signal(); s_ie = Signal(); s_fp = Signal()
        s_kix = Signal(8); s_fcnt = Signal(32); s_count = Signal(6); csl_pos = Signal(6); mic_pos = Signal(6)
        s_ksel = Signal(2)
        m.d.comb += self.ack_count.eq(s_count)
        building = Signal()

        def ev(ev_slot, flags, ev_seq, status, ext=False):
            """One event in this clock (comb; where two sites speak in one clock the later one in this file wins).
            Returns no statements."""
            m.d.comb += [self.ev_stb.eq(1), self.ev_slot.eq(ev_slot), self.ev_flags.eq(flags), self.ev_seq.eq(ev_seq),
                         self.ev_status.eq(status), self.ev_ext.eq(int(ext))]
            return []

        def drop(why):
            return [drop_flag.eq(1), drop_why.eq(why)] + ev(slot, C(0, 4), seq, why)

        bw_a = Signal(6); bw_d = Signal(8); bw_en = Signal()       # builder's ACK RAM write
        pw_a = Signal(6); pw_d = Signal(8); pw_en = Signal()       # patch engine's write
        m.d.comb += [aw.addr.eq(Mux(bw_en, bw_a, pw_a)), aw.data.eq(Mux(bw_en, bw_d, pw_d)), aw.en.eq(bw_en | pw_en)]

        def emit(byte):
            m.d.comb += [bw_a.eq(wp), bw_d.eq(byte), bw_en.eq(1)]
            m.d.sync += wp.eq(wp + 1)

        hit = [Signal(name=f"ie{e}_hit") for e in range(n_ie)]
        src64 = Cat(*src_b)
        for e in range(n_ie):
            m.d.comb += hit[e].eq((ie_mode[e] == smode) & (smode[1]) &
                                  Mux(smode == 3, ie_addr[e] == src64, ie_addr[e][0:16] == src64[0:16]))
        kmatch = [Signal(name=f"kmatch{k}") for k in range(3)]
        for k in range(3):
            m.d.comb += kmatch[k].eq(kval[k] & (kidx[k] == keyix))

        m.d.sync += self.src_req.eq(0)
        with m.FSM() as efsm:
            with m.State("IDLE"):
                with m.If(self.ack_start):
                    m.d.sync += [slot.eq(self.ack_slot), idx.eq(0), drop_flag.eq(0), dreq.eq(self.ack_dreq),
                                 rssi8.eq(Mux(Array(self.rx_rssi)[self.ack_slot][8:].any(), 0xFF,
                                              Array(self.rx_rssi)[self.ack_slot][0:8]))]
                    m.next = "FC0"
            with m.State("FC0"):
                m.d.sync += [fc0.eq(cap), idx.eq(1)]
                m.next = "FC1"
            with m.State("FC1"):
                m.d.sync += [fc1.eq(cap), idx.eq(2)]
                m.next = "CALC"
            with m.State("CALC"):
                o2 = 2 + seqp
                m.d.sync += [dpan_p.eq(dpan_c), span_p.eq(span_c), o_dpan.eq(o2),
                             o_span.eq(o2 + (dpan_c << 1) + _alen(dmode)),
                             o_src.eq(o2 + (dpan_c << 1) + _alen(dmode) + (span_c << 1)),
                             o_aux.eq(o2 + (dpan_c << 1) + _alen(dmode) + (span_c << 1) + _alen(smode)),
                             seq.eq(0)]
                m.next = "WALK"
            with m.State("WALK"):                  # idx 2..31: pick the fields by offset
                with m.If((idx == 2) & seqp):
                    m.d.sync += seq.eq(cap)
                with m.If(dpan_p & (idx == o_dpan)): m.d.sync += dpan[0:8].eq(cap)
                with m.If(dpan_p & (idx == o_dpan + 1)): m.d.sync += dpan[8:16].eq(cap)
                with m.If(span_p & (idx == o_span)): m.d.sync += span[0:8].eq(cap)
                with m.If(span_p & (idx == o_span + 1)): m.d.sync += span[8:16].eq(cap)
                with m.If((idx >= o_src) & (idx < o_aux)):
                    with m.Switch((idx - o_src)[0:3]):
                        for k in range(8):
                            with m.Case(k): m.d.sync += src_b[k].eq(cap)
                with m.If(idx == o_aux):
                    m.d.sync += [secctl.eq(cap), o_kid.eq(o_aux + 1 + Mux(v2 & cap[5], 0, 4))]
                with m.If((idx > o_aux) & (idx == o_kid)):
                    m.d.sync += keyix.eq(cap)
                m.d.sync += idx.eq(idx + 1)
                with m.If(idx == CAP_LEN - 1):
                    m.next = "DECIDE"
            with m.State("DECIDE"):
                m.d.sync += [self.fp_elig.eq(Mux(v2, (ftype == 1) | (ftype == 3), dreq | (f_fpd & (ftype == 1)))),
                             self.src_req.eq(1)]
                # the IE table entry for this source, the key, the counter
                m.d.sync += [ie_hit.eq(Cat(*hit).any()), pan_p.eq(dpan_p | span_p), pan_v.eq(Mux(span_p, span, dpan))]
                for e in reversed(range(n_ie)):
                    with m.If(hit[e]):
                        m.d.sync += [ie_e.eq(e), blen.eq(ie_len[e]), p0.eq(ie_patch[e][0:4]), s0.eq(ie_patch[e][4:6]),
                                     p1.eq(ie_patch[e][8:12]), s1.eq(ie_patch[e][12:14])]
                with m.If(~Cat(*hit).any()):
                    m.d.sync += [blen.eq(0), s0.eq(0), s1.eq(0)]
                m.d.sync += csl_inc.eq(f_csl & (period != 0) & (f_csl_all | Cat(*[hit[e] & ie_csl[e] for e in range(n_ie)]).any()))
                with m.If(~(f_enh & v2)):
                    m.next = "IDLE"                # 2003/2006 frame: the imm-ACK path; only FP was wanted
                with m.Elif(sess != S_FREE):
                    m.d.sync += drop(ENH_BUSY)
                    m.next = "IDLE"
                with m.Elif(~seqp):
                    m.d.sync += drop(ENH_NOSEQ)
                    m.next = "IDLE"
                with m.Elif(~smode[1]):
                    m.d.sync += drop(ENH_NOSRC)
                    m.next = "IDLE"
                with m.Elif(sec & ((secctl[0:3] != 5) | (secctl[3:5] != 1))):
                    m.d.sync += drop(ENH_SECLEVEL)
                    m.next = "IDLE"
                with m.Elif(sec & (~f_sec | ~Cat(*kmatch).any())):
                    m.d.sync += drop(ENH_NOKEY)
                    m.next = "IDLE"
                with m.Else():
                    with m.If(sec):
                        with m.If(kmatch[1]):
                            m.d.sync += [ksel.eq(1), a_fcnt.eq(fcnt)]
                            m.d.comb += fcnt_inc.eq(1)
                        with m.Elif(kmatch[0]):
                            m.d.sync += [ksel.eq(0), a_fcnt.eq(fcnt2)]
                            m.d.comb += fcnt2_inc.eq(1)
                        with m.Else():
                            m.d.sync += [ksel.eq(2), a_fcnt.eq(0)]
                    m.next = "LUT0"
            with m.State("LUT0"):                 # metric LUT reads (sync, one clock each)
                m.d.comb += lr.addr.eq(Cat(rssi8, s0))
                m.next = "LUT1"
            with m.State("LUT1"):
                m.d.comb += lr.addr.eq(Cat(rssi8, s1))
                m.d.sync += [pv0.eq(lr.data), wp.eq(2), sub.eq(0)]
                m.next = "LUT2"
            with m.State("LUT2"):
                m.d.sync += pv1.eq(lr.data)
                m.next = "B_FC1"
            # ---- emission (byte 0 = PHR and byte 1 = FC0 are written last) ----
            with m.State("B_FC1"):
                emit(Cat(C(0, 1), csl_inc | (blen != 0), smode, C(2, 2), C(0, 2)))
                m.next = "B_SEQ"
            with m.State("B_SEQ"):
                emit(seq)
                m.next = "B_PAN"
            with m.State("B_PAN"):
                with m.If(~pan_p):
                    m.next = "B_DST"
                with m.Else():
                    emit(Mux(sub[0], pan_v[8:16], pan_v[0:8]))
                    m.d.sync += sub.eq(sub + 1)
                    with m.If(sub[0]):
                        m.d.sync += sub.eq(0)
                        m.next = "B_DST"
            with m.State("B_DST"):
                emit(Array(src_b)[sub[0:3]])
                m.d.sync += sub.eq(sub + 1)
                with m.If(sub == Mux(smode == 3, 7, 1)):
                    m.d.sync += sub.eq(0)
                    m.next = "B_SEC"
            with m.State("B_SEC"):
                with m.If(~sec):
                    m.next = "B_CSL"
                with m.Else():
                    emit(Array([C(0x0D, 8), a_fcnt[0:8], a_fcnt[8:16], a_fcnt[16:24], a_fcnt[24:32], keyix])[sub[0:3]])
                    m.d.sync += sub.eq(sub + 1)
                    with m.If(sub == 5):
                        m.d.sync += sub.eq(0)
                        m.next = "B_CSL"
            with m.State("B_CSL"):
                with m.If(~csl_inc):
                    m.next = "B_BLOB"
                with m.Else():
                    with m.If(sub == 2):
                        m.d.sync += csl_pos.eq(wp)
                    emit(Array([C(0x04, 8), C(0x0D, 8), C(0, 8), C(0, 8), period[0:8], period[8:16]])[sub[0:3]])
                    m.d.sync += sub.eq(sub + 1)
                    with m.If(sub == 5):
                        m.d.sync += sub.eq(0)
                        m.next = "B_BLOB"
            with m.State("B_BLOB"):
                m.d.comb += br.addr.eq(Cat(sub, ie_e))
                with m.If(sub == blen):
                    m.d.sync += [sub.eq(0), mic_pos.eq(wp)]
                    m.next = "B_MIC"
                with m.Else():
                    emit(Mux((s0 != 0) & (sub == p0), pv0, Mux((s1 != 0) & (sub == p1), pv1, br.data)))
                    m.d.sync += sub.eq(sub + 1)
            with m.State("B_MIC"):
                with m.If(~sec):
                    m.next = "FIN0"
                with m.Else():
                    emit(0)
                    m.d.sync += sub.eq(sub + 1)
                    with m.If(sub == 3):
                        m.d.sync += sub.eq(0)
                        m.next = "FIN0"
            with m.State("FIN0"):                 # PHR = MPDU length with FCS = (wp - 1) + 2
                m.d.comb += [bw_a.eq(0), bw_d.eq(wp + 1), bw_en.eq(1)]
                m.next = "FIN1"
            with m.State("FIN1"):                 # FC0 with Frame Pending (SrcMatch answered long ago)
                m.d.comb += [bw_a.eq(1), bw_d.eq(Cat(C(2, 3), sec, self.pending, C(0, 1), ~pan_p, C(0, 1))), bw_en.eq(1)]
                m.d.sync += [sess.eq(S_BUILT), s_seq.eq(seq), s_slot.eq(slot), s_sec.eq(sec), s_csl.eq(csl_inc),
                             s_ie.eq(ie_hit), s_fp.eq(self.pending), s_kix.eq(keyix), s_fcnt.eq(a_fcnt),
                             s_count.eq(wp), s_ksel.eq(ksel)]
                m.next = "IDLE"
        m.d.comb += building.eq(~efsm.ongoing("IDLE"))
        # a frame's ACK is withheld if its Enh-ACK was refused (drop_flag, until the next scheduled ACK) or is still
        # being built when the turnaround ends (cannot happen with the default 192 us; counted as not_ready)
        m.d.comb += [self.ack_drop.eq(drop_flag | building), self.ack_enh.eq(sess == S_BUILT)]

        # ---- session: the built Enh-ACK through fire, grant and air --------------------------------------------------
        patch_go = Signal()

        def enh_ev(status, ext=False):
            return ev(s_slot, Cat(s_ie, s_fp, s_csl, s_sec), s_seq, status, ext)

        with m.If(self.ack_fire & building):
            ev(slot, C(0, 4), seq, ENH_NOTREADY)
        with m.If(self.kill & (sess != S_FREE)):
            m.d.sync += [sess.eq(S_FREE)] + enh_ev(ENH_KILLED)
        with m.Elif(sess == S_BUILT):
            with m.If(self.ack_start & ~self.ack_fire):     # a newer frame took the ACK timer before this one fired
                m.d.sync += [sess.eq(S_FREE)] + enh_ev(ENH_SUPERSEDED)
            with m.Elif(self.ack_fire):
                with m.If(self.ack_go):
                    m.d.sync += sess.eq(S_ONAIR)
                    m.d.comb += patch_go.eq(1)
                with m.Else():
                    m.d.sync += sess.eq(S_FIRED)
        with m.Elif(sess == S_FIRED):
            with m.If(self.ack_go):
                m.d.sync += sess.eq(S_ONAIR)
                m.d.comb += patch_go.eq(1)
            with m.Elif(self.ack_deny):
                m.d.sync += [sess.eq(S_FREE)] + enh_ev(ENH_LATE)
            with m.Elif(self.ack_fire):
                m.d.sync += [sess.eq(S_FREE)] + enh_ev(ENH_SUPERSEDED)
        with m.Elif(sess == S_ONAIR):
            with m.If(self.ack_sent):
                m.d.sync += sess.eq(S_FREE)
                with m.If(s_sec):                  # the counter used, for OpenThread's mAckFrameCounter / mAckKeyId
                    m.d.sync += enh_ev(ENH_SENT, ext=True)
                with m.Else():
                    m.d.sync += enh_ev(ENH_SENT)

        # ---- patch at the grant: CSL phase for the real air time, then the MIC -------------------------------------
        m.submodules.aes = aes = AesCoreLut32()
        t_mhr = Signal(32); d = Signal(signed(34)); q = Signal(16); rem = Signal(31); it = Signal(5); ph = Signal(16)
        x = Signal(128); blk = Signal(128); sb = Signal(7); la = Signal(6); nblk = Signal(3); bk = Signal(3)
        nonce = Cat(*([self.ext[8 * (7 - k):8 * (8 - k)] for k in range(8)] +
                      [s_fcnt[8 * (3 - k):8 * (4 - k)] for k in range(4)] + [C(5, 8)]))      # 13 bytes, byte 0 first
        m.d.comb += [aes.key.eq(Array(keys)[s_ksel])]     # the slot's key at MIC time (a rekey mid-ACK is the host's race)
        pid = Signal(2)
        with m.FSM() as pfsm:
            with m.State("IDLE"):
                with m.If(patch_go):
                    m.d.sync += [t_mhr.eq(t32 + self.ack_mhr_offset), it.eq(0)]
                    m.next = "PH_D"
            with m.State("PH_D"):
                with m.If(~s_csl):
                    m.next = "MIC0"
                with m.Else():
                    m.d.sync += d.eq((tn - t_mhr)[0:32].as_signed())
                    m.next = "PH_ADJ"
            with m.State("PH_ADJ"):               # bring d into (0, pt], at most 31 steps
                m.d.sync += it.eq(it + 1)
                with m.If((d > pt) & (it != 31)):
                    m.d.sync += d.eq(d - pt)
                with m.Elif((d <= 0) & (it != 31)):
                    m.d.sync += d.eq(d + pt)
                with m.Else():
                    m.d.sync += [rem.eq(d[0:31] + self.csl_unit // 2), q.eq(0), it.eq(15)]
                    m.next = "PH_DIV"
            with m.State("PH_DIV"):               # restoring division by csl_unit, 16 quotient bits
                dv = Signal(47)
                m.d.comb += dv.eq(C(self.csl_unit, 14) << it)
                with m.If(rem >= dv):
                    m.d.sync += [rem.eq(rem - dv), q.eq(q | (1 << it))]
                m.d.sync += it.eq(it - 1)
                with m.If(it == 0):
                    m.next = "PH_W0"
            with m.State("PH_W0"):
                m.d.sync += ph.eq(Mux(q <= 1, period, q))    # Thread 1.4.1 3.2.6.3.5: phase > 1 (enhack_model.csl_phase)
                m.next = "PH_W1"
            with m.State("PH_W1"):
                m.d.comb += [pw_a.eq(csl_pos), pw_d.eq(ph[0:8]), pw_en.eq(1)]
                m.next = "PH_W2"
            with m.State("PH_W2"):
                m.d.comb += [pw_a.eq(csl_pos + 1), pw_d.eq(ph[8:16]), pw_en.eq(1)]
                m.next = "MIC0"
            with m.State("MIC0"):                 # B0 = 0x49 | nonce | l(m) = 0
                with m.If(~s_sec):
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += [la.eq(mic_pos - 1), bk.eq(0)]
                    with m.If(aes.ready):
                        m.d.comb += [aes.din.eq(Cat(C(0x49, 8), nonce, C(0, 16))), aes.start.eq(1)]
                        m.next = "MIC_W0"
            with m.State("MIC_W0"):
                m.d.sync += nblk.eq((la + 2 + 15) >> 4)
                with m.If(aes.done):
                    m.d.sync += [x.eq(aes.dout), sb.eq(0), blk.eq(0)]
                    m.next = "MIC_ASM"
            with m.State("MIC_ASM"):              # stream byte s of l(a) || a || 0-pad into the block
                gs = Signal(7)
                m.d.comb += gs.eq(Cat(sb[0:4], bk))                 # global stream index = 16 * bk + byte
                m.d.comb += ar_mic.addr.eq(gs - 1)                  # stream byte gs >= 2 is a[gs - 2] = RAM[gs - 1]
                byte = Mux(gs == 0, 0, Mux(gs == 1, la, Mux(gs < la + 2, ar_mic.data, 0)))
                with m.Switch(sb[0:4]):
                    for k in range(16):
                        with m.Case(k): m.d.sync += blk[8 * k:8 * k + 8].eq(byte)
                m.d.sync += sb.eq(sb + 1)
                with m.If(sb[0:4] == 15):
                    m.next = "MIC_GO"
            with m.State("MIC_GO"):
                with m.If(aes.ready):
                    m.d.comb += [aes.din.eq(x ^ blk), aes.start.eq(1)]
                    m.next = "MIC_W1"
            with m.State("MIC_W1"):
                with m.If(aes.done):
                    m.d.sync += [x.eq(aes.dout), sb.eq(0), bk.eq(bk + 1)]
                    with m.If(bk + 1 == nblk):
                        m.next = "MIC_A0"
                    with m.Else():
                        m.next = "MIC_ASM"
            with m.State("MIC_A0"):
                with m.If(aes.ready):
                    m.d.comb += [aes.din.eq(Cat(C(0x01, 8), nonce, C(0, 16))), aes.start.eq(1)]
                    m.d.sync += pid.eq(0)
                    m.next = "MIC_W2"
            with m.State("MIC_W2"):
                with m.If(aes.done):
                    m.d.sync += blk.eq(aes.dout ^ x)
                    m.next = "MIC_WR"
            with m.State("MIC_WR"):
                m.d.comb += [pw_a.eq(mic_pos + pid), pw_d.eq(Array(blk[8 * k:8 * k + 8] for k in range(4))[pid]),
                             pw_en.eq(1)]
                m.d.sync += pid.eq(pid + 1)
                with m.If(pid == 3):
                    m.next = "IDLE"
        m.d.comb += [self.ev_fcnt.eq(s_fcnt), self.ev_kix.eq(s_kix)]
        return m
