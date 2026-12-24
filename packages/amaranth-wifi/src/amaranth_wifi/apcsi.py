"""CsiReport: channel-state records from the AP receiver's own LTF estimate (WifiApRx(csi=True), APRX_NOTES.md
"Channel-state reports").

WifiApRx's ApProc computes, for every candidate, the LTF estimate H (its H RAM: the FFT of LTF1 + LTF2 times the LTF
sign, 23-bit), its exponent and the sum of its CORDIC magnitudes. At the EOF of a frame whose L-SIG passed it
strobes `go` with that frame's fields; this block applies the record gate and the rate limiter of the former CSI
receiver (fixed.gate_drop, fixed.Limiter: the same command fields, the same reset values) and writes the record
in fixed.record_words' format (aprx_fixed.csi_words is the bit-exact model) into its own FIFO, between records a
status record every 2^20 samples. It never makes ApProc wait:

  * a record starts only when the FIFO has room for the longest record (66 words) and then writes one word per
    clock; without room it is dropped and counted (status index 6, `full`);
  * it reads ApProc's H RAM and its first-24-bytes RAM for at most ~75 clocks after `go`; ApProc writes them again
    only for the next frame's LTF (H RAM) or bytes, which is at least the next candidate's coarse CFO plus nine
    correlation chunks (> 900 clocks) later, so the two never overlap;
  * a status record (7 words) in progress delays a record by at most 7 clocks.
"""
from amaranth import *
from amaranth.lib import wiring, fifo
from amaranth.lib.wiring import In, Out

from . import fixed as fx
from . import aprx_fixed as ax
from .wififront import bitlen

HW = 23                         # H RAM entries: two signed 23-bit values (re in the low half)
MSUM_W = 31                     # sum of 52 CORDIC magnitudes of 23-bit values: < 2^30


class CsiReport(wiring.Component):
    def __init__(self, depth=512, source=ax.CSI_SRC, meanlog_off=fx.MEANLOG_OFF, htsig=False):
        # meanlog_off: log2(52 x the magnitude unit's gain) in 1/256 units (fx.MEANLOG_OFF for the CORDIC's K;
        # aprx_fixed.MEANLOG_OFF_MAG for WifiApRx(rotator="mult"))
        # htsig: word 3 = ht_word (aprx_fixed.htsig_word) and, for an HT frame, the EOF's byte count = ht_len
        # (HT-SIG LENGTH, 0 unless its CRC passed); without, word 3 is 0 and an HT frame counts 0 bytes
        self.depth, self.source, self.meanlog_off, self.htsig = depth, source, meanlog_off, htsig
        extra = {"ht_word": In(24), "ht_len": In(16)} if htsig else {}
        super().__init__({**extra,
            # one frame, valid with `go` (the frame's EOF)
            "go": In(1), "t_ltf": In(24), "cfo20": In(16), "snr_q": In(8), "nib": In(4), "length": In(12),
            "ht": In(1), "clip_hdr": In(1), "clip": In(1), "csi_exp": In(4), "msum": In(MSUM_W), "fcs_ok": In(1),
            "ovf": In(1),
            # ApProc's H RAM and byte RAM (synchronous reads: data the clock after the address)
            "h_rd": Out(1), "h_addr": Out(6), "h_data": In(2 * HW),
            "b_addr": Out(5), "b_data": In(8),
            # configuration (WifiApRx's csi_opcode fields 3-6) and the status record's inputs
            "en": In(1), "chan": In(3), "min_snr": In(8), "max_cfo": In(8), "lim_n": In(8), "lim_w": In(5),
            "ts_base": In(24), "stat_bit": In(1),
            "cnt_ovf": In(16), "cnt_cand_drops": In(16), "cnt_frames": In(16),
            "word": Out(32), "valid": Out(1), "ready": In(1),
            "gated": Out(16), "limited": Out(16), "cfo_gated": Out(16), "full": Out(16),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.out = outf = fifo.SyncFIFOBuffered(width=32, depth=self.depth)
        m.d.comb += [self.word.eq(outf.r_data), self.valid.eq(outf.r_rdy), outf.r_en.eq(self.ready),
                     outf.w_en.eq(0)]

        def emit(kind, payload):
            pv = Value.cast(payload)
            pv = pv[:24] if len(pv) >= 24 else Cat(pv, C(0, 24 - len(pv)))
            m.d.comb += [outf.w_data.eq(Cat(pv, C(kind, 2), C(self.source, 6))), outf.w_en.eq(1)]

        # the frame, latched at `go` (ApProc moves on to the next candidate at once)
        t_ltf = Signal(24); cfo20 = Signal(16); snr_q = Signal(8); nib = Signal(4); length = Signal(12)
        ht = Signal(); clip_hdr = Signal(); clip = Signal(); csi_exp = Signal(4); msum = Signal(MSUM_W)
        fcs_ok = Signal(); ovf = Signal(); pend = Signal()
        with m.If(self.go):
            m.d.sync += [t_ltf.eq(self.t_ltf), cfo20.eq(self.cfo20), snr_q.eq(self.snr_q), nib.eq(self.nib),
                         length.eq(self.length), ht.eq(self.ht), clip_hdr.eq(self.clip_hdr), clip.eq(self.clip),
                         csi_exp.eq(self.csi_exp), msum.eq(self.msum), fcs_ok.eq(self.fcs_ok), ovf.eq(self.ovf),
                         pend.eq(self.en)]
        if self.htsig:
            ht_word = Signal(24); ht_len = Signal(16)
            with m.If(self.go):
                m.d.sync += [ht_word.eq(self.ht_word), ht_len.eq(self.ht_len)]

        gated = Signal(16); limited = Signal(16); cfo_gated = Signal(16); full = Signal(16)
        m.d.comb += [self.gated.eq(gated), self.limited.eq(limited), self.cfo_gated.eq(cfo_gated),
                     self.full.eq(full)]
        lim_win = Signal(24); lim_have = Signal(); lim_cnt = Signal(8)

        # status timer (as the CSI receiver: on each change of the 20 MS/s index bit 20)
        st_prev = Signal(); st_pend = Signal(); st_k = Signal(3)
        m.d.sync += st_prev.eq(self.stat_bit)
        with m.If(self.stat_bit != st_prev):
            m.d.sync += st_pend.eq(1)

        # log2 of msum (fixed.log2_fix) -> mean |H| in 8.8 (fixed.Rec.mean_log)
        lg_e = Signal(range(MSUM_W + 1)); lg_top = Signal(7); mean_log = Signal(16)
        bl = bitlen(m, msum, MSUM_W, "csi_bl")
        lg_tab = Array(C(v, 11) for v in fx.LOG2_TAB)

        k = Signal(7); rv = Signal(); kd = Signal(5); acc3 = Signal(16)
        fmt = Signal(2)
        m.d.comb += fmt.eq(Cat(ht, C(0, 1)))
        hdr = Signal()
        m.d.comb += hdr.eq(fcs_ok & ~ht)
        nbytes = Signal(16)
        m.d.comb += nbytes.eq(Mux(ht, ht_len if self.htsig else 0, length))

        with m.FSM(name="csi"):
            with m.State("IDLE"):
                with m.If(pend & ~self.go):
                    m.d.sync += pend.eq(0)
                    m.next = "GATE"
                with m.Elif(st_pend & (outf.level <= self.depth - len(ax.CSI_STAT_NAMES))):
                    m.d.sync += [st_pend.eq(0), st_k.eq(0)]
                    m.next = "STAT"
            with m.State("STAT"):
                vals = Array([gated, limited, self.cnt_ovf, self.cnt_cand_drops, self.cnt_frames, cfo_gated, full,
                              C(0, 16)])
                emit(3, Cat(vals[st_k], C(0, 5), st_k))
                m.d.sync += st_k.eq(st_k + 1)
                with m.If(st_k == len(ax.CSI_STAT_NAMES) - 1):
                    m.next = "IDLE"
            with m.State("GATE"):
                # fixed.gate_drop (parity and a legal RATE are part of L-SIG ok here), then fixed.Limiter
                msnr = self.min_snr.as_signed()
                snr_ok = (self.min_snr == 0) | ((length >= fx.MIN_LEN) & (snr_q.as_signed() >= msnr))
                cfs = cfo20.as_signed()
                cfo_abs = Signal(17)
                m.d.comb += cfo_abs.eq(Mux(cfs < 0, -cfs, cfs))
                cfo_ok = (self.max_cfo == 0) | (cfo_abs <= Cat(C(0, 7), self.max_cfo))
                win = Signal(24)
                wsel = Mux(self.lim_w > fx.LIM_W_MAX, fx.LIM_W_MAX, self.lim_w)
                m.d.comb += win.eq(t_ltf >> wsel)
                new_win = ~lim_have | (win != lim_win)
                with m.If(ovf):                                  # samples overwritten: counted by ApProc (ovf)
                    m.next = "IDLE"
                with m.Elif(~(snr_ok | fcs_ok)):
                    m.d.sync += gated.eq(gated + 1)
                    m.next = "IDLE"
                with m.Elif(~(cfo_ok | fcs_ok)):
                    m.d.sync += cfo_gated.eq(cfo_gated + 1)
                    m.next = "IDLE"
                with m.Elif(self.lim_n == 0):
                    m.next = "LOG0"
                with m.Elif(new_win):
                    m.d.sync += [lim_win.eq(win), lim_have.eq(1), lim_cnt.eq(1)]
                    m.next = "LOG0"
                with m.Elif(lim_cnt < self.lim_n):
                    m.d.sync += lim_cnt.eq(lim_cnt + 1)
                    m.next = "LOG0"
                with m.Else():
                    m.d.sync += limited.eq(limited + 1)
                    m.next = "IDLE"
            with m.State("LOG0"):
                m.d.sync += lg_e.eq(bl - 1)
                m.next = "LOG1"
            with m.State("LOG1"):
                m.d.sync += lg_top.eq((Cat(C(0, 7), msum) >> lg_e)[:7])
                m.next = "LOG2"
            with m.State("LOG2"):
                v = Signal(signed(19))
                m.d.comb += v.eq((((lg_e << 10) + lg_tab[lg_top]) >> 2) - self.meanlog_off)
                m.d.sync += mean_log.eq(Mux(msum == 0, 0, Mux(v < 0, 0, v)))
                m.next = "ROOM"
            with m.State("ROOM"):
                with m.If(outf.level <= self.depth - ax.CSI_MAX_WORDS):
                    emit(0, (t_ltf + (t_ltf << 1) + self.ts_base)[:24])
                    m.next = "R1"
                with m.Else():
                    m.d.sync += full.eq(full + 1)
                    m.next = "IDLE"
            with m.State("R1"):
                emit(1, Cat(snr_q, cfo20))
                m.next = "R2"
            with m.State("R2"):
                emit(1, Cat(self.chan, clip, clip_hdr, C(1, 1), fmt, length, nib))
                m.next = "R3"
            with m.State("R3"):
                emit(1, ht_word if self.htsig else 0)             # HT-SIG fields (0: not decoded)
                m.d.sync += [k.eq(0), rv.eq(0)]
                m.next = "R4"
            with m.State("R4"):
                emit(1, Cat(mean_log, C(2, 4), csi_exp))
                m.next = "RH"
            with m.State("RH"):
                m.d.comb += [self.h_rd.eq(1), self.h_addr.eq(k[:6])]
                m.d.sync += [rv.eq(k < 52), k.eq(k + 1)]
                with m.If(rv):
                    hrr = self.h_data[0:HW].as_signed() >> csi_exp
                    hii = self.h_data[HW:2 * HW].as_signed() >> csi_exp
                    emit(1, Cat(hii[:12], hrr[:12]))
                with m.If(k == 52):
                    m.d.sync += [k.eq(0), rv.eq(0)]
                    with m.If(hdr):
                        m.next = "RB"
                    with m.Else():
                        m.next = "RE"
            with m.State("RB"):
                # PSDU bytes 0-23, three per word, one byte read a clock; bytes past LENGTH are 0
                m.d.comb += self.b_addr.eq(k[:5])
                m.d.sync += [k.eq(k + 1), kd.eq(k[:5]), rv.eq(k < 24)]
                byte = Signal(8)
                m.d.comb += byte.eq(Mux(kd < length, self.b_data, 0))
                with m.If(rv):
                    with m.Switch(kd % 3):
                        with m.Case(0):
                            m.d.sync += acc3[:8].eq(byte)
                        with m.Case(1):
                            m.d.sync += acc3[8:16].eq(byte)
                        with m.Case(2):
                            emit(1, Cat(acc3, byte))
                with m.If(rv & (kd == 23)):
                    m.d.sync += rv.eq(0)
                    m.next = "RE"
            with m.State("RE"):
                emit(2, Cat(nbytes, C(0, 6), hdr, fcs_ok))
                m.next = "IDLE"
        return m
