"""Per-frame half of the Wi-Fi CSI receiver: from a detector candidate to the source-53 record.

One frame at a time, in the order of fixed.py `Processor.process` and bit-exact to it:

  coarse CFO   CORDIC angle of the candidate's 64-term C sum (normalised to 30 bits), / 16
  timing       z = y e^{j n inc_c} for 400 samples into ZRAM; 337 correlations with the LTF (8 lanes, 71 clocks per
               8 positions), CORDIC magnitudes into XCRAM; first maximum of xc[i] + xc[i + 64]
  fine CFO     GI2 + LTF1 against LTF2 (lag 64) from ZRAM, CORDIC angle / 64
  LTF          fetch 128 samples derotated by the total increment; S = LTF1 + LTF2 and D = LTF1 - LTF2 through
               the FFT; H = FFT(S) x L into HRAM, SNR from sum |FFT(S)|^2 / 2 sum |FFT(D)|^2 (log2 unit), block
               exponents, |H18|^2 per subcarrier, pilot weights, mean |H| (CORDIC magnitudes)
  symbols      FFT, W = Y conj(H18) >> sw into WRAM, pilot phase (CORDIC) and |H|^2-weighted slope (divider),
               48 CORDIC rotations, 8-bit soft values into one of two deinterleaving banks
  decoding     a feeder pushes banks into the Viterbi (depuncturing 3/4); a bit sink parses L-SIG (24 bits), HT-SIG
               (48 bits, CRC-8) or descrambles the PSDU (CRC-32, the first 24 bytes kept)
  format       for 6 Mbit/s L-SIG: QBPSK test on the next symbol (HT-SIG attempt), then the HE repetition test
  clip flags   rail RAM scans of [t_ltf - 32, t_ltf + 128) and [t, max(end, t + 400))
  record       source-53 words into the output FIFO (WIFI_NOTES "CSI record as packet words")

The sample buffer and rail RAM are WifiCsi's; this block reads them. It waits for samples that have not arrived
yet (comparing with yn / rn), so it runs behind real time by however long the frames take; a sample that has
already been overwritten (the processor more than 8192 samples behind) marks the frame overflowed and no record
is sent (`ovf` counts them).

Debug port: dbg_stb / dbg_code / dbg_val give the intermediate values the tests compare with fixed.py
(DBG_* codes below). Unconnected in a normal build, so synthesis removes it.
"""
from amaranth import *
from amaranth.lib import wiring, memory, fifo
from amaranth.lib.wiring import In, Out

from amaranth_dsp.nco import NcoMix
from amaranth_dsp.cordic import Cordic
from amaranth_dsp.fft import Fft
from amaranth_dsp.viterbi import Viterbi

from . import fixed as fx
from .wififront import IDX, SB_BITS, RAIL_WBITS, C64W, CAND_W, bitlen

# debug codes
DBG_T, DBG_INC_C, DBG_I1, DBG_INC, DBG_S2, DBG_D2, DBG_SNR, DBG_EXP, DBG_MEAN = 1, 2, 3, 4, 5, 6, 7, 8, 9
DBG_PH, DBG_SLOPE, DBG_SIG, DBG_NSYM, DBG_IRE, DBG_IIM, DBG_RL, DBG_HT, DBG_FCS, DBG_CLIP, DBG_OVF = \
    10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20
DBG_SKIP, DBG_NOREC, DBG_NUM, DBG_DEN, DBG_VIT, DBG_BIT, DBG_SOFT = 21, 22, 23, 24, 25, 26, 27

ZW = 16                        # derotated sample width
XCW = 30                       # correlation magnitude
HW = 23                        # H = FFT(S) (17-bit input, unscaled 64-point)
WW = 29                        # W saturated to +-(2^28 - 1)
FINE_W = 39                    # fine-CFO sums: 96 terms of 2^31
NRM_W = 46                     # normaliser input (C64: 45 bits)
LOGW = 54                      # log2 unit input (2 d2 < 2^53)
NUM_W = 60                     # slope numerator: 4 x 19-bit w x 32-bit angle x 21
DEN_W = 30                     # slope denominator: w (19 bits) x 980
SNR_K = 12330                  # 40 log10(2) in 2^-10 x 2^-10... (dl x 12330 + 2^19) >> 20 = 0.25 dB units

USED_BINS = [int(k) % 64 for k in fx.USED_K]                 # uidx -> FFT bin
BIN_UIDX = {b: u for u, b in enumerate(USED_BINS)}
LTF_NEG = [int(v) < 0 for v in fx.LTF_USED]
PIDX = [int(p) for p in fx.PIDX]
PILOT_K = [int(k) for k in fx.PILOT_K]
PILOT_VAL = [int(v) for v in fx.PILOT_VAL]
DIDX = [int(d) for d in fx.DIDX]
DATA_K = [int(k) for k in fx.DATA_K]
INV48 = [0] * 48
for _k, _n in enumerate(fx.PERM48):
    INV48[int(_n)] = _k
POL = [int(p) for p in fx.PILOT_POL]
RATE_OF_NIB = {13: 6, 15: 9, 5: 12, 7: 18, 9: 24, 11: 36, 1: 48, 3: 54}
NDBPS_OF_NIB = {n: fx.NDBPS[r] for n, r in RATE_OF_NIB.items()}


def sx(v, w):
    """Sign-extend / reinterpret an Amaranth value as signed(w)."""
    return v[:w].as_signed() if len(v) >= w else v.as_signed()


class WifiProc(wiring.Component):
    def __init__(self, sb_bits=SB_BITS, debug=True, source=fx.SRC_WIFI):
        self.sb_bits = sb_bits
        self.source = source
        self.debug = debug
        super().__init__({
            "cand": In(CAND_W), "cand_valid": In(1), "cand_ready": Out(1),
            "yn": In(IDX), "rn": In(IDX),
            "sb_raddr": Out(sb_bits), "sb_rdata": In(32),
            "rr_raddr": Out(RAIL_WBITS), "rr_rdata": In(32),
            "chan": In(3), "ts_base": In(24),
            "min_snr": In(8), "max_cfo": In(8), "lim_n": In(8), "lim_w": In(5), "cand_drops": In(16),
            "word": Out(32), "valid": Out(1), "ready": In(1),
            "ovf": Out(16), "frames": Out(16), "gated": Out(16), "limited": Out(16), "cfo_gated": Out(16),
            "dbg_stb": Out(1), "dbg_code": Out(8), "dbg_val": Out(signed(64)),
        })

    # ------------------------------------------------------------------------------------------------ elaborate
    def elaborate(self, platform):
        m = Module()
        SBN = 1 << self.sb_bits

        def dbg(code, val):
            if self.debug:
                m.d.comb += [self.dbg_stb.eq(1), self.dbg_code.eq(code), self.dbg_val.eq(val)]

        # ================================================================ shared units
        m.submodules.cordic = cor = Cordic(20, 31, tag_width=7)
        m.submodules.fft = fft = Fft(64, fx.FFT_IN)
        m.submodules.vit = vit = Viterbi()
        m.submodules.derot = der = NcoMix(16, ZW, 16, +1, True, True)
        m.d.comb += cor.stb_in.eq(0)

        # ================================================================ fetch: y[base + off + k] e^{j (ph0 + k inc)}
        f_go = Signal(); f_base = Signal(IDX); f_off = Signal(17); f_cnt = Signal(10); f_inc = Signal(32)
        f_ph0 = Signal(32); f_k = Signal(10); f_busy = Signal(); f_rv = Signal(); ovf_frame = Signal()
        f_first = Signal(IDX)
        m.d.comb += [der.inc.eq(f_inc), der.phase0.eq(f_ph0), der.load.eq(0)]
        m.d.sync += f_rv.eq(0)
        with m.FSM(name="fetch"):
            with m.State("IDLE"):
                with m.If(f_go):
                    m.d.sync += [f_busy.eq(1), f_k.eq(0), f_first.eq(f_base + f_off)]
                    m.next = "WAIT"
            with m.State("WAIT"):
                last = f_first + f_cnt
                avail = (self.yn - last)[:IDX].as_signed() >= 0
                with m.If(avail):
                    with m.If((self.yn - f_first)[:IDX].as_signed() > SBN - 32):
                        m.d.sync += ovf_frame.eq(1)
                    m.d.comb += der.load.eq(1)
                    m.next = "RUN"
            with m.State("RUN"):
                m.d.comb += self.sb_raddr.eq((f_first + f_k)[:self.sb_bits])
                m.d.sync += [f_rv.eq(1), f_k.eq(f_k + 1)]
                with m.If(f_k == f_cnt - 1):
                    m.d.sync += f_busy.eq(0)
                    m.next = "IDLE"
        m.d.comb += [der.i_in.eq(self.sb_rdata[0:16].as_signed()), der.q_in.eq(self.sb_rdata[16:32].as_signed()),
                     der.stb_in.eq(f_rv)]
        zr = der.i; zi = der.q; zstb = der.stb
        zk = Signal(10)                                   # index of the fetch output on zr/zi now
        with m.If(f_go):
            m.d.sync += zk.eq(0)
        with m.Elif(zstb):
            m.d.sync += zk.eq(zk + 1)
        f_done = Signal()                                 # all outputs of the current fetch delivered
        m.d.comb += f_done.eq(~f_busy & ~f_go & (zk == f_cnt) & ~f_rv)

        # ================================================================ FFT job: real frames in, flush with zeros
        x_r = Signal(signed(fx.FFT_IN)); x_i = Signal(signed(fx.FFT_IN)); x_v = Signal(); x_sof = Signal()
        m.d.comb += [x_r.eq(0), x_i.eq(0), x_v.eq(0), x_sof.eq(0)]
        inflight = Signal(range(256))
        L = fft.latency
        tag = Signal(L)
        fstb = Signal(); fft_hold = Signal()                 # hold: no flush strobes between two real frames
        m.d.comb += fstb.eq(x_v | ((inflight != 0) & ~fft_hold))
        m.d.comb += [fft.i_in.eq(x_r), fft.q_in.eq(x_i), fft.stb_in.eq(fstb), fft.sof_in.eq(x_sof)]
        with m.If(fstb):
            m.d.sync += tag.eq(Cat(x_v, tag[:-1]))
        tag_out = Signal()
        tag_d = Signal()
        with m.If(fstb):
            m.d.sync += tag_d.eq(tag[L - 2])
        m.d.comb += tag_out.eq(tag_d)
        y_v = Signal(); y_bin = Signal(6); y_frame = Signal(); y_r = Signal(signed(HW)); y_i = Signal(signed(HW))
        obin = Signal(8)
        m.d.comb += [y_v.eq(fft.stb_out & tag_out), y_r.eq(fft.i_out), y_i.eq(fft.q_out), y_bin.eq(obin[:6]),
                     y_frame.eq(obin[6])]
        fft_reset = Signal()
        with m.If(fft_reset):
            m.d.sync += obin.eq(0)
        with m.Elif(y_v):
            m.d.sync += obin.eq(obin + 1)
        with m.If(x_v & ~y_v):
            m.d.sync += inflight.eq(inflight + 1)
        with m.Elif(~x_v & y_v):
            m.d.sync += inflight.eq(inflight - 1)
        fft_idle = Signal()
        m.d.comb += fft_idle.eq((inflight == 0) & ~x_v)

        # ================================================================ memories
        m.submodules.zram = zram = memory.Memory(shape=2 * ZW, depth=512, init=[])
        zw = zram.write_port(); zra = zram.read_port(); zrb = zram.read_port()
        m.submodules.xcram = xcram = memory.Memory(shape=XCW, depth=512, init=[])
        xw = xcram.write_port(); xra = xcram.read_port(); xrb = xcram.read_port()
        m.submodules.sdram = sdram = memory.Memory(shape=2 * ZW, depth=64, init=[])
        sw_ = sdram.write_port(); sr_ = sdram.read_port()
        m.submodules.dram = dram = memory.Memory(shape=2 * fx.FFT_IN, depth=64, init=[])
        dw = dram.write_port(); dr = dram.read_port()
        m.submodules.hram = hram = memory.Memory(shape=2 * HW, depth=64, init=[])
        hw_ = hram.write_port(); hr = hram.read_port()
        m.submodules.wram = wram = memory.Memory(shape=2 * WW, depth=64, init=[])
        ww = wram.write_port(); wr = wram.read_port()
        m.submodules.soft = softm = memory.Memory(shape=signed(8), depth=128, init=[])
        sow = softm.write_port(); sor = softm.read_port()
        m.submodules.psdu = psdum = memory.Memory(shape=8, depth=32, init=[])
        pw_ = psdum.write_port(); pr = psdum.read_port()
        for p in (zw, xw, sw_, dw, hw_, ww, sow, pw_):
            m.d.comb += p.en.eq(0)

        # ================================================================ frame context
        t = Signal(IDX); c64r = Signal(signed(C64W)); c64i = Signal(signed(C64W))
        busy = Signal(IDX); busy_ok = Signal()
        inc_c = Signal(32); inc = Signal(32); i1 = Signal(9); t1 = Signal(9); t_ltf = Signal(IDX)
        cfo20 = Signal(16); snr_q = Signal(8)
        s2 = Signal(52); d2 = Signal(52); hor = Signal(HW)
        eh = Signal(3); csi_exp = Signal(4); sw = Signal(4); ss = Signal(5)
        wmax = Signal(19); den = Signal(DEN_W); pwt = [Signal(19, name=f"pw{k}") for k in range(4)]
        msum = Signal(31); mean_log = Signal(16)
        nib = Signal(4); length = Signal(12); parity_ok = Signal(); sig_ok = Signal(); fmt = Signal(2)
        ht_mcs = Signal(7); ht_cbw = Signal(); ht_stbc = Signal(2); ht_sgi = Signal(); ht_crc = Signal()
        nsym = Signal(13); end = Signal(IDX); end2 = Signal(IDX)
        ph_t1 = Signal(32); sig_ph = Signal(32)
        clip_ltf = Signal(); clip_frame = Signal(); fcs_ok = Signal(); nbytes = Signal(16); decoded = Signal()
        ire = Signal(38); iim = Signal(38); rl = Signal(signed(8))
        sgn = [Signal(2, name=f"sgn{k}") for k in range(48)]     # sign of Re after L-SIG rotation: 01 +, 11 -, 00 0
        ovf_cnt = Signal(16); frames = Signal(16)
        m.d.comb += [self.ovf.eq(ovf_cnt), self.frames.eq(frames)]
        # record gate and rate limiter (fixed.gate_pass, fixed.Limiter); status record every 2^STAT_PERIOD_BITS
        gated = Signal(16); limited = Signal(16); cfo_gated = Signal(16)
        m.d.comb += [self.gated.eq(gated), self.limited.eq(limited), self.cfo_gated.eq(cfo_gated)]
        lim_win = Signal(IDX); lim_have = Signal(); lim_cnt = Signal(8)
        st_prev = Signal(); st_pend = Signal(); st_k = Signal(range(len(fx.STAT_NAMES)))
        st_bit = self.yn[fx.STAT_PERIOD_BITS]
        m.d.sync += st_prev.eq(st_bit)
        with m.If(st_bit != st_prev):
            m.d.sync += st_pend.eq(1)

        # ================================================================ log2 unit (3 clocks): log2_fix of lg_in
        lg_in = Signal(LOGW); lg_go = Signal(); lg_out = Signal(17)
        lg_e = Signal(range(LOGW + 1)); lg_v = Signal(LOGW); lg_s1 = Signal(); lg_top = Signal(7); lg_s2 = Signal()
        lg_e2 = Signal(range(LOGW + 1)); lg_zero = Signal(); lg_zero2 = Signal()
        bl_lg = bitlen(m, lg_in, LOGW, "bl_lg")
        m.d.sync += [lg_s1.eq(lg_go), lg_s2.eq(lg_s1)]
        with m.If(lg_go):
            m.d.sync += [lg_e.eq(bl_lg - 1), lg_v.eq(lg_in), lg_zero.eq(bl_lg == 0)]
        with m.If(lg_s1):
            m.d.sync += [lg_top.eq((Cat(C(0, 7), lg_v) >> lg_e)[:7]), lg_e2.eq(lg_e), lg_zero2.eq(lg_zero)]
        lg_tab = Array(C(v, 11) for v in fx.LOG2_TAB)
        with m.If(lg_s2):
            m.d.sync += lg_out.eq(Mux(lg_zero2, 0, (lg_e2 << 10) + lg_tab[lg_top]))

        # ================================================================ divider: q = trunc(dv_n / dv_d), sat32
        dv_go = Signal(); dv_n = Signal(signed(NUM_W)); dv_d = Signal(DEN_W); dv_q = Signal(signed(32))
        dv_busy = Signal(); dv_rem = Signal(NUM_W); dv_acc = Signal(31); dv_bit = Signal(range(32)); dv_neg = Signal()
        dv_den = Signal(DEN_W)
        with m.FSM(name="div"):
            with m.State("IDLE"):
                with m.If(dv_go):
                    mag = Mux(dv_n < 0, -dv_n, dv_n)
                    m.d.sync += [dv_rem.eq(mag), dv_neg.eq(dv_n < 0), dv_den.eq(dv_d), dv_busy.eq(1),
                                 dv_acc.eq(0), dv_bit.eq(30)]
                    m.next = "CHK"
            with m.State("CHK"):
                with m.If(dv_den == 0):
                    m.d.sync += [dv_q.eq(0), dv_busy.eq(0)]
                    m.next = "IDLE"
                with m.Elif(dv_rem >= (dv_den << 31)):
                    m.d.sync += [dv_q.eq(Mux(dv_neg, -(1 << 31), (1 << 31) - 1)), dv_busy.eq(0)]
                    m.next = "IDLE"
                with m.Else():
                    m.next = "RUN"
            with m.State("RUN"):
                dd = (dv_den << dv_bit)
                with m.If(dv_rem >= dd):
                    m.d.sync += [dv_rem.eq(dv_rem - dd), dv_acc.eq(dv_acc | (1 << dv_bit))]
                m.d.sync += dv_bit.eq(dv_bit - 1)
                with m.If(dv_bit == 0):
                    m.next = "SIGN"
            with m.State("SIGN"):
                m.d.sync += [dv_q.eq(Mux(dv_neg, -dv_acc, dv_acc)), dv_busy.eq(0)]
                m.next = "IDLE"

        # ================================================================ rail scanner: any rail bit in [rs_a, rs_b)
        rs_go = Signal(); rs_a = Signal(IDX); rs_b = Signal(IDX); rs_hit = Signal(); rs_busy = Signal()
        rs_w = Signal(IDX - 5); rs_wl = Signal(IDX - 5); rs_rv = Signal(); rs_cw = Signal(IDX - 5); rs_ovf = Signal()
        m.d.sync += rs_rv.eq(0)
        with m.FSM(name="rail"):
            with m.State("IDLE"):
                with m.If(rs_go):
                    m.d.sync += [rs_busy.eq(1), rs_hit.eq(0), rs_w.eq(rs_a[5:]), rs_wl.eq((rs_b - 1)[5:]),
                                 rs_ovf.eq(0)]
                    m.next = "WAIT"
            with m.State("WAIT"):
                # the word holding rs_b - 1 is complete once rn has passed its end
                need = Cat(C(0, 5), rs_wl + 1)
                with m.If((self.rn - need)[:IDX].as_signed() >= 0):
                    with m.If((self.rn - rs_a)[:IDX].as_signed() > (1 << (RAIL_WBITS + 5)) - 64):
                        m.d.sync += rs_ovf.eq(1)
                    m.next = "RUN"
            with m.State("RUN"):
                m.d.comb += self.rr_raddr.eq(rs_w[:RAIL_WBITS])
                m.d.sync += [rs_rv.eq(1), rs_cw.eq(rs_w), rs_w.eq(rs_w + 1)]
                with m.If(rs_w == rs_wl):
                    m.next = "LAST"
            with m.State("LAST"):
                m.next = "DONE"
            with m.State("DONE"):
                m.d.sync += rs_busy.eq(0)
                m.next = "IDLE"
        with m.If(rs_rv):
            lo = Signal(5); nhi = Signal(5)                 # first bit, 31 - last bit
            m.d.comb += [lo.eq(Mux(rs_cw == rs_a[5:], rs_a[:5], 0)),
                         nhi.eq(Mux(rs_cw == rs_wl, 31 - (rs_b - 1)[:5], 0))]
            mask = Signal(32)
            m.d.comb += mask.eq((C(0xFFFFFFFF, 32) << lo)[:32] & (C(0xFFFFFFFF, 32) >> nhi)[:32])
            with m.If((self.rr_rdata & mask).any()):
                m.d.sync += rs_hit.eq(1)

        # ================================================================ soft banks, feeder, bit sink
        bank_full = Signal(2); wbank = Signal()                  # symbol writes bank wbank
        rate34 = Signal()
        fd_bank = Signal(); fd_k = Signal(6); fd_a = Signal(signed(8)); fd_b = Signal(signed(8))
        fd_active = Signal()
        clr_full = Signal(2); set_full = Signal(2)
        m.d.sync += bank_full.eq((bank_full & ~clr_full) | set_full)
        m.d.comb += [clr_full.eq(0), set_full.eq(0), vit.valid.eq(0), vit.a.eq(fd_a), vit.b.eq(fd_b)]
        # depuncturing: 1/2 -> pairs (s[2k], s[2k+1]); 3/4 -> per 4 kept values (s0, s1), (s2, 0), (0, s3)
        fd_step = Signal(2)
        with m.FSM(name="feed"):
            with m.State("IDLE"):
                with m.If(bank_full.bit_select(fd_bank, 1)):
                    m.d.sync += [fd_k.eq(0), fd_step.eq(0), fd_active.eq(1)]
                    m.next = "RA"
                with m.Else():
                    m.d.sync += fd_active.eq(0)
            with m.State("RA"):
                m.d.comb += sor.addr.eq(Cat(fd_k, fd_bank))
                m.next = "RB"
            with m.State("RB"):
                with m.If(~rate34):
                    m.d.sync += fd_a.eq(sor.data)
                    m.d.comb += sor.addr.eq(Cat((fd_k + 1)[:6], fd_bank))
                    m.next = "PB"
                with m.Else():
                    with m.Switch(fd_step):
                        with m.Case(0):
                            m.d.sync += fd_a.eq(sor.data)
                            m.d.comb += sor.addr.eq(Cat((fd_k + 1)[:6], fd_bank))
                            m.next = "PB"
                        with m.Case(1):
                            m.d.sync += [fd_a.eq(sor.data), fd_b.eq(0)]
                            m.next = "PUSH"
                        with m.Case(2):
                            m.d.sync += [fd_a.eq(0), fd_b.eq(sor.data)]
                            m.next = "PUSH"
            with m.State("PB"):
                m.d.sync += fd_b.eq(sor.data)
                m.next = "PUSH"
            with m.State("PUSH"):
                m.d.comb += vit.valid.eq(1)
                with m.If(vit.ready):
                    adv = Mux(~rate34, 2, Mux(fd_step == 0, 2, 1))
                    nk = fd_k + adv
                    m.d.sync += fd_k.eq(nk)
                    with m.If(rate34):
                        m.d.sync += fd_step.eq(Mux(fd_step == 2, 0, fd_step + 1))
                    with m.If(nk >= 48):
                        m.d.comb += clr_full.eq(Mux(fd_bank, 2, 1))
                        m.d.sync += fd_bank.eq(~fd_bank)
                        m.next = "IDLE"
                    with m.Else():
                        m.next = "RA"

        # bit sink
        BS_SIG, BS_HT, BS_DATA = 0, 1, 2
        bs_mode = Signal(2); bs_reg = Signal(48); bs_i = Signal(17); bs_s = Signal(7); bs_crc = Signal(32)
        bs_byte = Signal(8); bs_len = Signal(12)
        m.d.comb += pw_.en.eq(0)
        with m.If(vit.start):
            m.d.sync += [bs_i.eq(0), bs_crc.eq(0xFFFFFFFF), bs_byte.eq(0)]
        with m.Elif(vit.bit_stb):
            b = vit.bit
            m.d.sync += [bs_reg.eq(Cat(bs_reg[1:], b)), bs_i.eq(bs_i + 1)]
            with m.If(bs_mode == BS_DATA):
                with m.If(bs_i < 7):
                    m.d.sync += bs_s.eq(Cat(bs_s[1:], b))          # bs_s[6] newest
                with m.Else():
                    s_new = bs_s[3] ^ bs_s[0]                       # s[i-4] ^ s[i-7]
                    m.d.sync += bs_s.eq(Cat(bs_s[1:], s_new))
                    d = b ^ s_new
                    pi = bs_i - 16
                    with m.If((bs_i >= 16) & (pi < (bs_len << 3))):
                        m.d.sync += bs_crc.eq(Mux(bs_crc[0] ^ d, (bs_crc >> 1) ^ 0xEDB88320, bs_crc >> 1))
                        nb_ = Signal(8)
                        m.d.comb += nb_.eq(bs_byte | (d << pi[:3]))
                        m.d.sync += bs_byte.eq(Mux(pi[:3] == 7, 0, nb_))
                        with m.If((pi[:3] == 7) & (pi[3:] < 24)):
                            m.d.comb += [pw_.addr.eq(pi[3:8]), pw_.data.eq(nb_), pw_.en.eq(1)]

        with m.If(vit.valid & vit.ready):
            dbg(DBG_VIT, Cat(fd_b, fd_a, fd_k, fd_bank))
        with m.If(vit.bit_stb):
            dbg(DBG_BIT, vit.bit)

        # ================================================================ symbol engine (FFT -> W -> phase -> rotate)
        sym_go = Signal(); sym_busy = Signal()
        sym_off = Signal(17); sym_ph = Signal(32); sym_pol = Signal(); sym_slope = Signal(); sym_imag = Signal()
        sym_fmt = Signal(); sym_sgn = Signal(); sym_bank = Signal(); sym_fix = Signal(32)
        ph = Signal(32); slope = Signal(signed(32))
        sr_acc = Signal(signed(32)); si_acc = Signal(signed(32))
        wpr = [Signal(signed(WW), name=f"wpr{k}") for k in range(4)]
        wpi = [Signal(signed(WW), name=f"wpi{k}") for k in range(4)]
        num = Signal(signed(NUM_W))
        # W pipeline from the FFT: stage a (y delayed, HRAM read), b (h18 shift), c (products), d (shift, sat, write)
        a_v = Signal(); a_u = Signal(6); a_r = Signal(signed(HW)); a_i = Signal(signed(HW))
        b_v = Signal(); b_u = Signal(6); b_r = Signal(signed(HW)); b_i = Signal(signed(HW))
        b_hr = Signal(signed(18)); b_hi = Signal(signed(18))
        c_v = Signal(); c_u = Signal(6); p1 = Signal(signed(42)); p2 = Signal(signed(42)); p3 = Signal(signed(42))
        p4 = Signal(signed(42))
        w_mode = Signal()                                   # 1 while a symbol's FFT output is due
        uidx_of_bin = Array(C(BIN_UIDX.get(b, 63), 6) for b in range(64))
        used_bin = Array(C(int(b in BIN_UIDX), 1) for b in range(64))
        m.d.sync += [a_v.eq(0), b_v.eq(0), c_v.eq(0)]
        with m.If(w_mode & y_v):
            m.d.sync += [a_v.eq(used_bin[y_bin]), a_u.eq(uidx_of_bin[y_bin]), a_r.eq(y_r), a_i.eq(y_i)]
        with m.If(w_mode & y_v):
            m.d.comb += hr.addr.eq(uidx_of_bin[y_bin])          # read with the a stage, data with the b stage
        with m.If(a_v):
            m.d.sync += [b_v.eq(1), b_u.eq(a_u), b_r.eq(a_r), b_i.eq(a_i),
                         b_hr.eq(hr.data[0:HW].as_signed() >> eh), b_hi.eq(hr.data[HW:2 * HW].as_signed() >> eh)]
        with m.If(b_v):
            m.d.sync += [c_v.eq(1), c_u.eq(b_u), p1.eq(b_r * b_hr), p2.eq(b_i * b_hi), p3.eq(b_i * b_hr),
                         p4.eq(b_r * b_hi)]
        wsr = Signal(signed(44)); wsi = Signal(signed(44))
        m.d.comb += [wsr.eq((p1 + p2) >> sw), wsi.eq((p3 - p4) >> sw)]
        wcr = Signal(signed(WW)); wci = Signal(signed(WW))
        m.d.comb += [wcr.eq(Mux(wsr > fx.WN_SAT, fx.WN_SAT, Mux(wsr < -fx.WN_SAT, -fx.WN_SAT, wsr))),
                     wci.eq(Mux(wsi > fx.WN_SAT, fx.WN_SAT, Mux(wsi < -fx.WN_SAT, -fx.WN_SAT, wsi)))]
        w_cnt = Signal(7)
        with m.If(c_v):
            m.d.comb += [ww.addr.eq(c_u), ww.data.eq(Cat(wcr, wci)), ww.en.eq(1)]
            m.d.sync += w_cnt.eq(w_cnt + 1)
            for p in range(4):
                with m.If(c_u == PIDX[p]):
                    pv = PILOT_VAL[p]
                    vr = Mux(sym_pol, -wcr, wcr) if pv > 0 else Mux(sym_pol, wcr, -wcr)
                    vi = Mux(sym_pol, -wci, wci) if pv > 0 else Mux(sym_pol, wci, -wci)
                    m.d.sync += [wpr[p].eq(vr), wpi[p].eq(vi), sr_acc.eq(sr_acc + vr), si_acc.eq(si_acc + vi)]

        # rotation stage feeding: phase accumulator over DATA_K, WRAM reads
        rot_n = Signal(6); rot_rv = Signal(); rot_nd = Signal(6); phi = Signal(32); rot_out = Signal(6)
        dk_step = Array(C(DATA_K[n + 1] - DATA_K[n] if n < 47 else 1, 2) for n in range(48))
        didx = Array(C(d, 6) for d in DIDX)
        inv48 = Array(C(v, 6) for v in INV48)
        m.d.sync += rot_rv.eq(0)
        # pilot slope pipeline
        sp_v = Signal(3); sp_p = Signal(2); sp_rp = Signal(signed(32)); sp_prod = Signal(signed(52))
        sp_k = Array(C(abs(k), 5) for k in PILOT_K); sp_kneg = Array(C(int(k < 0), 1) for k in PILOT_K)
        sp_pw = Array(pwt)
        sp_p1 = Signal(2); sp_p2 = Signal(2)
        ph_got = Signal(); ap_cnt = Signal(3)

        # rotation outputs (CORDIC tag 1xxxxxx = rotation of data n; 0xxxxxx otherwise)
        ro_v = Signal(); ro_n = Signal(6); ro_x = Signal(signed(34)); ro_y = Signal(signed(34))
        m.d.comb += [ro_v.eq(cor.stb & cor.tag[6]), ro_n.eq(cor.tag[:6]), ro_x.eq(cor.x), ro_y.eq(cor.y)]
        ro_cnt = Signal(7)
        with m.If(ro_v):
            m.d.sync += ro_cnt.eq(ro_cnt + 1)
            with m.If(~sym_fmt):
                v = Mux(sym_imag, -ro_y, -ro_x)
                vs = v >> ss
                soft = Mux(vs > 127, 127, Mux(vs < -128, -128, vs))
                m.d.comb += [sow.addr.eq(Cat(inv48[ro_n], sym_bank)), sow.data.eq(soft), sow.en.eq(1)]
                dbg(DBG_SOFT, Cat(ro_n, C(0, 2), soft[:8], sym_bank))
                with m.If(sym_sgn):
                    code = Mux(ro_x > 0, 1, Mux(ro_x < 0, 3, 0))
                    with m.Switch(ro_n):
                        for n in range(48):
                            with m.Case(n):
                                m.d.sync += sgn[n].eq(code)
            with m.Else():
                xs = ro_x >> 14; ys = ro_y >> 14
                m.d.sync += [ire.eq(ire + xs * xs), iim.eq(iim + ys * ys)]
                sg = Array(sgn)[ro_n]
                sx_ = Mux(ro_x > 0, 1, Mux(ro_x < 0, -1, 0))
                ss_ = Mux(sg == 1, 1, Mux(sg == 3, -1, 0))
                m.d.sync += rl.eq(rl + sx_ * ss_)

        with m.FSM(name="sym"):
            with m.State("IDLE"):
                with m.If(sym_go):
                    m.d.sync += [sym_busy.eq(1), f_base.eq(t), f_off.eq(sym_off), f_cnt.eq(64), f_inc.eq(inc),
                                 f_ph0.eq(sym_ph), sr_acc.eq(0), si_acc.eq(0), w_cnt.eq(0), ro_cnt.eq(0),
                                 num.eq(0), ph_got.eq(0), ap_cnt.eq(0)]
                    m.d.comb += fft_reset.eq(1)
                    m.next = "FETCH0"
            with m.State("FETCH0"):
                m.d.comb += f_go.eq(1)
                m.d.sync += w_mode.eq(1)
                m.next = "FETCH"
            with m.State("FETCH"):
                with m.If(zstb):
                    m.d.comb += [x_r.eq(zr), x_i.eq(zi), x_v.eq(1), x_sof.eq(zk == 0)]
                with m.If(w_cnt == 52):
                    m.d.sync += w_mode.eq(0)
                    with m.If(sym_fmt):
                        m.d.sync += [ph.eq(sym_fix), slope.eq(0)]
                        m.next = "ROT0"
                    with m.Else():
                        m.next = "PH"
            with m.State("PH"):
                # pilot phase, then the four pilot angles for the slope
                m.d.comb += [cor.x_in.eq(sr_acc), cor.y_in.eq(si_acc), cor.z_in.eq(0), cor.rotate.eq(0),
                             cor.stb_in.eq(1), cor.tag_in.eq(0x10)]
                m.d.sync += sp_p.eq(0)
                with m.If(sym_slope):
                    m.next = "AP"
                with m.Else():
                    m.next = "PHW"
            with m.State("AP"):
                pa = Array(wpr)[sp_p]; pb = Array(wpi)[sp_p]
                m.d.comb += [cor.x_in.eq(pa), cor.y_in.eq(pb), cor.z_in.eq(0), cor.rotate.eq(0), cor.stb_in.eq(1),
                             cor.tag_in.eq(0x20 | sp_p)]
                m.d.sync += sp_p.eq(sp_p + 1)
                with m.If(sp_p == 3):
                    m.next = "PHW"
            with m.State("PHW"):
                with m.If(ph_got & (~sym_slope | (ap_cnt == 4)) & (sp_v == 0)):
                    with m.If(sym_slope):
                        m.d.comb += [dv_go.eq(1)]
                        m.next = "DIV"
                    with m.Else():
                        m.d.sync += slope.eq(0)
                        m.next = "ROT0"
            with m.State("DIV"):
                m.next = "DIVW"
            with m.State("DIVW"):
                with m.If(~dv_busy):
                    m.d.sync += slope.eq(dv_q)
                    m.next = "ROT0"
            with m.State("ROT0"):
                dbg(DBG_SLOPE, slope)
                # phi for DATA_K[0] = -26: ph - 26 slope
                m.d.sync += [phi.eq(ph - ((slope << 4) + (slope << 3) + (slope << 1))), rot_n.eq(0)]
                m.next = "ROT"
            with m.State("ROT"):
                m.d.comb += wr.addr.eq(didx[rot_n])
                m.d.sync += [rot_rv.eq(1), rot_nd.eq(rot_n), rot_n.eq(rot_n + 1)]
                with m.If(rot_n == 47):
                    m.next = "ROTW"
            with m.State("ROTW"):
                with m.If(ro_cnt == 48):
                    with m.If(~sym_fmt):
                        m.d.comb += set_full.eq(Mux(sym_bank, 2, 1))
                    m.d.sync += sym_busy.eq(0)
                    m.next = "IDLE"
        # issue rotations (one clock after the WRAM read)
        with m.If(rot_rv):
            m.d.comb += [cor.x_in.eq(wr.data[0:WW].as_signed()), cor.y_in.eq(wr.data[WW:2 * WW].as_signed()),
                         cor.z_in.eq(-phi), cor.rotate.eq(1), cor.stb_in.eq(1), cor.tag_in.eq(0x40 | rot_nd)]
            m.d.sync += phi.eq(phi + Mux(dk_step[rot_nd] == 2, slope << 1, slope))
        # phase / pilot-angle outputs
        with m.If(cor.stb & (cor.tag == 0x10)):
            m.d.sync += [ph.eq(cor.z), ph_got.eq(1)]
            dbg(DBG_PH, cor.z)
        with m.If(cor.stb & (cor.tag[4:7] == 2)):
            m.d.sync += [sp_rp.eq(cor.z - ph), sp_p1.eq(cor.tag[:2])]
        m.d.sync += sp_v.eq(Cat(cor.stb & (cor.tag[4:7] == 2), sp_v[:2]))
        with m.If(sp_v[0]):
            m.d.sync += [sp_prod.eq(sp_pw[sp_p1] * sp_rp), sp_p2.eq(sp_p1)]
        with m.If(sp_v[1]):
            kk = sp_k[sp_p2]
            t21 = (sp_prod << 4) + (sp_prod << 2) + sp_prod
            t7 = (sp_prod << 3) - sp_prod
            kp = Mux(kk == 21, t21, t7)
            m.d.sync += [num.eq(Mux(sp_kneg[sp_p2], num - kp, num + kp)), ap_cnt.eq(ap_cnt + 1)]
        m.d.comb += [dv_n.eq(num), dv_d.eq(den)]

        # ================================================================ correlator and fine CFO
        LTF_R = Array(C(int(v), 16) for v in fx.LTF_RE)
        LTF_I = Array(C(int(v), 16) for v in fx.LTF_IM)
        cg = Signal(6); cm = Signal(7); c_run = Signal()
        k1v = Signal(); k1m = Signal(7); k1last = Signal(); k1first = Signal(); k1addr_ok = Signal()
        k2v = Signal(); k2last = Signal(); k2first = Signal()
        cz_r = Signal(signed(16)); cz_i = Signal(signed(16))
        cd_r = [Signal(signed(16), name=f"cdr{l}") for l in range(8)]
        cd_i = [Signal(signed(16), name=f"cdi{l}") for l in range(8)]
        lp = [[Signal(signed(33), name=f"lp{l}_{k}") for k in range(4)] for l in range(8)]
        la_r = [Signal(signed(FINE_W + 1), name=f"lar{l}") for l in range(8)]
        la_i = [Signal(signed(FINE_W + 1), name=f"lai{l}") for l in range(8)]
        k3v = Signal(); k3last = Signal(); k3first = Signal()
        hold_r = [Signal(signed(FINE_W + 1), name=f"hr{l}") for l in range(8)]
        hold_i = [Signal(signed(FINE_W + 1), name=f"hi{l}") for l in range(8)]
        drain = Signal(4); drain_g = Signal(6)
        fine_mode = Signal()
        fcoef_r = Signal(signed(16)); fcoef_i = Signal(signed(16))
        # stage k1: address issued (ZRAM a: 8g + m; ZRAM b for fine CFO)
        m.d.sync += [k1v.eq(0), k2v.eq(0), k3v.eq(0)]
        # stage k2: data
        with m.If(k1v):
            m.d.sync += [k2v.eq(1), k2last.eq(k1last), k2first.eq(k1first),
                         cz_r.eq(Mux(k1addr_ok, zra.data[0:16].as_signed(), 0)),
                         cz_i.eq(Mux(k1addr_ok, zra.data[16:32].as_signed(), 0))]
            with m.If(~fine_mode):
                m.d.sync += [cd_r[0].eq(Mux(k1m < 64, LTF_R[k1m[:6]].as_signed(), 0)),
                             cd_i[0].eq(Mux(k1m < 64, LTF_I[k1m[:6]].as_signed(), 0))]
                m.d.sync += [cd_r[l].eq(cd_r[l - 1]) for l in range(1, 8)]
                m.d.sync += [cd_i[l].eq(cd_i[l - 1]) for l in range(1, 8)]
            with m.Else():
                # a conj(b): coefficient = conj(b)
                m.d.sync += [cd_r[0].eq(zrb.data[0:16].as_signed()), cd_i[0].eq(-zrb.data[16:32].as_signed())]
        # stage k3: products (lane l: z c_l)
        with m.If(k2v):
            m.d.sync += [k3v.eq(1), k3last.eq(k2last), k3first.eq(k2first)]
            for l in range(8):
                m.d.sync += [lp[l][0].eq(cz_r * cd_r[l]), lp[l][1].eq(cz_i * cd_i[l]),
                             lp[l][2].eq(cz_r * cd_i[l]), lp[l][3].eq(cz_i * cd_r[l])]
        # stage k4: accumulate
        acc_done = Signal()
        m.d.sync += acc_done.eq(0)
        with m.If(k3v):
            for l in range(8):
                ar = lp[l][0] - lp[l][1]; ai = lp[l][2] + lp[l][3]
                m.d.sync += [la_r[l].eq(Mux(k3first, ar, la_r[l] + ar)), la_i[l].eq(Mux(k3first, ai, la_i[l] + ai))]
            with m.If(k3last):
                m.d.sync += acc_done.eq(1)
        # drain the eight lanes into the CORDIC (magnitude), tag = lane, xc address = 8 drain_g + lane
        xc_cnt = Signal(10)
        with m.If(acc_done & ~fine_mode):
            m.d.sync += [hold_r[l].eq(la_r[l]) for l in range(8)] + [hold_i[l].eq(la_i[l]) for l in range(8)]
            m.d.sync += [drain.eq(8), drain_g.eq(cg - 1)]
        with m.If(drain != 0):
            ln = 8 - drain
            hrv = Array(hold_r)[ln[:3]]; hiv = Array(hold_i)[ln[:3]]
            m.d.comb += [cor.x_in.eq(hrv >> fx.XC_SHIFT), cor.y_in.eq(hiv >> fx.XC_SHIFT), cor.z_in.eq(0),
                         cor.rotate.eq(0), cor.stb_in.eq(1), cor.tag_in.eq(Cat(ln[:3], C(0, 1), C(0, 3)))]
            m.d.sync += drain.eq(drain - 1)
        # the group of the drained batch (CORDIC latency < group length: one batch in flight at a time)
        xcg_cur = Signal(6)
        xc_addr = Signal(10)
        m.d.comb += xc_addr.eq(Cat(cor.tag[:3], xcg_cur))
        with m.If(cor.stb & (cor.tag[3:7] == 0) & c_run):
            m.d.comb += [xw.addr.eq(xc_addr), xw.data.eq(cor.x), xw.en.eq(xc_addr < fx.XC_POS)]
            m.d.sync += xc_cnt.eq(xc_cnt + 1)
        with m.If(drain == 8):
            m.d.sync += xcg_cur.eq(drain_g)

        # ================================================================ normaliser (to the CORDIC input range)
        nr_re = Signal(signed(NRM_W)); nr_im = Signal(signed(NRM_W)); nr_s = Signal(range(NRM_W + 1))
        nr_x = Signal(signed(31)); nr_y = Signal(signed(31))
        nre_u = Signal(NRM_W); nim_u = Signal(NRM_W)
        m.d.comb += [nre_u.eq(nr_re ^ nr_re[NRM_W - 1].replicate(NRM_W)), nim_u.eq(nr_im ^ nr_im[NRM_W - 1].replicate(NRM_W))]
        bl_n = bitlen(m, nre_u | nim_u, NRM_W, "bl_n")

        # ================================================================ main FSM
        tw = Signal(IDX)                         # scratch
        corr_cnt = Signal(10); am_i = Signal(9); am_best = Signal(XCW + 1); am_rv = Signal(); am_id = Signal(9)
        fine_n = Signal(8); fine_g = Signal(6); fine_cnt = Signal(8)
        fr_acc = Signal(signed(FINE_W)); fi_acc = Signal(signed(FINE_W))
        mul_k = Signal(4); mul_acc = Signal(32)
        lt_k = Signal(8); lt_rv = Signal(); lt_zr = Signal(signed(16)); lt_zi = Signal(signed(16)); lt_kd = Signal(8)
        d_k = Signal(7); d_rv = Signal()
        s_cnt = Signal(7); wp_u = Signal(7); wp_rv = Signal(); wp_ud = Signal(6)
        wp_hr = Signal(signed(18)); wp_hi = Signal(signed(18)); wp_v2 = Signal(); wp_u2 = Signal(6)
        wp_w = Signal(19); wp_v3 = Signal(); wp_u3 = Signal(6)
        mag_cnt = Signal(7)
        sym_n = Signal(13); pol_i = Signal(7); sym_ret = Signal(3)
        rec_k = Signal(7); rec_rv = Signal(); rec_kd = Signal(7)
        ndbps = Signal(8)
        snr_a = Signal(17)
        m.d.comb += [self.cand_ready.eq(0), vit.start.eq(0), vit.finish.eq(0), vit.terminated.eq(0),
                     lg_go.eq(0), rs_go.eq(0), sym_go.eq(0)]
        m.submodules.out = outf = fifo.SyncFIFOBuffered(width=32, depth=128)
        m.d.comb += [self.word.eq(outf.r_data), self.valid.eq(outf.r_rdy), outf.r_en.eq(self.ready),
                     outf.w_en.eq(0)]

        def word(kind, payload):
            return Cat(payload[:24], C(kind, 2), C(self.source, 6))

        def emit(kind, payload):
            m.d.comb += [outf.w_data.eq(word(kind, payload)), outf.w_en.eq(1)]

        pol_tab = Array(C(int(p < 0), 1) for p in POL)

        with m.FSM(name="proc"):
            # ---------------------------------------------------------------- candidate
            with m.State("IDLE"):
                with m.If(st_pend):
                    with m.If(outf.level <= 128 - len(fx.STAT_NAMES)):
                        m.d.sync += [st_pend.eq(0), st_k.eq(0)]
                        m.next = "STAT"
                with m.Elif(self.cand_valid):
                    m.d.comb += self.cand_ready.eq(1)
                    m.d.sync += [t.eq(self.cand[:IDX]), c64r.eq(self.cand[IDX:IDX + C64W].as_signed()),
                                 c64i.eq(self.cand[IDX + C64W:].as_signed()), ovf_frame.eq(0)]
                    m.next = "CHK"
            with m.State("CHK"):
                dbg(DBG_T, t)
                with m.If(busy_ok & ((t - busy)[:IDX].as_signed() < 0)):
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += [nr_re.eq(c64r), nr_im.eq(c64i)]
                    m.next = "CN1"
            # ---------------------------------------------------------------- coarse CFO
            with m.State("CN1"):
                m.d.sync += nr_s.eq(Mux(bl_n > 29, bl_n - 29, 0))
                m.next = "CN2"
            with m.State("CN2"):
                m.d.sync += [nr_x.eq(nr_re >> nr_s), nr_y.eq(nr_im >> nr_s)]
                m.next = "CN3"
            with m.State("CN3"):
                m.d.comb += [cor.x_in.eq(nr_x), cor.y_in.eq(nr_y), cor.z_in.eq(0), cor.rotate.eq(0),
                             cor.stb_in.eq(1), cor.tag_in.eq(0x30)]
                m.next = "CN4"
            with m.State("CN4"):
                with m.If(cor.stb & (cor.tag == 0x30)):
                    m.d.sync += inc_c.eq(Cat(cor.z[4:32], cor.z[31].replicate(4)))
                    m.next = "ZF0"
            # ---------------------------------------------------------------- 400 samples into ZRAM
            with m.State("ZF0"):
                dbg(DBG_INC_C, inc_c.as_signed())
                m.d.sync += [f_base.eq(t), f_off.eq(0), f_cnt.eq(400), f_inc.eq(inc_c), f_ph0.eq(0)]
                m.next = "ZF1"
            with m.State("ZF1"):
                m.d.comb += f_go.eq(1)
                m.next = "ZF2"
            with m.State("ZF2"):
                with m.If(zstb):
                    m.d.comb += [zw.addr.eq(zk), zw.data.eq(Cat(zr, zi)), zw.en.eq(1)]
                with m.If(f_done):
                    m.d.sync += [cg.eq(0), cm.eq(0), xc_cnt.eq(0), c_run.eq(1), fine_mode.eq(0)]
                    m.d.sync += [cd_r[l].eq(0) for l in range(8)] + [cd_i[l].eq(0) for l in range(8)]
                    m.next = "CORR"
            # ---------------------------------------------------------------- correlator
            with m.State("CORR"):
                addr = Cat(cm, C(0, 3)) + (cg << 3)
                m.d.comb += zra.addr.eq(addr)
                m.d.sync += [k1v.eq(1), k1m.eq(cm), k1last.eq(cm == 70), k1first.eq(cm == 0),
                             k1addr_ok.eq(addr < 400), cm.eq(Mux(cm == 70, 0, cm + 1))]
                with m.If(cm == 70):
                    m.d.sync += cg.eq(cg + 1)
                    with m.If(cg == 42):
                        m.next = "CORRW"
            with m.State("CORRW"):
                with m.If(xc_cnt == 43 * 8):
                    m.d.sync += [c_run.eq(0), am_i.eq(0), am_best.eq(0), am_id.eq(0)]
                    m.next = "AM"
            # ---------------------------------------------------------------- argmax of xc[i] + xc[i + 64]
            with m.State("AM"):
                m.d.comb += [xra.addr.eq(am_i), xrb.addr.eq(am_i + 64)]
                m.d.sync += [am_rv.eq(1), am_i.eq(am_i + 1), am_id.eq(am_i)]
                with m.If(am_i == fx.XC_POS - 64 - 1):
                    m.next = "AMW"
            with m.State("AMW"):
                m.d.sync += am_rv.eq(0)
                m.next = "AMD"
            with m.State("AMD"):
                dbg(DBG_I1, i1)
                with m.If(i1 < fx.BACKOFF):
                    dbg(DBG_NOREC, 1)
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += [t1.eq(i1 - fx.BACKOFF), fine_g.eq(Mux(i1 < 32, i1, 32)), fine_n.eq(0),
                                 fine_mode.eq(1), fine_cnt.eq(0)]
                    m.next = "FINE"
            # ---------------------------------------------------------------- fine CFO
            with m.State("FINE"):
                aa = (i1 - fine_g + fine_n)[:9]
                m.d.comb += [zra.addr.eq(aa), zrb.addr.eq(aa + 64)]
                m.d.sync += [k1v.eq(1), k1m.eq(0), k1first.eq(fine_n == 0), k1addr_ok.eq(1),
                             k1last.eq(fine_n == fine_g + 63), fine_n.eq(fine_n + 1)]
                with m.If(fine_n == fine_g + 63):
                    m.next = "FINEW"
            with m.State("FINEW"):
                with m.If(acc_done):
                    m.d.sync += [nr_re.eq(la_r[0]), nr_im.eq(la_i[0])]
                    m.next = "FN1"
            with m.State("FN1"):
                m.d.sync += nr_s.eq(Mux(bl_n > 29, bl_n - 29, 0))
                m.next = "FN2"
            with m.State("FN2"):
                m.d.sync += [nr_x.eq(nr_re >> nr_s), nr_y.eq(nr_im >> nr_s)]
                m.next = "FN3"
            with m.State("FN3"):
                m.d.comb += [cor.x_in.eq(nr_x), cor.y_in.eq(nr_y), cor.z_in.eq(0), cor.rotate.eq(0),
                             cor.stb_in.eq(1), cor.tag_in.eq(0x31)]
                m.next = "FN4"
            with m.State("FN4"):
                with m.If(cor.stb & (cor.tag == 0x31)):
                    m.d.sync += inc.eq(inc_c + Cat(cor.z[6:32], cor.z[31].replicate(6)))
                    m.next = "CFO20"
            with m.State("CFO20"):
                # cfo20 = sat16(-((s32(inc) * 10^6 + 2^31) >> 32))
                dbg(DBG_INC, inc.as_signed())
                prod = Signal(signed(54))
                m.d.comb += prod.eq(inc.as_signed() * 1_000_000)
                cf = Signal(signed(22))
                m.d.comb += cf.eq(-((prod + (1 << 31)) >> 32))
                m.d.sync += [cfo20.eq(Mux(cf > 32767, 32767, Mux(cf < -32768, -32768, cf))),
                             t_ltf.eq(t + t1), mul_k.eq(0), mul_acc.eq(0)]
                m.next = "MUL"
            with m.State("MUL"):
                # ph_t1 = t1 inc (mod 2^32), shift-add over the 9 bits of t1
                with m.If(t1.bit_select(mul_k, 1)):
                    m.d.sync += mul_acc.eq(mul_acc + (inc << mul_k)[:32])
                m.d.sync += mul_k.eq(mul_k + 1)
                with m.If(mul_k == 8):
                    m.next = "MULD"
            with m.State("MULD"):
                m.d.sync += [ph_t1.eq(mul_acc), f_base.eq(t), f_off.eq(t1), f_cnt.eq(128), f_inc.eq(inc),
                             f_ph0.eq(mul_acc), s2.eq(0), d2.eq(0), hor.eq(0), d_k.eq(0)]
                m.d.comb += fft_reset.eq(1)
                m.next = "LT0"
            # ---------------------------------------------------------------- LTF: S and D through the FFT
            with m.State("LT0"):
                m.d.comb += f_go.eq(1)
                m.next = "LT1"
            with m.State("LT1"):
                m.d.comb += fft_hold.eq(1)
                with m.If(zstb):
                    with m.If(zk < 64):
                        m.d.comb += [sw_.addr.eq(zk[:6]), sw_.data.eq(Cat(zr, zi)), sw_.en.eq(1)]
                    with m.Else():
                        m.d.comb += sr_.addr.eq(zk[:6])
                m.d.sync += [lt_rv.eq(zstb & (zk >= 64)), lt_zr.eq(zr), lt_zi.eq(zi), lt_kd.eq(zk)]
                with m.If(lt_rv):
                    ar = sr_.data[0:16].as_signed(); ai = sr_.data[16:32].as_signed()
                    m.d.comb += [x_r.eq(ar + lt_zr), x_i.eq(ai + lt_zi), x_v.eq(1), x_sof.eq(lt_kd == 64),
                                 dw.addr.eq(lt_kd[:6]), dw.data.eq(Cat((ar - lt_zr)[:17], (ai - lt_zi)[:17])),
                                 dw.en.eq(1)]
                with m.If(lt_rv & (lt_kd == 127)):
                    m.next = "LT2"
            with m.State("LT2"):
                m.d.comb += [dr.addr.eq(d_k[:6]), fft_hold.eq(d_k < 65)]
                m.d.sync += [d_rv.eq(d_k < 64), d_k.eq(d_k + 1)]
                with m.If(d_rv):
                    m.d.comb += [x_r.eq(dr.data[0:17].as_signed()), x_i.eq(dr.data[17:34].as_signed()), x_v.eq(1),
                                 x_sof.eq(d_k == 1)]
                with m.If(d_k == 65):
                    m.next = "LT3"
            with m.State("LT3"):
                with m.If(fft_idle & (obin == 128)):
                    m.next = "LP0"
            # ---------------------------------------------------------------- after the LTF FFTs
            with m.State("LP0"):
                dbg(DBG_S2, s2)
                nbh = bitlen(m, hor, HW, "nbh")
                m.d.sync += [eh.eq(Mux(nbh > 17, nbh - 17, 0)), csi_exp.eq(Mux(nbh > 11, nbh - 11, 0)),
                             lg_in.eq(s2)]
                m.next = "LP1"
            with m.State("LP1"):
                dbg(DBG_D2, d2)
                m.d.comb += lg_go.eq(1)
                m.d.sync += [sw.eq(eh + 6), lg_in.eq(d2 << 1)]
                m.next = "LP2"
            with m.State("LP2"):
                m.d.comb += lg_go.eq(1)
                m.next = "LP3"
            with m.State("LP3"):
                m.next = "LP4"
            with m.State("LP4"):
                m.d.sync += snr_a.eq(lg_out)              # log2 s2
                m.next = "LP5"
            with m.State("LP5"):
                m.next = "LP6"
            with m.State("LP6"):
                dl = Signal(signed(19))
                m.d.comb += dl.eq(snr_a - lg_out)
                q = Signal(signed(40))
                m.d.comb += q.eq((dl * SNR_K + (1 << 19)) >> 20)
                m.d.sync += snr_q.eq(Mux(d2 == 0, 127, Mux(q > 127, 127, Mux(q < -128, -128, q))))
                m.d.sync += [wp_u.eq(0), wmax.eq(0), den.eq(0), msum.eq(0), mag_cnt.eq(0)]
                m.next = "WP"
            # ---------------------------------------------------------------- |H18|^2, pilot weights, mean |H|
            with m.State("WP"):
                dbg(DBG_SNR, snr_q.as_signed())
                m.d.comb += hr.addr.eq(wp_u[:6])
                m.d.sync += [wp_rv.eq(wp_u < 52), wp_ud.eq(wp_u[:6]), wp_u.eq(wp_u + 1)]
                with m.If(wp_u == 52):
                    m.next = "WPW"
            with m.State("WPW"):
                m.d.sync += wp_rv.eq(0)
                with m.If((mag_cnt == 52) & ~wp_rv & ~wp_v2 & ~wp_v3):
                    m.d.sync += [ss.eq(bitlen(m, wmax, 19, "blw") + 4), lg_in.eq(msum)]
                    m.next = "WPL"
            with m.State("WPL"):
                dbg(DBG_EXP, Cat(eh, C(0, 1), csi_exp, ss, C(0, 3), sw))
                m.d.comb += lg_go.eq(1)
                m.next = "WPL1"
            with m.State("WPL1"):
                m.next = "WPL2"
            with m.State("WPL2"):
                m.next = "WPL3"
            with m.State("WPL3"):
                v = Signal(signed(19))
                m.d.comb += v.eq((lg_out >> 2) - fx.MEANLOG_OFF)
                m.d.sync += mean_log.eq(Mux(msum == 0, 0, Mux(v < 0, 0, v)))
                m.next = "SIG0"
            # ---------------------------------------------------------------- L-SIG
            with m.State("SIG0"):
                dbg(DBG_MEAN, mean_log)
                m.d.comb += vit.start.eq(1)
                m.d.sync += [bs_mode.eq(BS_SIG), rate34.eq(0), wbank.eq(0), fd_bank.eq(0),
                             sym_off.eq(t1 + 144), sym_ph.eq(ph_t1 + (inc << 7) + (inc << 4)),
                             sym_pol.eq(pol_tab[0]), sym_slope.eq(1), sym_imag.eq(0), sym_fmt.eq(0), sym_sgn.eq(1),
                             sym_bank.eq(0), sym_ret.eq(0)]
                m.next = "SYMGO"
            with m.State("SYMGO"):
                m.d.comb += sym_go.eq(1)
                m.next = "SYMW"
            with m.State("SYMW"):
                with m.If(~sym_busy & ~sym_go):
                    with m.Switch(sym_ret):
                        with m.Case(0):
                            m.d.sync += sig_ph.eq(ph)
                            m.next = "SIGV"
                        with m.Case(1):
                            m.next = "FMTD"
                        with m.Case(2):
                            m.next = "HTB"
                        with m.Case(3):
                            m.next = "HTV"
                        with m.Case(4):
                            m.next = "DNEXT"
            with m.State("SIGV"):
                with m.If(~bank_full.any() & ~fd_active):
                    m.d.comb += [vit.finish.eq(1), vit.terminated.eq(1)]
                    m.next = "SIGW"
            with m.State("SIGW"):
                with m.If(vit.done):
                    m.next = "SIGP"
            with m.State("SIGP"):
                bits = bs_reg[24:48]                      # the 24 L-SIG bits, bits[0] first
                n_ = Cat(bits[3], bits[2], bits[1], bits[0])
                ln = bits[5:17]
                par = ~(bits[:18].xor())
                ok_rate = n_[0]                          # every valid RATE nibble is odd
                ok = par & ok_rate & ~bits[4] & ~bits[18:24].any() & (ln != 0)
                dbg(DBG_SIG, Cat(bits, C(0, 8), ok, par))
                m.d.sync += [nib.eq(n_), length.eq(ln), parity_ok.eq(par), sig_ok.eq(ok), frames.eq(frames + 1)]
                nd = Signal(8)
                with m.Switch(n_):
                    for k_, v_ in NDBPS_OF_NIB.items():
                        with m.Case(k_):
                            m.d.comb += nd.eq(v_)
                m.d.sync += ndbps.eq(nd)
                with m.If(~ok):
                    m.d.sync += [busy.eq(t + 320), busy_ok.eq(1)]
                    dbg(DBG_NOREC, 2)
                    m.next = "IDLE"
                with m.Else():
                    m.next = "NS0"
            # nsym = ceil((22 + 8 length) / ndbps): restoring division of a 16-bit value by 8 bits
            with m.State("NS0"):
                m.d.sync += [mul_acc.eq((length << 3) + 22 + ndbps - 1), nsym.eq(0), mul_k.eq(15)]
                m.next = "NS1"
            with m.State("NS1"):
                dd = (ndbps << mul_k)
                with m.If(mul_acc >= dd):
                    m.d.sync += [mul_acc.eq(mul_acc - dd), nsym.eq(nsym | (1 << mul_k))]
                m.d.sync += mul_k.eq(mul_k - 1)
                with m.If(mul_k == 0):
                    m.next = "NS2"
            with m.State("NS2"):
                dbg(DBG_NSYM, nsym)
                e = t + t1 + 144 + 64 + (nsym << 6) + (nsym << 4)
                m.d.sync += [end.eq(e), busy.eq(e), busy_ok.eq(1), fmt.eq(0), decoded.eq(0), fcs_ok.eq(0),
                             nbytes.eq(0), ht_crc.eq(0), ht_mcs.eq(0), ht_cbw.eq(0), ht_stbc.eq(0), ht_sgi.eq(0)]
                m.next = "NS3"
            with m.State("NS3"):
                t400 = t + 400
                m.d.sync += end2.eq(Mux((end - t400)[:IDX].as_signed() >= 0, end, t400))
                with m.If(nib == 13):                     # 6 Mbit/s: format test on the next symbol
                    m.d.sync += [sym_off.eq(t1 + 224), sym_ph.eq(ph_t1 + (inc << 7) + (inc << 4) + (inc << 6)
                                                                  + (inc << 4)),
                                 sym_pol.eq(pol_tab[1]), sym_slope.eq(0), sym_imag.eq(0), sym_fmt.eq(1),
                                 sym_sgn.eq(0), sym_fix.eq(sig_ph), sym_ret.eq(1), ire.eq(0), iim.eq(0), rl.eq(0)]
                    m.next = "SYMGO"
                with m.Elif(nib == 15):
                    m.next = "D0"
                with m.Else():
                    m.next = "CLIP0"
            # ---------------------------------------------------------------- format test (6 Mbit/s)
            with m.State("FMTD"):
                dbg(DBG_IRE, ire)
                with m.If(iim > (ire << 1)):
                    m.d.comb += vit.start.eq(1)
                    m.d.sync += [bs_mode.eq(BS_HT), rate34.eq(0), fd_bank.eq(0),
                                 sym_off.eq(t1 + 224), sym_pol.eq(pol_tab[1]), sym_slope.eq(0), sym_imag.eq(1),
                                 sym_fmt.eq(0), sym_sgn.eq(0), sym_bank.eq(0), sym_ret.eq(2)]
                    m.next = "SYMGO"
                with m.Else():
                    m.next = "HE"
            with m.State("HTB"):
                m.d.sync += [sym_off.eq(t1 + 304), sym_ph.eq(sym_ph + (inc << 6) + (inc << 4)),
                             sym_pol.eq(pol_tab[2]), sym_bank.eq(1), sym_ret.eq(3)]
                m.next = "SYMGO"
            with m.State("HTV"):
                with m.If(~bank_full.any() & ~fd_active):
                    m.d.comb += [vit.finish.eq(1), vit.terminated.eq(1)]
                    m.next = "HTW"
            with m.State("HTW"):
                with m.If(vit.done):
                    m.next = "HTP"
            with m.State("HTP"):
                hb = bs_reg                                # 48 bits, hb[0] first
                # CRC-8 (G = D^8 + D^2 + D + 1, init ones, output inverted) over hb[0:34]
                c = [C(1, 1)] * 8
                for i_ in range(34):
                    fb = hb[i_] ^ c[7]
                    c = [fb, c[0] ^ fb, c[1] ^ fb] + c[2:7]
                crc_ok = Cat(*[hb[34 + j] == ~c[7 - j] for j in range(8)]).all()
                dbg(DBG_HT, Cat(hb, C(0, 8), crc_ok))
                m.d.sync += [ht_mcs.eq(hb[0:7]), ht_cbw.eq(hb[7]), ht_stbc.eq(Cat(hb[28], hb[29])), ht_sgi.eq(hb[31]),
                             ht_crc.eq(crc_ok)]
                with m.If(crc_ok):
                    m.d.sync += fmt.eq(1)
                    m.next = "CLIP0"
                with m.Else():
                    m.next = "HE"
            with m.State("HE"):
                dbg(DBG_RL, rl)
                with m.If((rl >= 39) | (rl <= -39)):
                    m.d.sync += fmt.eq(2)
                    m.next = "CLIP0"
                with m.Else():
                    m.next = "D0"
            # ---------------------------------------------------------------- data (6 and 9 Mbit/s)
            with m.State("D0"):
                m.d.comb += vit.start.eq(1)
                m.d.sync += [bs_mode.eq(BS_DATA), bs_len.eq(length), rate34.eq(nib == 15), fd_bank.eq(0),
                             sym_n.eq(0), pol_i.eq(1), sym_off.eq(t1 + 224),
                             sym_ph.eq(ph_t1 + (inc << 7) + (inc << 4) + (inc << 6) + (inc << 4)),
                             sym_slope.eq(1), sym_imag.eq(0), sym_fmt.eq(0), sym_sgn.eq(0), sym_bank.eq(0),
                             sym_ret.eq(4), decoded.eq(1)]
                m.next = "DS"
            with m.State("DS"):
                with m.If(~bank_full.bit_select(sym_bank, 1)):
                    m.d.sync += sym_pol.eq(pol_tab[pol_i])
                    m.next = "SYMGO"
            with m.State("DNEXT"):
                with m.If(sym_n == nsym - 1):
                    m.next = "DV"
                with m.Else():
                    m.d.sync += [sym_n.eq(sym_n + 1), pol_i.eq(Mux(pol_i == 126, 0, pol_i + 1)),
                                 sym_off.eq(sym_off + 80), sym_ph.eq(sym_ph + (inc << 6) + (inc << 4)),
                                 sym_bank.eq(~sym_bank)]
                    m.next = "DS"
            with m.State("DV"):
                with m.If(~bank_full.any() & ~fd_active):
                    m.d.comb += [vit.finish.eq(1), vit.terminated.eq(0)]
                    m.next = "DW"
            with m.State("DW"):
                with m.If(vit.done):
                    m.next = "DF"
            with m.State("DF"):
                ok = (length >= 4) & (bs_crc == fx.CRC_MAGIC)
                dbg(DBG_FCS, Cat(bs_crc, ok))
                m.d.sync += [fcs_ok.eq(ok), nbytes.eq(length)]
                m.next = "CLIP0"
            # ---------------------------------------------------------------- clip flags
            with m.State("CLIP0"):
                m.d.sync += [rs_a.eq(t_ltf - 32), rs_b.eq(t_ltf + 128)]
                m.next = "CLIP0G"
            with m.State("CLIP0G"):
                m.d.comb += rs_go.eq(1)
                m.next = "CLIP1"
            with m.State("CLIP1"):
                with m.If(~rs_busy & ~rs_go):
                    m.d.sync += [clip_ltf.eq(rs_hit), rs_a.eq(t), rs_b.eq(end2)]
                    with m.If(rs_ovf):
                        m.d.sync += ovf_frame.eq(1)
                    m.next = "CLIP2"
            with m.State("CLIP2"):
                m.d.comb += rs_go.eq(1)
                m.next = "CLIP3"
            with m.State("CLIP3"):
                with m.If(~rs_busy & ~rs_go):
                    m.d.sync += clip_frame.eq(rs_hit)
                    with m.If(rs_ovf):
                        m.d.sync += ovf_frame.eq(1)
                    m.next = "RECG"
            # ---------------------------------------------------------------- record gate, rate limiter
            with m.State("RECG"):
                dbg(DBG_CLIP, Cat(clip_frame, clip_ltf, ovf_frame))
                msnr = self.min_snr.as_signed()
                plausible = (parity_ok & nib[0] & (length >= fx.MIN_LEN) & (snr_q.as_signed() >= msnr))
                snr_ok = (self.min_snr == 0) | plausible
                cfs = cfo20.as_signed()
                cfo_abs = Signal(17)
                m.d.comb += cfo_abs.eq(Mux(cfs < 0, -cfs, cfs))
                cfo_ok = (self.max_cfo == 0) | (cfo_abs <= Cat(C(0, 7), self.max_cfo))
                gate_ok = snr_ok | fcs_ok
                cgate_ok = cfo_ok | fcs_ok
                win = Signal(IDX)
                wsel = Mux(self.lim_w > fx.LIM_W_MAX, fx.LIM_W_MAX, self.lim_w)
                m.d.comb += win.eq(t_ltf >> wsel)
                new_win = ~lim_have | (win != lim_win)
                with m.If(ovf_frame):
                    m.d.sync += ovf_cnt.eq(ovf_cnt + 1)
                    dbg(DBG_OVF, 1)
                    m.next = "IDLE"
                with m.Elif(~gate_ok):
                    m.d.sync += gated.eq(gated + 1)
                    dbg(DBG_NOREC, 3)
                    m.next = "IDLE"
                with m.Elif(~cgate_ok):
                    m.d.sync += cfo_gated.eq(cfo_gated + 1)
                    dbg(DBG_NOREC, 5)
                    m.next = "IDLE"
                with m.Elif(self.lim_n == 0):
                    m.next = "REC0"
                with m.Elif(new_win):
                    m.d.sync += [lim_win.eq(win), lim_have.eq(1), lim_cnt.eq(1)]
                    m.next = "REC0"
                with m.Elif(lim_cnt < self.lim_n):
                    m.d.sync += lim_cnt.eq(lim_cnt + 1)
                    m.next = "REC0"
                with m.Else():
                    m.d.sync += limited.eq(limited + 1)
                    dbg(DBG_NOREC, 4)
                    m.next = "IDLE"
            # ---------------------------------------------------------------- status record (kind 3)
            with m.State("STAT"):
                vals = Array([gated, limited, ovf_cnt, self.cand_drops, frames, cfo_gated])
                emit(3, Cat(vals[st_k], C(0, 5), st_k[:3]))
                m.d.sync += st_k.eq(st_k + 1)
                with m.If(st_k == len(fx.STAT_NAMES) - 1):
                    m.next = "IDLE"
            # ---------------------------------------------------------------- record
            with m.State("REC0"):
                with m.If(outf.level <= 128 - 66):
                    emit(0, (t_ltf + (t_ltf << 1) + self.ts_base)[:24])
                    m.next = "REC1"
            with m.State("REC1"):
                emit(1, Cat(snr_q, cfo20))
                m.next = "REC2"
            with m.State("REC2"):
                emit(1, Cat(self.chan, clip_frame, clip_ltf, parity_ok, fmt, length, nib))
                m.next = "REC3"
            with m.State("REC3"):
                emit(1, Mux(fmt == 1, Cat(C(0, 12), ht_crc, ht_sgi, ht_stbc, ht_cbw, ht_mcs), 0))
                m.d.sync += rec_k.eq(0)
                m.next = "REC4"
            with m.State("REC4"):
                emit(1, Cat(mean_log, C(2, 4), csi_exp))
                m.next = "RECH"
            with m.State("RECH"):
                m.d.comb += hr.addr.eq(rec_k[:6])
                m.d.sync += [rec_rv.eq(rec_k < 52), rec_k.eq(rec_k + 1)]
                with m.If(rec_rv):
                    hrr = hr.data[0:HW].as_signed() >> csi_exp
                    hii = hr.data[HW:2 * HW].as_signed() >> csi_exp
                    emit(1, Cat(hii[:12], hrr[:12]))
                with m.If(rec_k == 52):
                    m.d.sync += [rec_k.eq(0), rec_rv.eq(0)]
                    m.next = "RECP"
            with m.State("RECP"):
                m.d.sync += rec_kd.eq(0)
                with m.If(fcs_ok & decoded):
                    m.next = "RECB"
                with m.Else():
                    m.next = "RECE"
            with m.State("RECB"):
                # 24 PSDU bytes, three per word; read one byte a clock
                m.d.comb += pr.addr.eq(rec_k[:5])
                m.d.sync += [rec_k.eq(rec_k + 1), rec_kd.eq(rec_k), rec_rv.eq(rec_k < 24)]
                acc3 = Signal(16)
                byte = Signal(8)                          # bytes past LENGTH read as 0 (the RAM holds older frames)
                m.d.comb += byte.eq(Mux(rec_kd < length, pr.data, 0))
                with m.If(rec_rv):
                    with m.Switch(rec_kd % 3):
                        with m.Case(0):
                            m.d.sync += acc3[:8].eq(byte)
                        with m.Case(1):
                            m.d.sync += acc3[8:16].eq(byte)
                        with m.Case(2):
                            emit(1, Cat(acc3, byte))
                with m.If(rec_kd == 23):
                    m.d.sync += rec_rv.eq(0)
                    m.next = "RECE"
            with m.State("RECE"):
                emit(2, Cat(nbytes, C(0, 6), fcs_ok & decoded, fcs_ok))
                m.next = "IDLE"

        # ---------------------------------------------------------------- FFT output consumers outside SYM
        # LTF: frame 0 = S (H, s2, hor), frame 1 = D (d2); keyed on y_v while no symbol is in the FFT
        is_used = used_bin[y_bin]
        u = uidx_of_bin[y_bin]
        neg = Array(C(int(v), 1) for v in LTF_NEG)[u]
        with m.If(y_v & ~w_mode & is_used):
            sq = Signal(47)
            m.d.comb += sq.eq(y_r * y_r + y_i * y_i)
            with m.If(~y_frame):
                hrv_ = Mux(neg, -y_r, y_r); hiv_ = Mux(neg, -y_i, y_i)
                m.d.comb += [hw_.addr.eq(u), hw_.data.eq(Cat(hrv_[:HW], hiv_[:HW])), hw_.en.eq(1)]
                m.d.sync += [s2.eq(s2 + sq),
                             hor.eq(hor | (hrv_[:HW] ^ hrv_[HW - 1].replicate(HW)) | (hiv_[:HW] ^ hiv_[HW - 1].replicate(HW)))]
            with m.Else():
                m.d.sync += d2.eq(d2 + sq)

        # WP pass pipeline: HRAM -> h18 -> w ; CORDIC magnitudes of H
        with m.If(wp_rv):
            hrw = hr.data[0:HW].as_signed(); hiw = hr.data[HW:2 * HW].as_signed()
            m.d.sync += [wp_v2.eq(1), wp_u2.eq(wp_ud), wp_hr.eq(hrw >> eh), wp_hi.eq(hiw >> eh)]
            m.d.comb += [cor.x_in.eq(hrw), cor.y_in.eq(hiw), cor.z_in.eq(0), cor.rotate.eq(0), cor.stb_in.eq(1),
                         cor.tag_in.eq(0x08)]
        with m.Else():
            m.d.sync += wp_v2.eq(0)
        sqw = Signal(37)
        with m.If(wp_v2):
            m.d.sync += [wp_v3.eq(1), wp_u3.eq(wp_u2), sqw.eq(wp_hr * wp_hr + wp_hi * wp_hi)]
        with m.Else():
            m.d.sync += wp_v3.eq(0)
        with m.If(wp_v3):
            w_ = sqw >> 16
            with m.If(w_ > wmax):
                m.d.sync += wmax.eq(w_)
            k2 = {5: 441, 19: 49, 32: 49, 46: 441}
            for p in range(4):
                with m.If(wp_u3 == PIDX[p]):
                    m.d.sync += [pwt[p].eq(w_), den.eq(den + w_ * k2[PIDX[p]])]
        with m.If(cor.stb & (cor.tag == 0x08)):
            m.d.sync += [msum.eq(msum + cor.x), mag_cnt.eq(mag_cnt + 1)]

        # argmax pipeline (one clock after the XCRAM reads)
        with m.If(am_rv):
            pair = xra.data + xrb.data
            with m.If((am_id == 0) | (pair > am_best)):
                m.d.sync += [am_best.eq(pair), i1.eq(am_id)]
        return m
