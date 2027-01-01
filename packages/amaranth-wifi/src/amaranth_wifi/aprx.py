r"""WifiApRx: the streaming 802.11 OFDM receiver of the access point (APRX_NOTES.md), source 52.

    60 MS/s window --> WifiFront (mixer, /3, detector with a settable threshold) --> 2048-sample buffer + rail bits
                                                                               \--> ApProc --> words, rx_end strobe

Bit-exact to aprx_fixed.py (receiver + frame_words); IEEE Std 802.11-2024 clause 17 for the PHY. Unlike
the CSI receiver (wifirx.py), which buffers 8192 samples and runs as far behind as a frame takes, this one keeps up
with the air: the timing correlation is computed chunk by chunk as the samples arrive, each OFDM symbol is processed
when its last sample is in the buffer (480 clocks per symbol at 120 MHz), and the Viterbi decoder (aprxvit.py) traces
back beside its add-compare-select, so the frame's verdict (FCS, address, ack policy) is out a few microseconds after
its last sample, in time for an ACK at SIFS.

Commands (opcode 0x41 by default, WifiApRx(opcode=)): [23:20] field, [19:0] value
    0  NCO increment, low half (held until field 1)
    1  NCO increment, high half: the 32-bit increment takes effect (channel centre - LO as a fraction of 60 MHz)
    2  power gate K [7:0] (reset 20): a detection needs 8 P > K floor
    3  control: [0] enable (reset 1; off holds the receiver in reset), [3:1] metric shift (reset 2: 25|C|^2 > P^2 << 2)
    4  acquisition gate [7:0]: minimum LTF SNR, signed, 0.25 dB units (reset 4 = 1 dB)
    5  SFO constant [15:0] = round(5 MHz / f_c x 2^24) (reset 34779, channel 1)
    6  energy detect for CCA: [7:0] mantissa, [13:8] exponent: medium busy while P_48 > mantissa << exponent
       (reset 0 = off; P_48 is the detector's 48-sample power of y)
    7  address table: [15:0] address bytes 0 (low) and 1 (held)
    8  address table: [15:0] bytes 2 and 3 (held)
    9  address table: [19:18] slot, [16] valid, [15:0] bytes 4 and 5: the slot takes the held address (valid 0
       clears it; a frame whose address 1 matches a valid slot is "to us", lowest slot first)
    10 status record now (it also comes every 2^20 samples)
    11 candidate gate, SNR half [7:0]: minimum LTF SNR, signed, 0.25 dB units, 0 = off (reset 0 here; the access
       point drives it from CMD_WIFI_AP field 15, reset 24 = 6 dB). Tested after the acquisition gate, BEFORE the
       L-SIG decode: a candidate below it is dropped like a weak one (busy t + 400 samples, counter snr_gated)
    12 candidate gate, CFO half [7:0]: maximum |CFO|, 2.56 kHz units (= 128 of the 20 Hz units), 0 = off (reset 0;
       access point: reset 49 = 125.44 kHz). Counter cfo_gated. Neither half can know the FCS (it is tested before
       the frame is decoded); that is the price of not blanking the detector for a garbage L-SIG's LENGTH
       (aprx_fixed "candidate gate")
    In ap_ports mode fields 11 and 12 are ignored (the inputs gate_snr / gate_cfo come from ApMac).
Channel-state reports (WifiApRx(csi=True); apcsi.py, APRX_NOTES "Channel-state reports"): the records of the former
CSI receiver (WifiCsi), word for word in its format (fixed.record_words; model aprx_fixed.csi_words), built from
this receiver's own LTF estimate, on csi_word/csi_valid/csi_ready, source 53 by default (csi_source). They are
configured by their own opcode (csi_opcode, default 0x40) with the CSI receiver's fields:
    0, 1, 2  NCO increment and power gate K, as fields 0-2 above (ignored in ap_ports mode, where the channel is
             the access point's)
    3  [0] enable (reset csi_en_reset), [3:1] channel label copied into each record (reset 1). Without ap_ports
       the receiver runs only while this enable and field 3 [0] above are both set (a CSI host's enable holds the
       receiver as before); with ap_ports it enables the reports only
    4  record gate, SNR half [7:0] (reset 24 = 6 dB), 5 rate limiter [7:0] N, [12:8] log2 window (reset 16 per
       2^20), 6 record gate, CFO half [7:0] (reset 49 = 125.44 kHz): fixed.gate_drop and fixed.Limiter
Without ap_ports, fields 11/12 above reset to the access point's candidate gate (6 dB, 125.44 kHz) in csi mode.
Between records a status record of seven kind-3 words (aprx_fixed.CSI_STAT_NAMES: [23:21] index, [15:0] counter):
gated, limited, ovf, cand_drops, frames (L-SIG decodes), cfo_gated, full (records lost to a full report FIFO;
reports never make the receiver wait).
Words (valid/ready; the caller's priority chain decides when one goes) for every frame whose L-SIG passed:
    kind 0  [23:0] timestamp of the frame start (3 (t + i1 - 192) + base, `now` units)
    kind 1  [23:20] RATE nibble, [19:8] LENGTH, [6] HT (L-SIG at 6 Mbit/s followed by a QBPSK symbol), [5] clip in
            the LTF or L-SIG window
    kind 1  [23:8] CFO (20 Hz units, signed), [7:0] LTF SNR (0.25 dB, signed)
    kind 1  [23:16] gain tag (input `gain`), [15:0] log2 of the LTF power (1/256 units)
    kind 1  PSDU bytes, three per word, first byte in [7:0] (none for HT; zero-padded at the end)
    kind 1  [23:0] timestamp one sample past the last OFDM sample (from LENGTH)
    kind 2  [23] FCS ok, [22] addressed to us, [21] ACK due, [20] group address, [19] truncated, [18] HT, [17] clip in
            any fetched window, [16] buffer overflow, [15:14] address slot, [11:0] PSDU bytes sent
Status record (kind 3, 10 words, [23:21] index, [20] bank, [15:0] counter): bank 0 frames, FCS ok, L-SIG failures,
weak (acquisition gate), candidate drops, truncated, overflows, HT; bank 1 (index 0, 1) snr_gated, cfo_gated.
Strobe (one clock at the EOF word): rx_end, with rx_fcs_ok, rx_to_us, rx_ack_req, rx_group, rx_ra (address 2, byte 0
in [7:0]), rx_rate (nibble), rx_end_ts. cca: energy detect OR a frame in progress (candidate accepted until the
acquisition fails or until the frame's end sample has arrived).
"""
from amaranth import *
from amaranth.lib import wiring, memory, fifo
from amaranth.lib.wiring import In, Out
from amaranth.hdl import ResetInserter

from amaranth_dsp.nco import NcoMix
from amaranth_dsp.cordic import Cordic
from amaranth_dsp.fft import Fft

from . import fixed as fx
from . import aprx_fixed as ax
from .wififront import WifiFront, IDX, C64W, CAND_W, bitlen
from .aprxvit import ViterbiRt
from .aprxrot import TableRotator, SerialCordic, MagApprox

CMD_AP = ax.CMD_AP
SRC = ax.SRC_AP
BUF = ax.BUF_BITS
BUFN = 1 << BUF
ZW = 16
XCW = 26                       # correlation magnitude: K x |24-bit|
HW = 23
WW = 29
FINE_W = 39
NRM_W = 46
LOGW = 54
SNR_K = 12330
USED_BINS = [int(k) % 64 for k in fx.USED_K]
BIN_UIDX = {b: u for u, b in enumerate(USED_BINS)}
LTF_NEG = [int(v) < 0 for v in fx.LTF_USED]
PIDX = [int(p) for p in fx.PIDX]
PILOT_K = [int(k) for k in fx.PILOT_K]
PILOT_VAL = [int(v) for v in fx.PILOT_VAL]
DIDX = [int(d) for d in fx.DIDX]
DATA_K = [int(k) for k in fx.DATA_K]
POL = [int(p) for p in fx.PILOT_POL]
NIB_BPSC = {}
NIB_CR = {}                     # 0: 1/2, 1: 2/3, 2: 3/4
NIB_NDBPS = {}
for _r, (_b, _cr, _nc, _nd) in ax.RATE_PARAMS.items():
    _n = fx.RATE_NIBBLE[_r]
    NIB_BPSC[_n] = _b
    NIB_CR[_n] = {(1, 2): 0, (2, 3): 1, (3, 4): 2}[tuple(_cr)]
    NIB_NDBPS[_n] = _nd
BPSC_CODE = {1: 0, 2: 1, 4: 2, 6: 3}
ROM_BASE = [0, 48, 144, 336]    # per bpsc code: coded bit k -> (subcarrier, lane) table
ROM = []
for _b in (1, 2, 4, 6):
    _nc = 48 * _b
    _p = fx.np.asarray(ax.fm.interleave_perm(_nc, _b))
    for _k in range(_nc):
        _j = int(_p[_k])
        ROM.append(((_j // _b) << 3) | (_j % _b))
LQ = [(int(ax.LTF_QR[n]), int(ax.LTF_QI[n])) for n in range(64)]

# debug codes (tests)
DBG_T, DBG_INC_C, DBG_I1, DBG_INC, DBG_SNR, DBG_E, DBG_PH, DBG_SIG, DBG_SOFT, DBG_BIT, DBG_XC = range(1, 12)


def sat(v, lo, hi):
    return Mux(v > hi, hi, Mux(v < lo, lo, v))


class ApProc(wiring.Component):
    def __init__(self, debug=False, out_depth=512, source=SRC, csi=False, csi_source=ax.CSI_SRC, csi_depth=512,
                 rotator="cordic", max_rate=54, htsig=False):
        assert rotator in ax.ROTATORS and max_rate in ax.MAX_RATES
        assert csi or not htsig, "htsig: the HT-SIG fields go into the channel-state reports (csi=True)"
        self.rotator, self.max_rate, self.htsig = rotator, max_rate, htsig
        self.debug = debug
        self.source = source
        self.out_depth = out_depth
        # csi: channel-state reports from this receiver's LTF estimate (apcsi.CsiReport, aprx_fixed.csi_words)
        self.csi, self.csi_source, self.csi_depth = csi, csi_source, csi_depth
        extra = {}
        if csi:
            extra = {"csi_word": Out(32), "csi_valid": Out(1), "csi_ready": In(1), "csi_en": In(1), "csi_chan": In(3),
                     "csi_min_snr": In(8), "csi_max_cfo": In(8), "csi_lim_n": In(8), "csi_lim_w": In(5)}
        super().__init__({**extra,
            "cand": In(CAND_W), "cand_valid": In(1), "cand_ready": Out(1), "cand_drops": In(16),
            "yn": In(IDX), "rn": In(IDX),
            "sb_raddr": Out(BUF), "sb_rdata": In(32), "rail_rdata": In(1),
            "ts_base": In(24), "gain": In(8), "acq_min": In(8), "sfo_k": In(16),
            "gate_snr": In(8), "gate_cfo": In(8),
            "addr": In(4 * 48), "addr_ok": In(4), "stat_now": In(1),
            "word": Out(32), "valid": Out(1), "ready": In(1),
            "rx_end": Out(1), "rx_fcs_ok": Out(1), "rx_to_us": Out(1), "rx_ack_req": Out(1), "rx_group": Out(1),
            "rx_ra": Out(48), "rx_rate": Out(4), "rx_end_ts": Out(24),
            "rx_fc": Out(16), "rx_len": Out(12),
            "busy_pre": Out(1),
            "frames": Out(16), "fcs_oks": Out(16), "sig_fails": Out(16), "weak": Out(16), "trunc": Out(16),
            "ovf": Out(16), "hts": Out(16), "snr_gated": Out(16), "cfo_gated": Out(16),
            "dbg_stb": Out(1), "dbg_code": Out(8), "dbg_val": Out(signed(64)),
        })

    def elaborate(self, platform):
        m = Module()

        def dbg(code, val):
            if self.debug:
                m.d.comb += [self.dbg_stb.eq(1), self.dbg_code.eq(code), self.dbg_val.eq(val)]

        mult = self.rotator == "mult"
        capped = self.max_rate < 54
        mbpsc = ax.max_bpsc(self.max_rate)
        if mult:
            # rotator="mult" (aprxrot.py): rotations on a table + DSP complex multiplier, angles on a serial CORDIC,
            # magnitudes approximated; each use site below names the unit that does its job
            m.submodules.rotm = rot_u = TableRotator(WW, tag_width=7)
            m.submodules.angs = ang_u = SerialCordic(20, 31, tag_width=7)
            m.submodules.maga = mag_u = MagApprox(24, tag_width=7)
        else:
            m.submodules.cordic = cor = Cordic(20, 31, tag_width=7)
            rot_u = ang_u = mag_u = cor
        m.submodules.fft = fft = Fft(64, fx.FFT_IN)
        m.submodules.vit = vit = ViterbiRt(acs=ax.VIT_ACS[self.max_rate]) if capped else ViterbiRt()
        m.submodules.derot = der = NcoMix(16, ZW, 16, +1, True, True)
        if mult:
            m.d.comb += [rot_u.stb_in.eq(0), ang_u.stb_in.eq(0), mag_u.stb_in.eq(0)]
        else:
            m.d.comb += cor.stb_in.eq(0)

        def feed(u, x, y, z, rotate, tag):
            # one input to one of the rotator="mult" units (the CORDIC statements stay written out at each site,
            # in their original order, so the default netlist does not change)
            if u is mag_u:
                return [u.x_in.eq(x), u.y_in.eq(y), u.stb_in.eq(1), u.tag_in.eq(tag)]
            return [u.x_in.eq(x), u.y_in.eq(y), u.z_in.eq(z), u.stb_in.eq(1), u.tag_in.eq(tag)]

        # ============================================================ fetch: y[base + off + k] e^{j (ph0 + k inc)}
        # one sample per clock while the samples are there, waiting for each one that is not
        f_go = Signal(); f_base = Signal(IDX); f_off = Signal(17); f_cnt = Signal(10); f_inc = Signal(32)
        f_ph0 = Signal(32); f_k = Signal(10); f_busy = Signal(); f_rv = Signal(); f_clipen = Signal()
        f_first = Signal(IDX); ovf_frame = Signal(); clip_acc = Signal()
        m.d.comb += [der.inc.eq(f_inc), der.phase0.eq(f_ph0), der.load.eq(0)]
        m.d.sync += f_rv.eq(0)
        f_idx = Signal(IDX)
        m.d.comb += f_idx.eq(f_first + f_k)
        with m.FSM(name="fetch"):
            with m.State("IDLE"):
                with m.If(f_go):
                    m.d.sync += [f_busy.eq(1), f_k.eq(0), f_first.eq(f_base + f_off)]
                    m.next = "LOAD"
            with m.State("LOAD"):
                m.d.comb += der.load.eq(1)
                m.next = "RUN"
            with m.State("RUN"):
                have = ((self.yn - f_idx - 1)[:IDX].as_signed() >= 0) & ((self.rn - f_idx - 1)[:IDX].as_signed() >= 0)
                with m.If(have):
                    with m.If((self.yn - f_idx)[:IDX].as_signed() > BUFN - 16):
                        m.d.sync += ovf_frame.eq(1)
                    m.d.comb += self.sb_raddr.eq(f_idx[:BUF])
                    m.d.sync += [f_rv.eq(1), f_k.eq(f_k + 1)]
                    with m.If(f_k >= f_cnt - 1):
                        m.d.sync += f_busy.eq(0)
                        m.next = "IDLE"
        with m.If(f_rv & f_clipen & self.rail_rdata):
            m.d.sync += clip_acc.eq(1)
        m.d.comb += [der.i_in.eq(self.sb_rdata[0:16].as_signed()), der.q_in.eq(self.sb_rdata[16:32].as_signed()),
                     der.stb_in.eq(f_rv)]
        zr = der.i; zi = der.q; zstb = der.stb
        zk = Signal(10)
        with m.If(f_go):
            m.d.sync += zk.eq(0)
        with m.Elif(zstb):
            m.d.sync += zk.eq(zk + 1)

        # ============================================================ FFT job (as wifiproc)
        x_r = Signal(signed(fx.FFT_IN)); x_i = Signal(signed(fx.FFT_IN)); x_v = Signal(); x_sof = Signal()
        m.d.comb += [x_r.eq(0), x_i.eq(0), x_v.eq(0), x_sof.eq(0)]
        inflight = Signal(range(256))
        L = fft.latency
        tag = Signal(L)
        fstb = Signal(); fft_hold = Signal()
        # the FFT's strobe is its clock enable: flush clocks (inflight != 0) must not fall inside a 64-sample input
        # frame, which happens here (unlike wifiproc) because fetches wait for samples still arriving
        xcnt = Signal(6)
        with m.If(x_v):
            m.d.sync += xcnt.eq(xcnt + 1)
        m.d.comb += fstb.eq(x_v | ((inflight != 0) & ~fft_hold & (xcnt == 0)))
        m.d.comb += [fft.i_in.eq(x_r), fft.q_in.eq(x_i), fft.stb_in.eq(fstb), fft.sof_in.eq(x_sof)]
        with m.If(fstb):
            m.d.sync += tag.eq(Cat(x_v, tag[:-1]))
        tag_d = Signal()
        with m.If(fstb):
            m.d.sync += tag_d.eq(tag[L - 2])
        y_v = Signal(); y_bin = Signal(6); y_frame = Signal(); y_r = Signal(signed(HW)); y_i = Signal(signed(HW))
        obin = Signal(8)
        m.d.comb += [y_v.eq(fft.stb_out & tag_d), y_r.eq(fft.i_out), y_i.eq(fft.q_out), y_bin.eq(obin[:6]),
                     y_frame.eq(obin[6])]
        fft_reset = Signal()
        with m.If(fft_reset):
            m.d.sync += [obin.eq(0), xcnt.eq(0)]
        with m.Elif(y_v):
            m.d.sync += obin.eq(obin + 1)
        with m.If(x_v & ~y_v):
            m.d.sync += inflight.eq(inflight + 1)
        with m.Elif(~x_v & y_v):
            m.d.sync += inflight.eq(inflight - 1)
        fft_idle = Signal()
        m.d.comb += fft_idle.eq((inflight == 0) & ~x_v)

        # ============================================================ memories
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
        m.submodules.wtab = wtab = memory.Memory(shape=19, depth=64, init=[])
        wtw = wtab.write_port(); wtr = wtab.read_port(domain="comb")
        m.submodules.soft = softm = memory.Memory(shape=8 * mbpsc, depth=128, init=[])
        sow = softm.write_port(); sor = softm.read_port()
        if capped:                      # only the interleaver tables of the modulations up to max_rate
            rom_ = ROM[:ROM_BASE[BPSC_CODE[mbpsc]] + 48 * mbpsc]
            rom_d = 1 << (len(rom_) - 1).bit_length()
            m.submodules.rom = romm = memory.Memory(shape=9, depth=rom_d, init=rom_ + [0] * (rom_d - len(rom_)))
        else:
            m.submodules.rom = romm = memory.Memory(shape=9, depth=1024, init=ROM + [0] * (1024 - len(ROM)))
        romr = romm.read_port()
        for p in (zw, xw, sw_, dw, hw_, ww, wtw, sow):
            m.d.comb += p.en.eq(0)
        if self.csi:
            from .apcsi import CsiReport, MSUM_W
            ckw = {"htsig": True} if self.htsig else {}
            if mult:
                m.submodules.csi = csi = CsiReport(depth=self.csi_depth, source=self.csi_source,
                                                   meanlog_off=ax.MEANLOG_OFF_MAG, **ckw)
            else:
                m.submodules.csi = csi = CsiReport(depth=self.csi_depth, source=self.csi_source, **ckw)
            m.submodules.csib = csib = memory.Memory(shape=8, depth=32, init=[])   # PSDU bytes 0-23 of the frame
            cbw = csib.write_port(); cbr = csib.read_port()
            m.d.comb += [cbw.en.eq(0), cbr.addr.eq(csi.b_addr), csi.b_data.eq(cbr.data), csi.h_data.eq(hr.data),
                         csi.go.eq(0)]
            csi_exp = Signal(4); csi_msum = Signal(MSUM_W)

        # ============================================================ frame context
        t = Signal(IDX); c64r = Signal(signed(C64W)); c64i = Signal(signed(C64W))
        busy = Signal(IDX); busy_ok = Signal()
        inc_c = Signal(32); inc = Signal(32); i1 = Signal(9); t1 = Signal(9)
        cfo20 = Signal(16); snr_q = Signal(8); rssi = Signal(16)
        s2 = Signal(52); d2 = Signal(52); hor = Signal(HW)
        eh = Signal(3); sw = Signal(4); ss = Signal(5); wmax = Signal(19)
        e_sfo = Signal(signed(32))
        nib = Signal(4); length = Signal(12)
        nsym = Signal(13); end = Signal(IDX)
        ph_t1 = Signal(32)
        clip_hdr = Signal(); ht = Signal()
        over = Signal() if capped else None        # max_rate: this frame's rate is above it (EOF bit 12)
        ire = Signal(38); iim = Signal(38)
        bpsc_c = Signal(2); cr_c = Signal(2); nsteps = Signal(16)
        frames = Signal(16); fcs_oks = Signal(16); sig_fails = Signal(16); weak = Signal(16); trunc_cnt = Signal(16)
        ovf_cnt = Signal(16); ht_cnt = Signal(16); snr_gated = Signal(16); cfo_gated = Signal(16)
        m.d.comb += [self.snr_gated.eq(snr_gated), self.cfo_gated.eq(cfo_gated)]
        m.d.comb += [self.frames.eq(frames), self.fcs_oks.eq(fcs_oks), self.sig_fails.eq(sig_fails),
                     self.weak.eq(weak), self.trunc.eq(trunc_cnt), self.ovf.eq(ovf_cnt), self.hts.eq(ht_cnt)]

        # ============================================================ log2 unit (as wifiproc)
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

        # ============================================================ normaliser (to the CORDIC input range)
        def normaliser(name):
            re = Signal(signed(NRM_W), name=f"{name}_re"); im = Signal(signed(NRM_W), name=f"{name}_im")
            ru = Signal(NRM_W, name=f"{name}_ru"); iu = Signal(NRM_W, name=f"{name}_iu")
            m.d.comb += [ru.eq(re ^ re[NRM_W - 1].replicate(NRM_W)), iu.eq(im ^ im[NRM_W - 1].replicate(NRM_W))]
            bl = bitlen(m, ru | iu, NRM_W, f"{name}_bl")
            s = Signal(range(NRM_W + 1), name=f"{name}_s")
            x = Signal(signed(31), name=f"{name}_x"); y = Signal(signed(31), name=f"{name}_y")
            return re, im, bl, s, x, y
        nr_re, nr_im, bl_n, nr_s, nr_x, nr_y = normaliser("nr")

        # ============================================================ bit sink: L-SIG bits, or descramble + CRC + bytes
        BS_SIG, BS_DATA = 0, 1
        bs_mode = Signal(); bs_reg = Signal(24); bs_i = Signal(17); bs_s = Signal(7); bs_crc = Signal(32)
        bs_byte = Signal(8); bs_nb = Signal(12); acc3 = Signal(16); bs_k3 = Signal(2)
        fc0 = Signal(8); fc1 = Signal(8); a1 = Signal(48); a2 = Signal(48); qos24 = Signal(8); qos30 = Signal(8)
        trunc = Signal()
        if self.htsig:
            hs_on = Signal(); hs_reg = Signal(48)            # HT-SIG pass: the bit sink fills hs_reg, not bs_reg
            ht_w = Signal(24); ht_len = Signal(16)          # the report's word 3 and HT LENGTH (aprx_fixed.htsig_word)
        m.submodules.out = outf = fifo.SyncFIFOBuffered(width=32, depth=self.out_depth)
        m.d.comb += [self.word.eq(outf.r_data), self.valid.eq(outf.r_rdy), outf.r_en.eq(self.ready), outf.w_en.eq(0)]

        def wordv(kind, payload):
            pv = Value.cast(payload)
            pv = pv[:24] if len(pv) >= 24 else Cat(pv, C(0, 24 - len(pv)))   # zero-extend narrow payloads
            return Cat(pv, C(kind, 2), C(self.source, 6))

        def emit(kind, payload):
            m.d.comb += [outf.w_data.eq(wordv(kind, payload)), outf.w_en.eq(1)]

        with m.If(vit.start):
            m.d.sync += [bs_i.eq(0), bs_crc.eq(0xFFFFFFFF), bs_byte.eq(0), bs_nb.eq(0), bs_k3.eq(0), acc3.eq(0),
                         trunc.eq(0)]
        with m.Elif(vit.bit_stb):
            b = vit.bit
            m.d.sync += bs_i.eq(bs_i + 1)
            dbg(DBG_BIT, b)
            with m.If(bs_mode == BS_SIG):
                if self.htsig:
                    with m.If(hs_on):
                        m.d.sync += hs_reg.eq(Cat(hs_reg[1:], b))
                    with m.Else():
                        m.d.sync += bs_reg.eq(Cat(bs_reg[1:], b))
                else:
                    m.d.sync += bs_reg.eq(Cat(bs_reg[1:], b))
            with m.Else():
                with m.If(bs_i < 7):
                    m.d.sync += bs_s.eq(Cat(bs_s[1:], b))
                with m.Else():
                    s_new = bs_s[3] ^ bs_s[0]
                    m.d.sync += bs_s.eq(Cat(bs_s[1:], s_new))
                    d = b ^ s_new
                    pi = bs_i - 16
                    with m.If((bs_i >= 16) & (pi < (length << 3))):
                        m.d.sync += bs_crc.eq(Mux(bs_crc[0] ^ d, (bs_crc >> 1) ^ 0xEDB88320, bs_crc >> 1))
                        nb_ = Signal(8)
                        m.d.comb += nb_.eq(bs_byte | (d << pi[:3]))
                        m.d.sync += bs_byte.eq(Mux(pi[:3] == 7, 0, nb_))
                        with m.If(pi[:3] == 7):
                            bi = pi[3:15]
                            m.d.sync += bs_nb.eq(bs_nb + 1)
                            if self.csi:
                                with m.If(bi < 24):
                                    m.d.comb += [cbw.addr.eq(bi[:5]), cbw.data.eq(nb_), cbw.en.eq(1)]
                            with m.If(bi == 0):
                                m.d.sync += fc0.eq(nb_)
                            with m.If(bi == 1):
                                m.d.sync += fc1.eq(nb_)
                            for q in range(6):
                                with m.If(bi == 4 + q):
                                    m.d.sync += a1[8 * q:8 * q + 8].eq(nb_)
                                with m.If(bi == 10 + q):
                                    m.d.sync += a2[8 * q:8 * q + 8].eq(nb_)
                            with m.If(bi == 24):
                                m.d.sync += qos24.eq(nb_)
                            with m.If(bi == 30):
                                m.d.sync += qos30.eq(nb_)
                            m.d.sync += bs_k3.eq(Mux(bs_k3 == 2, 0, bs_k3 + 1))
                            with m.Switch(bs_k3):
                                with m.Case(0):
                                    m.d.sync += acc3[:8].eq(nb_)
                                with m.Case(1):
                                    m.d.sync += acc3[8:16].eq(nb_)
                                with m.Case(2):
                                    with m.If(~trunc & (outf.level < self.out_depth - 4)):
                                        emit(1, Cat(acc3, nb_))
                                    with m.Else():
                                        m.d.sync += trunc.eq(1)

        # ============================================================ symbol engine
        sym_go = Signal(); sym_busy = Signal()
        sym_off = Signal(17); sym_ph = Signal(32); sym_pol = Signal(); sym_bank = Signal(); sym_ht = Signal()
        sym_hold = Signal(); sym_slope = Signal(32); sym_bpsc = Signal(2); sym_ss = Signal(5)
        if self.htsig:
            sym_q = Signal()                                 # BPSK on the quadrature axis (HT-SIG)
        ph = Signal(32); slope = Signal(32)
        bank_full = Signal(2); set_full = Signal(2); clr_full = Signal(2)
        m.d.comb += [set_full.eq(0), clr_full.eq(0)]
        m.d.sync += bank_full.eq((bank_full & ~clr_full) | set_full)
        wpr = [Signal(signed(WW), name=f"wpr{k}") for k in range(4)]
        wpi = [Signal(signed(WW), name=f"wpi{k}") for k in range(4)]
        w_mode = Signal()
        uidx_of_bin = Array(C(BIN_UIDX.get(b, 63), 6) for b in range(64))
        used_bin = Array(C(int(b in BIN_UIDX), 1) for b in range(64))
        a_v = Signal(); a_u = Signal(6); a_r = Signal(signed(HW)); a_i = Signal(signed(HW))
        b_v = Signal(); b_u = Signal(6); b_r = Signal(signed(HW)); b_i = Signal(signed(HW))
        b_hr = Signal(signed(18)); b_hi = Signal(signed(18))
        c_v = Signal(); c_u = Signal(6); p1 = Signal(signed(42)); p2 = Signal(signed(42)); p3 = Signal(signed(42))
        p4 = Signal(signed(42))
        m.d.sync += [a_v.eq(0), b_v.eq(0), c_v.eq(0)]
        with m.If(w_mode & y_v):
            m.d.sync += [a_v.eq(used_bin[y_bin]), a_u.eq(uidx_of_bin[y_bin]), a_r.eq(y_r), a_i.eq(y_i)]
            m.d.comb += hr.addr.eq(uidx_of_bin[y_bin])
        with m.If(a_v):
            m.d.sync += [b_v.eq(1), b_u.eq(a_u), b_r.eq(a_r), b_i.eq(a_i),
                         b_hr.eq(hr.data[0:HW].as_signed() >> eh), b_hi.eq(hr.data[HW:2 * HW].as_signed() >> eh)]
        with m.If(b_v):
            m.d.sync += [c_v.eq(1), c_u.eq(b_u), p1.eq(b_r * b_hr), p2.eq(b_i * b_hi), p3.eq(b_i * b_hr),
                         p4.eq(b_r * b_hi)]
        wsr = Signal(signed(44)); wsi = Signal(signed(44))
        m.d.comb += [wsr.eq((p1 + p2) >> sw), wsi.eq((p3 - p4) >> sw)]
        wcr = Signal(signed(WW)); wci = Signal(signed(WW))
        m.d.comb += [wcr.eq(sat(wsr, -fx.WN_SAT, fx.WN_SAT)), wci.eq(sat(wsi, -fx.WN_SAT, fx.WN_SAT))]
        w_cnt = Signal(7)
        with m.If(c_v):
            m.d.comb += [ww.addr.eq(c_u), ww.data.eq(Cat(wcr, wci)), ww.en.eq(1)]
            m.d.sync += w_cnt.eq(w_cnt + 1)
            for p in range(4):
                with m.If(c_u == PIDX[p]):
                    pv = PILOT_VAL[p]
                    vr = Mux(sym_pol, -wcr, wcr) if pv > 0 else Mux(sym_pol, wcr, -wcr)
                    vi = Mux(sym_pol, -wci, wci) if pv > 0 else Mux(sym_pol, wci, -wci)
                    m.d.sync += [wpr[p].eq(vr), wpi[p].eq(vi)]

        # pilot rotations and their sum
        sp_n = Signal(2); sp_got = Signal(3); sr_acc = Signal(signed(34)); si_acc = Signal(signed(34))
        sn_re, sn_im, sn_bl, sn_s, sn_x, sn_y = normaliser("sn")
        with m.If(rot_u.stb & (rot_u.tag[2:7] == 0b01001)):        # 0x24 .. 0x27
            m.d.sync += [sr_acc.eq(sr_acc + rot_u.x), si_acc.eq(si_acc + rot_u.y), sp_got.eq(sp_got + 1)]
        ph_got = Signal()
        with m.If(ang_u.stb & (ang_u.tag == 0x22)):
            m.d.sync += [ph.eq(ang_u.z), ph_got.eq(1)]
        # slope x k for the pilots: k = -21, -7, 7, 21
        s21 = Signal(32); s7 = Signal(32)
        m.d.comb += [s21.eq((slope << 4) + (slope << 2) + slope), s7.eq((slope << 3) - slope)]
        pk = Array([s21, s7, s7, s21]); pneg = Array([C(1, 1), C(1, 1), C(0, 1), C(0, 1)])

        # rotation of the 48 data W
        rot_n = Signal(6); rot_rv = Signal(); rot_nd = Signal(6); phi = Signal(32)
        dk_step = Array(C(DATA_K[n + 1] - DATA_K[n] if n < 47 else 1, 2) for n in range(48))
        didx = Array(C(d, 6) for d in DIDX)
        m.d.sync += rot_rv.eq(0)
        ro_v = Signal(); ro_n = Signal(6)
        m.d.comb += [ro_v.eq(rot_u.stb & rot_u.tag[6]), ro_n.eq(rot_u.tag[:6])]
        # demap pipeline: d1 (x, y, w), d2 (thresholds), d3 (soft word), write
        d1_v = Signal(); d1_n = Signal(6); d1_x = Signal(signed(34)); d1_y = Signal(signed(34)); d1_w = Signal(19)
        d2_v = Signal(); d2_n = Signal(6); d2_x = Signal(signed(34)); d2_y = Signal(signed(34))
        d2_t16 = Signal(30); d2_t64 = Signal(30)
        d3_v = Signal(); d3_n = Signal(6); d3_w = Signal(48)
        ro_cnt = Signal(7)
        m.d.sync += [d1_v.eq(0), d2_v.eq(0), d3_v.eq(0)]
        m.d.comb += wtr.addr.eq(didx[ro_n])
        with m.If(ro_v):
            m.d.sync += [d1_v.eq(1), d1_n.eq(ro_n), d1_x.eq(rot_u.x), d1_y.eq(rot_u.y), d1_w.eq(wtr.data)]
            with m.If(sym_ht):
                xs = rot_u.x >> 14; ys = rot_u.y >> 14
                m.d.sync += [ire.eq(ire + xs * xs), iim.eq(iim + ys * ys)]
        with m.If(d1_v):
            if mbpsc == 6:
                m.d.sync += [d2_v.eq(1), d2_n.eq(d1_n), d2_x.eq(d1_x), d2_y.eq(d1_y),
                             d2_t16.eq((d1_w * ax.C16) >> 4), d2_t64.eq((d1_w * ax.C64) >> 4)]
            else:                       # max_rate: no 64-QAM threshold (and no 16-QAM one below 18 Mbit/s)
                m.d.sync += [d2_v.eq(1), d2_n.eq(d1_n), d2_x.eq(d1_x), d2_y.eq(d1_y)]
                if mbpsc == 4:
                    m.d.sync += d2_t16.eq((d1_w * ax.C16) >> 4)
        ssm = Signal(5)
        adj = Array([C(0, 2), C(0, 2), C(1, 2), C(2, 2)])[sym_bpsc]
        m.d.comb += ssm.eq(Mux(sym_ss > adj, sym_ss - adj, 0))

        def soft8(v):
            s = Signal(signed(36))
            m.d.comb += s.eq(v >> ssm)
            o = Signal(signed(8))
            m.d.comb += o.eq(sat(s, -128, 127))
            return o
        with m.If(d2_v):
            ax_ = Signal(signed(35)); ay_ = Signal(signed(35))
            m.d.comb += [ax_.eq(Mux(d2_x < 0, -d2_x, d2_x)), ay_.eq(Mux(d2_y < 0, -d2_y, d2_y))]
            t2_16 = d2_t16; t4 = d2_t64; t2_64 = d2_t64 >> 1
            mx = Signal(signed(36)); my = Signal(signed(36))
            m.d.comb += [mx.eq(ax_ - t4), my.eq(ay_ - t4)]
            amx = Mux(mx < 0, -mx, mx); amy = Mux(my < 0, -my, my)
            v = {}
            if self.htsig:
                v["nx"] = soft8(Mux(sym_q, -d2_y, -d2_x)); v["ny"] = soft8(-d2_y)
            else:
                v["nx"] = soft8(-d2_x); v["ny"] = soft8(-d2_y)
            v["x16"] = soft8(ax_ - t2_16); v["y16"] = soft8(ay_ - t2_16)
            v["x64"] = soft8(mx); v["y64"] = soft8(my)
            v["xx64"] = soft8(amx - t2_64); v["yy64"] = soft8(amy - t2_64)
            wd = Signal(48)
            with m.Switch(sym_bpsc):
                with m.Case(0):
                    m.d.comb += wd.eq(v["nx"])
                with m.Case(1):
                    m.d.comb += wd.eq(Cat(v["nx"], v["ny"]))
                if mbpsc >= 4:
                    with m.Case(2):
                        m.d.comb += wd.eq(Cat(v["nx"], v["x16"], v["ny"], v["y16"]))
                if mbpsc == 6:
                    with m.Case(3):
                        m.d.comb += wd.eq(Cat(v["nx"], v["x64"], v["xx64"], v["ny"], v["y64"], v["yy64"]))
            m.d.sync += [d3_v.eq(1), d3_n.eq(d2_n), d3_w.eq(wd)]
        with m.If(d3_v):
            m.d.comb += [sow.addr.eq(Cat(d3_n, sym_bank)), sow.data.eq(d3_w), sow.en.eq(1)]
            m.d.sync += ro_cnt.eq(ro_cnt + 1)
            dbg(DBG_SOFT, Cat(d3_w, d3_n, sym_bank))

        with m.FSM(name="sym"):
            with m.State("IDLE"):
                with m.If(sym_go):
                    m.d.sync += [sym_busy.eq(1), f_base.eq(t), f_off.eq(sym_off), f_cnt.eq(64), f_inc.eq(inc),
                                 f_ph0.eq(sym_ph), f_clipen.eq(1), w_cnt.eq(0), ro_cnt.eq(0), ph_got.eq(0),
                                 slope.eq(sym_slope), sp_got.eq(0), sr_acc.eq(0), si_acc.eq(0)]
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
                    m.d.sync += [w_mode.eq(0), sp_n.eq(0)]
                    m.next = "PR"
            with m.State("PR"):
                kv = pk[sp_n]
                if mult:
                    m.d.comb += feed(rot_u, Array(wpr)[sp_n], Array(wpi)[sp_n], Mux(pneg[sp_n], kv, -kv), 1, 0x24 | sp_n)
                else:
                    m.d.comb += [cor.x_in.eq(Array(wpr)[sp_n]), cor.y_in.eq(Array(wpi)[sp_n]),
                                 cor.z_in.eq(Mux(pneg[sp_n], kv, -kv)), cor.rotate.eq(1), cor.stb_in.eq(1),
                                 cor.tag_in.eq(0x24 | sp_n)]
                m.d.sync += sp_n.eq(sp_n + 1)
                with m.If(sp_n == 3):
                    m.next = "PRW"
            with m.State("PRW"):
                with m.If(sp_got == 4):
                    m.d.sync += [sn_re.eq(sr_acc), sn_im.eq(si_acc)]
                    m.next = "PN1"
            with m.State("PN1"):
                m.d.sync += sn_s.eq(Mux(sn_bl > 29, sn_bl - 29, 0))
                m.next = "PN2"
            with m.State("PN2"):
                m.d.sync += [sn_x.eq(sn_re >> sn_s), sn_y.eq(sn_im >> sn_s)]
                m.next = "PN3"
            with m.State("PN3"):
                if mult:
                    m.d.comb += feed(ang_u, sn_x, sn_y, 0, 0, 0x22)
                else:
                    m.d.comb += [cor.x_in.eq(sn_x), cor.y_in.eq(sn_y), cor.z_in.eq(0), cor.rotate.eq(0),
                                 cor.stb_in.eq(1), cor.tag_in.eq(0x22)]
                m.next = "PHW"
            with m.State("PHW"):
                with m.If(ph_got):
                    dbg(DBG_PH, ph)
                    m.d.sync += [phi.eq(ph - ((slope << 4) + (slope << 3) + (slope << 1))), rot_n.eq(0)]
                    m.next = "ROT"
            with m.State("ROT"):
                m.d.comb += wr.addr.eq(didx[rot_n])
                m.d.sync += [rot_rv.eq(1), rot_nd.eq(rot_n), rot_n.eq(rot_n + 1)]
                with m.If(rot_n == 47):
                    m.next = "ROTW"
            with m.State("ROTW"):
                with m.If(ro_cnt == 48):
                    with m.If(~sym_hold):
                        m.d.comb += set_full.eq(Mux(sym_bank, 2, 1))
                    m.d.sync += [sym_busy.eq(0), f_clipen.eq(0)]
                    m.next = "IDLE"
        with m.If(rot_rv):
            if mult:
                m.d.comb += feed(rot_u, wr.data[0:WW].as_signed(), wr.data[WW:2 * WW].as_signed(), -phi, 1, 0x40 | rot_nd)
            else:
                m.d.comb += [cor.x_in.eq(wr.data[0:WW].as_signed()), cor.y_in.eq(wr.data[WW:2 * WW].as_signed()), cor.z_in.eq(-phi), cor.rotate.eq(1),
                             cor.stb_in.eq(1), cor.tag_in.eq(0x40 | rot_nd)]
            m.d.sync += phi.eq(phi + Mux(dk_step[rot_nd] == 2, slope << 1, slope))

        # ============================================================ feeder: banks -> depuncture -> pair FIFO
        m.submodules.pf = pf = fifo.SyncFIFO(width=16, depth=16)
        vit_bank1 = Signal()                  # with vit.start: the first bank is 1 (DATA symbol 1), else 0 (L-SIG)
        m.d.comb += vit_bank1.eq(0)
        fd_bank = Signal(); fd_k = Signal(9); fd_act = Signal(); fd_steps = Signal(16)
        fd_nc = Signal(9)
        m.d.comb += fd_nc.eq(Array([C(48, 9), C(96, 9), C(192, 9), C(288, 9)])[bpsc_c])
        rom_base = Array(C(v, 10) for v in ROM_BASE)[bpsc_c]
        f1_v = Signal(); f2_v = Signal(); f2_lane = Signal(3); f1_lane = Signal(3)
        pp = Signal(2); hold_a = Signal(signed(8))
        issue = Signal()
        inflight_f = Signal(3)
        m.d.comb += issue.eq(fd_act & (pf.level + inflight_f < 12))
        m.d.sync += [f1_v.eq(0), f2_v.eq(0)]
        last_read = Signal(); lr2 = Signal()
        with m.If(~fd_act & ~f1_v & ~f2_v & ~last_read & ~lr2):
            with m.If(bank_full.bit_select(fd_bank, 1)):
                m.d.sync += [fd_act.eq(1), fd_k.eq(0), pp.eq(0)]
        with m.If(issue):
            m.d.comb += romr.addr.eq(rom_base + fd_k)
            m.d.sync += [f1_v.eq(1), fd_k.eq(fd_k + 1)]
            with m.If(fd_k == fd_nc - 1):
                m.d.sync += fd_act.eq(0)
        with m.If(f1_v):
            m.d.comb += sor.addr.eq(Cat(romr.data[3:9], fd_bank))
            m.d.sync += [f2_v.eq(1), f2_lane.eq(romr.data[:3])]
        m.d.sync += inflight_f.eq(inflight_f + issue - f2_v)
        m.d.sync += last_read.eq(0)
        with m.If(issue & (fd_k == fd_nc - 1)):
            m.d.sync += last_read.eq(1)
        m.d.sync += lr2.eq(last_read)
        with m.If(lr2):
            m.d.comb += clr_full.eq(Mux(fd_bank, 2, 1))
            m.d.sync += fd_bank.eq(~fd_bank)
        vval = Signal(signed(8))
        if mbpsc == 6:
            m.d.comb += vval.eq(sor.data.word_select(f2_lane, 8).as_signed())
        else:
            m.d.comb += vval.eq(Cat(sor.data, C(0, 48 - 8 * mbpsc)).word_select(f2_lane, 8).as_signed())
        push = Signal(); pa = Signal(signed(8)); pb = Signal(signed(8))
        m.d.comb += [push.eq(0), pa.eq(0), pb.eq(0)]
        with m.If(f2_v):
            period = Array([C(1, 2), C(2, 2), C(3, 2)])[cr_c]
            m.d.sync += pp.eq(Mux(pp == period, 0, pp + 1))
            with m.If(pp == 0):
                m.d.sync += hold_a.eq(vval)
            with m.Elif(pp == 1):
                m.d.comb += [push.eq(1), pa.eq(hold_a), pb.eq(vval)]
            with m.Elif(pp == 2):
                m.d.comb += [push.eq(1), pa.eq(vval), pb.eq(0)]
            with m.Else():
                m.d.comb += [push.eq(1), pa.eq(0), pb.eq(vval)]
        want = Signal()
        m.d.comb += want.eq(push & (fd_steps < nsteps))
        m.d.comb += [pf.w_data.eq(Cat(pa, pb)), pf.w_en.eq(want)]
        with m.If(want):
            m.d.sync += fd_steps.eq(fd_steps + 1)
        m.d.comb += [vit.a.eq(pf.r_data[:8].as_signed()), vit.b.eq(pf.r_data[8:16].as_signed()),
                     vit.valid.eq(pf.r_rdy), pf.r_en.eq(vit.ready & pf.r_rdy)]
        m.d.comb += [vit.start.eq(0), vit.finish.eq(0)]
        with m.If(vit.start):
            m.d.sync += [fd_steps.eq(0), fd_bank.eq(vit_bank1), fd_act.eq(0), f1_v.eq(0), f2_v.eq(0), last_read.eq(0),
                         lr2.eq(0), inflight_f.eq(0), bank_full.eq(0)]
        fed_all = Signal()
        m.d.comb += fed_all.eq((fd_steps == nsteps) & ~pf.r_rdy)

        # ============================================================ correlator (32 lanes, three-level LTF)
        LQR = Array(C(((1 if q[0] else 0) | ((1 if q[0] < 0 else 0) << 1)), 2) for q in LQ)
        LQI = Array(C(((1 if q[1] else 0) | ((1 if q[1] < 0 else 0) << 1)), 2) for q in LQ)
        NL = ax.LANES
        cg = Signal(4); cm = Signal(7); c_run = Signal(); c_issue = Signal()
        k1v = Signal(); k1m = Signal(7); k1last = Signal(); k1first = Signal()
        k2v = Signal(); k2last = Signal(); k2first = Signal()
        cz_r = Signal(signed(16)); cz_i = Signal(signed(16))
        cq_r = [Signal(2, name=f"cqr{l}") for l in range(NL)]
        cq_i = [Signal(2, name=f"cqi{l}") for l in range(NL)]
        la_r = [Signal(signed(24), name=f"lar{l}") for l in range(NL)]
        la_i = [Signal(signed(24), name=f"lai{l}") for l in range(NL)]
        hold_r = [Signal(signed(24), name=f"hr{l}") for l in range(NL)]
        hold_i = [Signal(signed(24), name=f"hi{l}") for l in range(NL)]
        drain = Signal(6); drain_g = Signal(4); xcg_cur = Signal(4)
        m.d.sync += [k1v.eq(0), k2v.eq(0)]
        with m.If(k1v):
            m.d.sync += [k2v.eq(1), k2last.eq(k1last), k2first.eq(k1first),
                         cz_r.eq(zra.data[0:16].as_signed()), cz_i.eq(zra.data[16:32].as_signed())]
            m.d.sync += [cq_r[0].eq(Mux(k1m < 64, LQR[k1m[:6]], 0)), cq_i[0].eq(Mux(k1m < 64, LQI[k1m[:6]], 0))]
            m.d.sync += [cq_r[l].eq(Mux(k1first, 0, cq_r[l - 1])) for l in range(1, NL)]
            m.d.sync += [cq_i[l].eq(Mux(k1first, 0, cq_i[l - 1])) for l in range(1, NL)]
        acc_done = Signal()
        m.d.sync += acc_done.eq(0)

        def term(q, v):
            return Mux(q[0], Mux(q[1], -v, v), 0)
        with m.If(k2v):
            for l in range(NL):
                ar = term(cq_r[l], cz_r) - term(cq_i[l], cz_i)
                ai = term(cq_i[l], cz_r) + term(cq_r[l], cz_i)
                m.d.sync += [la_r[l].eq(Mux(k2first, ar, la_r[l] + ar)), la_i[l].eq(Mux(k2first, ai, la_i[l] + ai))]
            with m.If(k2last):
                m.d.sync += acc_done.eq(1)
        xc_cnt = Signal(10)
        with m.If(acc_done):
            m.d.sync += [hold_r[l].eq(la_r[l]) for l in range(NL)] + [hold_i[l].eq(la_i[l]) for l in range(NL)]
            m.d.sync += [drain.eq(NL), drain_g.eq(cg - 1)]
        with m.If(drain != 0):
            ln = NL - drain
            if mult:
                m.d.comb += feed(mag_u, Array(hold_r)[ln[:5]], Array(hold_i)[ln[:5]], 0, 0, ln[:5])
            else:
                m.d.comb += [cor.x_in.eq(Array(hold_r)[ln[:5]]), cor.y_in.eq(Array(hold_i)[ln[:5]]), cor.z_in.eq(0), cor.rotate.eq(0),
                             cor.stb_in.eq(1), cor.tag_in.eq(ln[:5])]
            m.d.sync += drain.eq(drain - 1)
        with m.If(drain == NL):
            m.d.sync += xcg_cur.eq(drain_g)
        xc_addr = Signal(9)
        m.d.comb += xc_addr.eq(Cat(mag_u.tag[:5], xcg_cur))
        with m.If(mag_u.stb & (mag_u.tag[5:7] == 0) & c_run):
            m.d.comb += [xw.addr.eq(xc_addr), xw.data.eq(mag_u.x), xw.en.eq(1)]
            m.d.sync += xc_cnt.eq(xc_cnt + 1)
            dbg(DBG_XC, Cat(mag_u.x, xc_addr))
        # incremental argmax of xc[i] + xc[i + 64], i = 0 .. XCN - 65 (positions XC0 + i)
        am_i = Signal(9); am_rv = Signal(); am_id = Signal(9); am_best = Signal(XCW + 1); am_arg = Signal(9)
        m.d.sync += am_rv.eq(0)
        with m.If(c_run & (am_i < ax.XCN - 64) & (xc_cnt > am_i + 64)):
            m.d.comb += [xra.addr.eq(am_i), xrb.addr.eq(am_i + 64)]
            m.d.sync += [am_rv.eq(1), am_id.eq(am_i), am_i.eq(am_i + 1)]
        with m.If(am_rv):
            pair = xra.data + xrb.data
            with m.If((am_id == 0) | (pair > am_best)):
                m.d.sync += [am_best.eq(pair), am_arg.eq(am_id)]
        zfill = Signal(10)                                     # z samples in ZRAM
        zfill_on = Signal()
        with m.If(zfill_on & zstb):
            m.d.comb += [zw.addr.eq(zk[:9]), zw.data.eq(Cat(zr, zi)), zw.en.eq(1)]
        m.d.comb += zfill.eq(zk)

        # fine-CFO multiply-accumulate (ZRAM a, b)
        fm_v1 = Signal(); fm_v2 = Signal(); fm_first1 = Signal(); fm_first2 = Signal(); fm_last1 = Signal()
        fm_last2 = Signal(); fm_done = Signal()
        fa_r = Signal(signed(16)); fa_i = Signal(signed(16)); fb_r = Signal(signed(16)); fb_i = Signal(signed(16))
        fr_acc = Signal(signed(FINE_W)); fi_acc = Signal(signed(FINE_W))
        m.d.sync += [fm_v1.eq(0), fm_v2.eq(0), fm_done.eq(0)]
        with m.If(fm_v1):
            m.d.sync += [fm_v2.eq(1), fm_first2.eq(fm_first1), fm_last2.eq(fm_last1),
                         fa_r.eq(zra.data[0:16].as_signed()), fa_i.eq(zra.data[16:32].as_signed()),
                         fb_r.eq(zrb.data[0:16].as_signed()), fb_i.eq(zrb.data[16:32].as_signed())]
        with m.If(fm_v2):
            tr = fa_r * fb_r + fa_i * fb_i
            ti = fa_i * fb_r - fa_r * fb_i
            m.d.sync += [fr_acc.eq(Mux(fm_first2, tr, fr_acc + tr)), fi_acc.eq(Mux(fm_first2, ti, fi_acc + ti))]
            with m.If(fm_last2):
                m.d.sync += fm_done.eq(1)

        # ============================================================ FFT consumers outside the symbol engine (LTF)
        is_used = used_bin[y_bin]
        u = uidx_of_bin[y_bin]
        neg = Array(C(int(v), 1) for v in LTF_NEG)[u]
        # |Y|^2 is registered before it is summed: the FFT's output memory, the two multipliers, their sum and the
        # 52-bit accumulator in one clock were 7.1 ns of logic alone on a Kintex-7 (-2) at 120 MHz. The sums are read
        # three clocks or more after the last bin (LT3 waits for the FFT, then LP0 / LP1), so one clock later is free.
        sq = Signal(47); sq_q = Signal(47); sq_s = Signal(); sq_d = Signal()
        m.d.comb += sq.eq(y_r * y_r + y_i * y_i)
        m.d.sync += [sq_q.eq(sq), sq_s.eq(0), sq_d.eq(0)]
        with m.If(sq_s):
            m.d.sync += s2.eq(s2 + sq_q)
        with m.If(sq_d):
            m.d.sync += d2.eq(d2 + sq_q)
        with m.If(y_v & ~w_mode & is_used):
            with m.If(~y_frame):
                hrv_ = Mux(neg, -y_r, y_r); hiv_ = Mux(neg, -y_i, y_i)
                m.d.comb += [hw_.addr.eq(u), hw_.data.eq(Cat(hrv_[:HW], hiv_[:HW])), hw_.en.eq(1)]
                m.d.sync += [sq_s.eq(1),
                             hor.eq(hor | (hrv_[:HW] ^ hrv_[HW - 1].replicate(HW)) | (hiv_[:HW] ^ hiv_[HW - 1].replicate(HW)))]
            with m.Else():
                m.d.sync += sq_d.eq(1)
        # |H18|^2 pass
        wp_u = Signal(7); wp_rv = Signal(); wp_ud = Signal(6); wp_hr = Signal(signed(18)); wp_hi = Signal(signed(18))
        wp_v2 = Signal(); wp_u2 = Signal(6); wp_v3 = Signal(); wp_u3 = Signal(6); wp_cnt = Signal(7)
        sqw = Signal(37)
        with m.If(wp_rv):
            hrw = hr.data[0:HW].as_signed(); hiw = hr.data[HW:2 * HW].as_signed()
            m.d.sync += [wp_v2.eq(1), wp_u2.eq(wp_ud), wp_hr.eq(hrw >> eh), wp_hi.eq(hiw >> eh)]
            if self.csi:
                # mean |H| for the channel report: the CORDIC is idle during this pass (tag 0x30 is unused elsewhere;
                # the symbol engine's first CORDIC input comes after a 64-sample fetch and the FFT)
                if mult:
                    m.d.comb += feed(mag_u, hrw, hiw, 0, 0, 0x30)
                else:
                    m.d.comb += [cor.x_in.eq(hrw), cor.y_in.eq(hiw), cor.z_in.eq(0), cor.rotate.eq(0),
                                 cor.stb_in.eq(1), cor.tag_in.eq(0x30)]
        with m.Else():
            m.d.sync += wp_v2.eq(0)
        with m.If(wp_v2):
            m.d.sync += [wp_v3.eq(1), wp_u3.eq(wp_u2), sqw.eq(wp_hr * wp_hr + wp_hi * wp_hi)]
        with m.Else():
            m.d.sync += wp_v3.eq(0)
        if self.csi:
            with m.If(mag_u.stb & (mag_u.tag == 0x30)):
                m.d.sync += csi_msum.eq(csi_msum + mag_u.x)
        with m.If(wp_v3):
            w_ = sqw >> 16
            m.d.comb += [wtw.addr.eq(wp_u3), wtw.data.eq(w_), wtw.en.eq(1)]
            m.d.sync += wp_cnt.eq(wp_cnt + 1)
            with m.If(w_ > wmax):
                m.d.sync += wmax.eq(w_)

        # ============================================================ status record timer
        st_prev = Signal(); st_pend = Signal(); st_k = Signal(4)
        st_bit = self.yn[ax.STAT_PERIOD_BITS]
        m.d.sync += st_prev.eq(st_bit)
        with m.If((st_bit != st_prev) | self.stat_now):
            m.d.sync += st_pend.eq(1)
        stat_vals = Array([frames, fcs_oks, sig_fails, weak, self.cand_drops, trunc_cnt, ovf_cnt, ht_cnt,
                           snr_gated, cfo_gated])

        # ============================================================ main FSM
        lt_rv = Signal(); lt_zr = Signal(signed(16)); lt_zi = Signal(signed(16)); lt_kd = Signal(8)
        d_k = Signal(7); d_rv = Signal()
        mul_k = Signal(4); mul_acc = Signal(32)
        snr_a = Signal(17)
        fine_n = Signal(7)
        s_idx = Signal(13); pol_i = Signal(7)
        hdr_k = Signal(3); hdr6 = Signal(); dphase = Signal()
        e_prod = Signal(signed(50))
        ra_q = Signal(8)
        pol_tab = Array(C(int(p < 0), 1) for p in POL)
        m.d.comb += self.cand_ready.eq(0)
        busy_pre = Signal()
        m.d.comb += self.busy_pre.eq(busy_pre | ((end - self.yn)[:IDX].as_signed() > 0))
        rx_end_r = Signal()
        m.d.sync += rx_end_r.eq(0)
        m.d.comb += self.rx_end.eq(rx_end_r)

        with m.If(dphase & self.cand_valid & ((self.cand[:IDX] - busy)[:IDX].as_signed() < 0)):
            m.d.comb += self.cand_ready.eq(1)
        with m.FSM(name="proc"):
            with m.State("IDLE"):
                with m.If(st_pend & (outf.level <= self.out_depth - 8)):
                    m.d.sync += [st_pend.eq(0), st_k.eq(0)]
                    m.next = "STAT"
                with m.Elif(self.cand_valid):
                    m.d.comb += self.cand_ready.eq(1)
                    m.d.sync += [t.eq(self.cand[:IDX]), c64r.eq(self.cand[IDX:IDX + C64W].as_signed()),
                                 c64i.eq(self.cand[IDX + C64W:].as_signed()), ovf_frame.eq(0), clip_acc.eq(0)]
                    m.next = "CHK"
            with m.State("STAT"):
                # words 0-7: [23:21] index, [20] 0; words 8, 9 (the candidate gate): [23:21] index - 8, [20] 1
                emit(3, Cat(stat_vals[st_k], C(0, 4), st_k[3], st_k[:3]))
                m.d.sync += st_k.eq(st_k + 1)
                with m.If(st_k == ax.N_STAT - 1):
                    m.next = "IDLE"
            with m.State("CHK"):
                with m.If(busy_ok & ((t - busy)[:IDX].as_signed() < 0)):
                    m.next = "IDLE"
                with m.Else():
                    dbg(DBG_T, t)
                    m.d.sync += [nr_re.eq(c64r), nr_im.eq(c64i), busy_pre.eq(1)]
                    m.next = "CN1"
            with m.State("CN1"):
                m.d.sync += nr_s.eq(Mux(bl_n > 29, bl_n - 29, 0))
                m.next = "CN2"
            with m.State("CN2"):
                m.d.sync += [nr_x.eq(nr_re >> nr_s), nr_y.eq(nr_im >> nr_s)]
                m.next = "CN3"
            with m.State("CN3"):
                if mult:
                    m.d.comb += feed(ang_u, nr_x, nr_y, 0, 0, 0x20)
                else:
                    m.d.comb += [cor.x_in.eq(nr_x), cor.y_in.eq(nr_y), cor.z_in.eq(0), cor.rotate.eq(0),
                                 cor.stb_in.eq(1), cor.tag_in.eq(0x20)]
                m.next = "CN4"
            with m.State("CN4"):
                with m.If(ang_u.stb & (ang_u.tag == 0x20)):
                    m.d.sync += inc_c.eq(Cat(ang_u.z[4:32], ang_u.z[31].replicate(4)))
                    m.next = "ZF0"
            with m.State("ZF0"):
                dbg(DBG_INC_C, inc_c.as_signed())
                m.d.sync += [f_base.eq(t), f_off.eq(0), f_cnt.eq(ax.ZN), f_inc.eq(inc_c), f_ph0.eq(0),
                             f_clipen.eq(0), zfill_on.eq(1), cg.eq(0), cm.eq(0), xc_cnt.eq(0), c_run.eq(1),
                             am_i.eq(0), am_best.eq(0), am_arg.eq(0)]
                m.next = "ZF1"
            with m.State("ZF1"):
                m.d.comb += f_go.eq(1)
                m.next = "CORR"
            with m.State("CORR"):
                # chunk cg: positions XC0 + 32 cg .. + 31, reads z[p0 .. p0 + 94]
                p0 = ax.XC0 + (cg << 5)
                addr = p0 + cm
                with m.If(zfill > addr):
                    m.d.comb += zra.addr.eq(addr)
                    m.d.sync += [k1v.eq(1), k1m.eq(cm), k1last.eq(cm == NL + 62), k1first.eq(cm == 0),
                                 cm.eq(Mux(cm == NL + 62, 0, cm + 1))]
                    with m.If(cm == NL + 62):
                        m.d.sync += cg.eq(cg + 1)
                        with m.If(cg == ax.XCN // NL - 1):
                            m.next = "CORRW"
            with m.State("CORRW"):
                with m.If((xc_cnt == ax.XCN) & (am_i == ax.XCN - 64) & ~am_rv):
                    m.d.sync += [i1.eq(ax.XC0 + am_arg), t1.eq(ax.XC0 + am_arg - ax.BACKOFF), c_run.eq(0),
                                 fine_n.eq(0), f_cnt.eq(ax.XC0 + am_arg + 128)]   # the z fill stops at i1 + 127
                    m.next = "FINE"
            with m.State("FINE"):
                dbg(DBG_I1, i1)
                aa = (i1 - 32 + fine_n)[:9]
                with m.If(zfill > i1 + 127):
                    m.d.comb += [zra.addr.eq(aa), zrb.addr.eq(aa + 64)]
                    m.d.sync += [fm_v1.eq(1), fm_first1.eq(fine_n == 0), fm_last1.eq(fine_n == 95),
                                 fine_n.eq(fine_n + 1)]
                    with m.If(fine_n == 95):
                        m.next = "FINEW"
            with m.State("FINEW"):
                m.d.sync += fm_v1.eq(0)
                with m.If(fm_done):
                    m.d.sync += [nr_re.eq(fr_acc), nr_im.eq(fi_acc)]
                    m.next = "FN1"
            with m.State("FN1"):
                m.d.sync += nr_s.eq(Mux(bl_n > 29, bl_n - 29, 0))
                m.next = "FN2"
            with m.State("FN2"):
                m.d.sync += [nr_x.eq(nr_re >> nr_s), nr_y.eq(nr_im >> nr_s)]
                m.next = "FN3"
            with m.State("FN3"):
                if mult:
                    m.d.comb += feed(ang_u, nr_x, nr_y, 0, 0, 0x21)
                else:
                    m.d.comb += [cor.x_in.eq(nr_x), cor.y_in.eq(nr_y), cor.z_in.eq(0), cor.rotate.eq(0),
                                 cor.stb_in.eq(1), cor.tag_in.eq(0x21)]
                m.next = "FN4"
            with m.State("FN4"):
                with m.If(ang_u.stb & (ang_u.tag == 0x21)):
                    m.d.sync += inc.eq(inc_c + Cat(ang_u.z[6:32], ang_u.z[31].replicate(6)))
                    m.next = "CFO20"
            with m.State("CFO20"):
                dbg(DBG_INC, inc.as_signed())
                prod = Signal(signed(54))
                m.d.comb += prod.eq(inc.as_signed() * 1_000_000)
                cf = Signal(signed(22))
                m.d.comb += cf.eq(-((prod + (1 << 31)) >> 32))
                m.d.sync += [cfo20.eq(sat(cf, -32768, 32767)), mul_k.eq(0), mul_acc.eq(0),
                             e_prod.eq(inc.as_signed() * self.sfo_k)]
                m.next = "MUL"
            with m.State("MUL"):
                with m.If(t1.bit_select(mul_k, 1)):
                    m.d.sync += mul_acc.eq(mul_acc + (inc << mul_k)[:32])
                m.d.sync += mul_k.eq(mul_k + 1)
                with m.If(mul_k == 0):
                    m.d.sync += e_sfo.eq((-e_prod + (1 << (ax.SFO_SH - 1))) >> ax.SFO_SH)
                with m.If(mul_k == 8):
                    m.next = "MULD"
            with m.State("MULD"):
                dbg(DBG_E, e_sfo)
                m.d.sync += [ph_t1.eq(mul_acc), f_base.eq(t), f_off.eq(t1), f_inc.eq(inc),
                             f_ph0.eq(mul_acc), f_clipen.eq(1), zfill_on.eq(0), s2.eq(0), d2.eq(0), hor.eq(0), sq_s.eq(0), sq_d.eq(0),
                             d_k.eq(0)]
                m.d.comb += fft_reset.eq(1)
                m.next = "LT0"
            with m.State("LT0"):
                with m.If(~f_busy & (zk == f_k)):       # the z fill has stopped and drained
                    m.d.comb += f_go.eq(1)
                    m.next = "LT1"
            with m.State("LT1"):
                m.d.comb += fft_hold.eq(1)
                m.d.sync += f_cnt.eq(128)
                with m.If(zstb):
                    with m.If(zk < 64):
                        m.d.comb += [sw_.addr.eq(zk[:6]), sw_.data.eq(Cat(zr, zi)), sw_.en.eq(1)]
                    with m.Else():
                        m.d.comb += sr_.addr.eq(zk[:6])
                m.d.sync += [lt_rv.eq(zstb & (zk >= 64)), lt_zr.eq(zr), lt_zi.eq(zi), lt_kd.eq(zk)]
                with m.If(lt_rv):
                    ar_ = sr_.data[0:16].as_signed(); ai_ = sr_.data[16:32].as_signed()
                    m.d.comb += [x_r.eq(ar_ + lt_zr), x_i.eq(ai_ + lt_zi), x_v.eq(1), x_sof.eq(lt_kd == 64),
                                 dw.addr.eq(lt_kd[:6]), dw.data.eq(Cat((ar_ - lt_zr)[:17], (ai_ - lt_zi)[:17])),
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
            with m.State("LP0"):
                nbh = bitlen(m, hor, HW, "nbh")
                m.d.sync += [eh.eq(Mux(nbh > 17, nbh - 17, 0)), lg_in.eq(s2)]
                if self.csi:
                    m.d.sync += csi_exp.eq(Mux(nbh > 11, nbh - 11, 0))
                m.next = "LP1"
            with m.State("LP1"):
                m.d.comb += lg_go.eq(1)
                m.d.sync += [sw.eq(eh + 6), lg_in.eq(d2 << 1)]
                m.next = "LP2"
            with m.State("LP2"):
                m.d.comb += lg_go.eq(1)
                m.next = "LP3"
            with m.State("LP3"):
                m.next = "LP4"
            with m.State("LP4"):
                m.d.sync += [snr_a.eq(lg_out), rssi.eq(lg_out >> 2)]
                m.next = "LP5"
            with m.State("LP5"):
                m.next = "LP6"
            with m.State("LP6"):
                dl = Signal(signed(19))
                m.d.comb += dl.eq(snr_a - lg_out)
                q = Signal(signed(40))
                m.d.comb += q.eq((dl * SNR_K + (1 << 19)) >> 20)
                m.d.sync += snr_q.eq(Mux(d2 == 0, 127, sat(q, -128, 127)))
                m.d.sync += [wp_u.eq(0), wmax.eq(0), wp_cnt.eq(0)]
                if self.csi:
                    m.d.sync += csi_msum.eq(0)
                m.next = "WP"
            with m.State("WP"):
                dbg(DBG_SNR, snr_q.as_signed())
                m.d.comb += hr.addr.eq(wp_u[:6])
                m.d.sync += [wp_rv.eq(wp_u < 52), wp_ud.eq(wp_u[:6]), wp_u.eq(wp_u + 1)]
                with m.If(wp_u == 52):
                    m.next = "WPW"
            with m.State("WPW"):
                m.d.sync += wp_rv.eq(0)
                with m.If(wp_cnt == 52):
                    m.d.sync += ss.eq(bitlen(m, wmax, 19, "blw") + 4)
                    m.next = "GATE"
            with m.State("GATE"):
                # acquisition gate (acq_min), then the candidate gate (aprx_fixed "candidate gate"): LTF SNR and
                # |CFO| plausibility before the L-SIG decode, so a candidate that fails never commits the receiver
                # to a frame (and never blanks the detector for the LENGTH of a garbage L-SIG)
                c_abs = Signal(17)
                m.d.comb += c_abs.eq(Mux(cfo20[15], -cfo20.as_signed(), cfo20.as_signed()))
                g_snr = (self.gate_snr != 0) & (snr_q.as_signed() < self.gate_snr.as_signed())
                g_cfo = (self.gate_cfo != 0) & (c_abs > Cat(C(0, 7), self.gate_cfo))
                with m.If(snr_q.as_signed() < self.acq_min.as_signed()):
                    m.d.sync += [busy.eq(t + 400), busy_ok.eq(1), weak.eq(weak + 1), busy_pre.eq(0)]
                    m.next = "IDLE"
                with m.Elif(g_snr):
                    m.d.sync += [busy.eq(t + 400), busy_ok.eq(1), snr_gated.eq(snr_gated + 1), busy_pre.eq(0)]
                    m.next = "IDLE"
                with m.Elif(g_cfo):
                    m.d.sync += [busy.eq(t + 400), busy_ok.eq(1), cfo_gated.eq(cfo_gated + 1), busy_pre.eq(0)]
                    m.next = "IDLE"
                with m.Else():
                    m.d.comb += vit.start.eq(1)
                    m.d.sync += [bs_mode.eq(BS_SIG), bpsc_c.eq(0), cr_c.eq(0), nsteps.eq(24),
                                 sym_off.eq(t1 + 144), sym_ph.eq(ph_t1 + (inc << 7) + (inc << 4)),
                                 sym_pol.eq(pol_tab[0]), sym_bank.eq(0), sym_ht.eq(0), sym_hold.eq(0),
                                 sym_slope.eq((e_sfo << 3) - e_sfo), sym_bpsc.eq(0), sym_ss.eq(ss)]
                    m.next = "SIGGO"
            with m.State("SIGGO"):
                m.d.comb += sym_go.eq(1)
                m.next = "SIGW"
            with m.State("SIGW"):
                with m.If(~sym_busy & ~sym_go & fed_all & ~bank_full.any()):
                    m.d.comb += vit.finish.eq(1)
                    m.next = "SIGV"
            with m.State("SIGV"):
                with m.If(vit.done):
                    m.next = "SIGP"
            with m.State("SIGP"):
                bits = bs_reg
                n_ = Cat(bits[3], bits[2], bits[1], bits[0])
                ln = bits[5:17]
                par = ~(bits[:18].xor())
                legal = Signal()
                m.d.comb += legal.eq(0)
                with m.Switch(n_):
                    for k_ in NIB_BPSC:
                        with m.Case(k_):
                            m.d.comb += legal.eq(1)
                ok = par & legal & ~bits[4] & ~bits[18:24].any() & (ln != 0)
                dbg(DBG_SIG, Cat(bits, ok))
                m.d.sync += [nib.eq(n_), length.eq(ln), clip_hdr.eq(clip_acc)]
                nd = Signal(8); bc = Signal(2); cc = Signal(2)
                with m.Switch(n_):
                    for k_ in NIB_BPSC:
                        with m.Case(k_):
                            m.d.comb += [nd.eq(NIB_NDBPS[k_]), bc.eq(BPSC_CODE[NIB_BPSC[k_]]), cc.eq(NIB_CR[k_])]
                m.d.sync += [mul_acc.eq(nd), bpsc_c.eq(bc), cr_c.eq(cc)]
                if capped:
                    above = Signal()
                    m.d.comb += above.eq(0)
                    with m.Switch(n_):
                        for k_ in NIB_BPSC:
                            if ax.NIB_RATE[k_] > self.max_rate:
                                with m.Case(k_):
                                    m.d.comb += above.eq(1)
                    m.d.sync += over.eq(above)
                with m.If(~ok):
                    m.d.sync += [busy.eq(t + 400), busy_ok.eq(1), sig_fails.eq(sig_fails + 1), busy_pre.eq(0)]
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += frames.eq(frames + 1)
                    m.next = "NS0"
            # nsym = ceil((22 + 8 length) / ndbps): restoring division
            with m.State("NS0"):
                m.d.sync += [e_prod.eq((length << 3) + 22 + mul_acc[:8] - 1), ra_q.eq(mul_acc[:8]), nsym.eq(0),
                             mul_k.eq(15), nsteps.eq((length << 3) + 22)]
                m.next = "NS1"
            with m.State("NS1"):
                dd = (ra_q << mul_k)
                with m.If(e_prod[:24] >= dd):
                    m.d.sync += [e_prod.eq(e_prod[:24] - dd), nsym.eq(nsym | (1 << mul_k))]
                m.d.sync += mul_k.eq(mul_k - 1)
                with m.If(mul_k == 0):
                    m.next = "NS2"
            with m.State("NS2"):
                e_ = t + i1 + 208 + (nsym << 6) + (nsym << 4)
                m.d.sync += [end.eq(e_), busy.eq(e_), busy_ok.eq(1), busy_pre.eq(0), ht.eq(0), ire.eq(0), iim.eq(0),
                             s_idx.eq(1), pol_i.eq(1), sym_ph.eq(sym_ph + (inc << 6) + (inc << 4)),
                             sym_slope.eq(sym_slope + (e_sfo << 2) + e_sfo), sym_off.eq(sym_off + 80),
                             sym_bpsc.eq(bpsc_c), bs_mode.eq(BS_DATA)]
                m.d.comb += [vit.start.eq(1), vit_bank1.eq(1)]
                m.d.sync += [hdr6.eq(0), dphase.eq(1)]
                if self.htsig:
                    # every frame starts with no HT-SIG fields: only 6 Mbit/s L-SIGs reach the HT test (HTW), so a
                    # frame at another rate would otherwise report the previous HT frame's word 3 and LENGTH
                    m.d.sync += [ht_w.eq(0), ht_len.eq(0)]
                with m.If(nib == 13):
                    m.next = "DGO"
                with m.Else():
                    m.d.sync += hdr_k.eq(0)
                    m.next = "HDR"
            with m.State("HDR"):
                hv = Array([Cat(C(0, 24)), Cat(C(0, 5), clip_hdr, ht, C(0, 1), length, nib),
                            Cat(snr_q, cfo20), Cat(rssi, self.gain)])
                ts0 = (((t + i1 - 192) << 1) + (t + i1 - 192) + self.ts_base)[:24]
                with m.If(hdr_k == 0):
                    emit(0, ts0)
                with m.Else():
                    emit(1, hv[hdr_k[:2]])
                m.d.sync += hdr_k.eq(hdr_k + 1)
                with m.If(hdr_k == 3):
                    with m.If(ht):
                        m.next = "HTEND"
                    if capped:
                        with m.Elif(over):
                            m.next = "OCEND"
                    with m.Elif(~hdr6):
                        m.next = "DGO"
                    with m.Else():
                        m.d.comb += set_full.eq(2)            # symbol 1 of a 6 Mbit/s frame (bank 1)
                        m.next = "DNEXT"
            with m.State("DGO"):
                b_ = s_idx[0]
                with m.If(~sym_busy & ~sym_go & ~bank_full.bit_select(b_, 1)):
                    m.d.sync += [sym_bank.eq(b_), sym_pol.eq(pol_tab[pol_i]),
                                 sym_ht.eq((s_idx == 1) & (nib == 13)), sym_hold.eq((s_idx == 1) & (nib == 13))]
                    m.next = "DGO2"
            with m.State("DGO2"):
                m.d.comb += sym_go.eq(1)
                with m.If(sym_hold):
                    m.next = "HTW"
                with m.Else():
                    m.next = "DNEXT"
            with m.State("HTW"):
                with m.If(~sym_busy & ~sym_go):
                    m.d.sync += [ht.eq(iim > (ire << 1)), hdr_k.eq(0), sym_ht.eq(0), sym_hold.eq(0), hdr6.eq(1)]
                    if self.htsig:
                        with m.If(iim > (ire << 1)):
                            m.next = "HS0"
                        with m.Else():
                            m.next = "HDR"
                    else:
                        m.next = "HDR"
            if self.htsig:
                # HT-SIG (IEEE Std 802.11-2024 19.3.9.4.3): symbols 1 and 2 again, demapped on the quadrature axis,
                # into banks 0 and 1, one terminated Viterbi pass of 48 steps at rate 1/2 (as L-SIG), the CRC-8
                # over bits 0-33; the receiver is busy until the frame's end anyway (no HT data decode)
                with m.State("HS0"):
                    m.d.comb += vit.start.eq(1)
                    m.d.sync += [bs_mode.eq(BS_SIG), hs_on.eq(1), bpsc_c.eq(0), cr_c.eq(0), nsteps.eq(48),
                                 sym_bpsc.eq(0), sym_q.eq(1), sym_bank.eq(0), sym_pol.eq(pol_tab[1])]
                    m.next = "HS1"
                with m.State("HS1"):
                    m.d.comb += sym_go.eq(1)
                    m.next = "HS2"
                with m.State("HS2"):
                    with m.If(~sym_busy & ~sym_go & ~bank_full[1]):
                        m.d.sync += [sym_bank.eq(1), sym_pol.eq(pol_tab[2]), sym_off.eq(sym_off + 80),
                                     sym_ph.eq(sym_ph + (inc << 6) + (inc << 4)),
                                     sym_slope.eq(sym_slope + (e_sfo << 2) + e_sfo)]
                        m.next = "HS3"
                with m.State("HS3"):
                    m.d.comb += sym_go.eq(1)
                    m.next = "HS4"
                with m.State("HS4"):
                    with m.If(~sym_busy & ~sym_go & fed_all & ~bank_full.any()):
                        m.d.comb += vit.finish.eq(1)
                        m.next = "HS5"
                with m.State("HS5"):
                    with m.If(vit.done):
                        m.next = "HS6"
                with m.State("HS6"):
                    hb = hs_reg
                    c = [C(1, 1)] * 8
                    for i in range(34):
                        fb = hb[i] ^ c[7]
                        c = [fb] + c[:7]
                        c[1] = c[1] ^ fb
                        c[2] = c[2] ^ fb
                    crc_ok = Cat(*[hb[34 + i] == ~c[7 - i] for i in range(8)]).all()
                    m.d.sync += [ht_w.eq(Cat(C(0, 6), hb[32:34], hb[24], hb[25], hb[30], hb[27], crc_ok, hb[31],
                                             hb[28:30], hb[7], hb[0:7])),
                                 ht_len.eq(Mux(crc_ok, hb[8:24], 0)), hs_on.eq(0), sym_q.eq(0)]
                    m.next = "HDR"
            with m.State("DNEXT"):
                with m.If(s_idx == nsym):
                    m.next = "DWAIT"
                with m.Else():
                    m.d.sync += [s_idx.eq(s_idx + 1), pol_i.eq(Mux(pol_i == 126, 0, pol_i + 1)),
                                 sym_ph.eq(sym_ph + (inc << 6) + (inc << 4)),
                                 sym_slope.eq(sym_slope + (e_sfo << 2) + e_sfo), sym_off.eq(sym_off + 80)]
                    m.next = "DGO"
            with m.State("DWAIT"):
                with m.If(~sym_busy & ~sym_go & fed_all):
                    m.d.comb += vit.finish.eq(1)
                    m.next = "DVIT"
            with m.State("DVIT"):
                with m.If(vit.done):
                    m.next = "DFLUSH"
            with m.State("DFLUSH"):
                with m.If(bs_k3 != 0):
                    with m.If(~trunc & (outf.level < self.out_depth - 3)):
                        emit(1, Mux(bs_k3 == 1, acc3[:8], acc3))
                    with m.Else():
                        m.d.sync += trunc.eq(1)
                m.next = "DEND"
            with m.State("DEND"):
                emit(1, ((end << 1) + end + self.ts_base)[:24])
                m.next = "EOF"
            with m.State("HTEND"):
                emit(1, ((end << 1) + end + self.ts_base)[:24])
                m.d.sync += [ht_cnt.eq(ht_cnt + 1), bs_nb.eq(0), fc0.eq(0), trunc.eq(0)]
                m.next = "EOF"
            if capped:
                with m.State("OCEND"):           # rate above max_rate: header, end timestamp, EOF, no bytes
                    emit(1, ((end << 1) + end + self.ts_base)[:24])
                    m.d.sync += [bs_nb.eq(0), fc0.eq(0), trunc.eq(0)]
                    m.next = "EOF"
            with m.State("EOF"):
                fok = (length >= 4) & (bs_crc == fx.CRC_MAGIC) & ~ht & ~ovf_frame
                if capped:
                    fok = fok & ~over
                hit = Signal(4)
                for k_ in range(4):
                    m.d.comb += hit[k_].eq(self.addr_ok[k_] & (self.addr[48 * k_:48 * k_ + 48] == a1))
                to_us = (length >= 10) & hit.any() & ~ht
                slot = Mux(hit[0], 0, Mux(hit[1], 1, Mux(hit[2], 2, 3)))
                group = (length >= 10) & a1[0] & ~ht
                if capped:
                    to_us = to_us & ~over
                    group = group & ~over
                ftype = fc0[2:4]; sub = fc0[4:8]
                q30 = fc1[:2] == 3
                qb = Mux(q30, qos30, qos24)
                qn = Mux(q30, 30, 24)
                pol_ = Mux(length > qn, qb[5:7], 3)
                tok = Signal()
                with m.Switch(ftype):
                    with m.Case(0):
                        m.d.comb += tok.eq(1)
                    with m.Case(1):
                        m.d.comb += tok.eq(sub == 10)
                    with m.Case(2):
                        m.d.comb += tok.eq(Mux(sub[3], pol_ == 0, 1))
                    with m.Case(3):
                        m.d.comb += tok.eq(0)
                ackr = fok & to_us & ~group & tok & (length >= 16)
                if self.csi:
                    m.d.comb += [csi.go.eq(1), csi.t_ltf.eq((t + t1)[:24]), csi.cfo20.eq(cfo20), csi.snr_q.eq(snr_q),
                                 csi.nib.eq(nib), csi.length.eq(length), csi.ht.eq(ht), csi.clip_hdr.eq(clip_hdr),
                                 csi.clip.eq(clip_acc), csi.csi_exp.eq(csi_exp), csi.msum.eq(csi_msum),
                                 csi.fcs_ok.eq(fok), csi.ovf.eq(ovf_frame)]
                    if self.htsig:
                        m.d.comb += [csi.ht_word.eq(ht_w), csi.ht_len.eq(ht_len)]
                emit(2, Cat(bs_nb, Cat(over, C(0, 1)) if capped else C(0, 2), Mux(to_us, slot, 0), ovf_frame, clip_acc, ht, trunc, group, ackr,
                            to_us, fok))
                m.d.sync += [rx_end_r.eq(1), dphase.eq(0)]
                m.d.sync += [self.rx_fcs_ok.eq(fok), self.rx_to_us.eq(to_us), self.rx_ack_req.eq(ackr),
                             self.rx_group.eq(group), self.rx_ra.eq(Mux(length >= 16, a2, 0)), self.rx_rate.eq(nib),
                             self.rx_end_ts.eq(((end << 1) + end + self.ts_base)[:24]),
                             self.rx_fc.eq(Cat(fc0, fc1)), self.rx_len.eq(length)]
                with m.If(fok):
                    m.d.sync += fcs_oks.eq(fcs_oks + 1)
                with m.If(trunc):
                    m.d.sync += trunc_cnt.eq(trunc_cnt + 1)
                with m.If(ovf_frame):
                    m.d.sync += ovf_cnt.eq(ovf_cnt + 1)
                m.next = "IDLE"
        if self.csi:
            with m.If(csi.h_rd):                 # after EOF: the symbol engine and the WP pass are idle
                m.d.comb += hr.addr.eq(csi.h_addr)
            m.d.comb += [csi.en.eq(self.csi_en), csi.chan.eq(self.csi_chan), csi.min_snr.eq(self.csi_min_snr),
                         csi.max_cfo.eq(self.csi_max_cfo), csi.lim_n.eq(self.csi_lim_n), csi.lim_w.eq(self.csi_lim_w),
                         csi.ts_base.eq(self.ts_base), csi.stat_bit.eq(self.yn[ax.STAT_PERIOD_BITS]),
                         csi.cnt_ovf.eq(ovf_cnt), csi.cnt_cand_drops.eq(self.cand_drops), csi.cnt_frames.eq(frames),
                         self.csi_word.eq(csi.word), self.csi_valid.eq(csi.valid), csi.ready.eq(self.csi_ready)]
        return m


class WifiApRx(wiring.Component):
    """The AP receiver with its front end, buffers and command decoder (module docstring)."""

    def __init__(self, block=fx.FLOOR_BLOCK, nblk=fx.FLOOR_NBLK, debug=False, ap_ports=False, opcode=CMD_AP,
                 source=SRC, csi=False, csi_opcode=ax.CSI_OPCODE, csi_source=ax.CSI_SRC, csi_en_reset=1,
                 rotator="cordic", max_rate=54, htsig=False):
        # Build options that trade sensitivity or rates for resources (APRX_NOTES "Build options"); the defaults
        # are the full receiver and their netlist is unchanged by the options' existence.
        # rotator: "cordic" (default) = one pipelined CORDIC for every rotation, angle and magnitude; "mult" = a
        # sine/cosine table in block RAM with a DSP complex multiplier for the rotations, a serial CORDIC for the
        # angles and an approximate magnitude for the timing argmax and the report's mean |H| (aprxrot.py): fewer
        # LUTs and flip-flops for 6 more DSP48 and one RAMB36, and receives within the sweep's resolution of the default.
        # max_rate: the highest legacy rate decoded (6 .. 54, default 54 = all eight). A frame above it is reported
        # (header words, end timestamp, EOF bit 12, no bytes) and the receiver stays busy for its air time; the
        # Viterbi decoder folds to fewer add-compare-selects per clock (aprx_fixed.VIT_ACS) and the demapper drops
        # the modulations above it.
        assert rotator in ax.ROTATORS, rotator
        assert max_rate in ax.MAX_RATES, max_rate
        self.rotator, self.max_rate = rotator, max_rate
        # htsig (needs csi): decode the two HT-SIG symbols of a frame the format test calls HT (a second Viterbi
        # pass of 48 steps; no HT data decode) and send MCS, bandwidth, STBC, short GI, FEC coding, aggregation,
        # smoothing, not sounding, Ness and the CRC-8 result in the report's word 3 (0 without), HT LENGTH as the
        # record's byte count when the CRC passes (APRX_NOTES "HT-SIG"). Off: the netlist is unchanged.
        assert csi or not htsig, "htsig needs csi=True"
        self.htsig = htsig
        # opcode: the command words' [31:24] this receiver answers; source: the 6-bit tag in [31:26] of its words.
        self.opcode, self.source = opcode, source
        # csi: channel-state reports (APRX_NOTES "Channel-state reports"): the former CSI receiver's records, built
        # from this receiver's LTF estimate, on csi_word/csi_valid/csi_ready (source csi_source, default 53),
        # configured by csi_opcode (default 0x40) with the CSI receiver's fields 3-6 (enable + label, record gate,
        # rate limiter, CFO gate); without ap_ports fields 0-2 also set this receiver's NCO and power gate, and the
        # receiver runs only while both enables (fields 3 [0] of opcode and of csi_opcode) are set, so a CSI host keeps
        # working unchanged; with ap_ports fields 0-2 are ignored and csi_opcode's enable only gates the reports.
        # csi_en_reset: that enable after reset (0 = held until the host enables it: a staged start-up).
        # Off: the netlist is unchanged.
        self.csi, self.csi_opcode, self.csi_source, self.csi_en_reset = csi, csi_opcode, csi_source, csi_en_reset
        # ap_ports (the access point, ap.py): the NCO increment, the SFO constant and the address table
        # are inputs (inc, sfo_k, addr, addr_ok; command fields 0, 1, 5, 7, 8, 9 are then ignored), and the shared
        # 20 MS/s stream comes out (y_i, y_q, y_stb: WifiFront's decimator output, for the DSSS receiver), with the
        # received frame's Frame Control and LENGTH beside the rx_end strobe (rx_fc, rx_len). Off: unchanged.
        self.block, self.nblk, self.debug, self.ap_ports = block, nblk, debug, ap_ports
        extra = {}
        if ap_ports:
            extra = {"inc": In(32), "sfo_k": In(16), "addr": In(4 * 48), "addr_ok": In(4),
                     "gate_snr": In(8), "gate_cfo": In(8),
                     "y_i": Out(signed(16)), "y_q": Out(signed(16)), "y_stb": Out(1),
                     "rx_fc": Out(16), "rx_len": Out(12)}
        if csi:
            extra.update({"csi_word": Out(32), "csi_valid": Out(1), "csi_ready": In(1), "csi_enabled": Out(1)})
        super().__init__({**extra,
            "i_in": In(signed(12)), "q_in": In(signed(12)), "stb_in": In(1), "now": In(24), "gain": In(8),
            "cmd": In(32), "cmd_stb": In(1),
            "word": Out(32), "valid": Out(1), "ready": In(1),
            "rx_end": Out(1), "rx_fcs_ok": Out(1), "rx_to_us": Out(1), "rx_ack_req": Out(1), "rx_group": Out(1),
            "rx_ra": Out(48), "rx_rate": Out(4), "rx_end_ts": Out(24),
            "cca": Out(1), "cca_ed": Out(1), "enabled": Out(1),
            "frames": Out(16), "fcs_oks": Out(16), "cand_drops": Out(16),
            "snr_gated": Out(16), "cfo_gated": Out(16),
            "dbg_stb": Out(1), "dbg_code": Out(8), "dbg_val": Out(signed(64)),
        })

    def elaborate(self, platform):
        m = Module()
        # the candidate gate (fields 11/12): off after reset, except for a receiver that is only there for its
        # channel-state reports (csi without ap_ports), which starts with the access point's values (ApMac's reset)
        # so that it reports the frames the access point's receiver would
        solo = self.csi and not self.ap_ports
        g_snr = Signal(8, init=(ax.AP_GATE_SNR_Q if solo else ax.GATE_SNR_Q) & 0xFF)
        g_cfo = Signal(8, init=ax.AP_GATE_CFO_Q if solo else ax.GATE_CFO_Q)
        inc = Signal(32, init=ax.Cfg().inc); inc_lo = Signal(16); k = Signal(8, init=ax.FLOOR_K)
        en = Signal(init=1); thr = Signal(3, init=ax.THR_SH); acq = Signal(8, init=ax.ACQ_MIN & 0xFF)
        sfo = Signal(16, init=ax.SFO_K_CH1); ed_m = Signal(8); ed_e = Signal(6)
        a_hold = Signal(32); addr = Signal(4 * 48); addr_ok = Signal(4); stat_now = Signal()
        m.d.sync += stat_now.eq(0)
        with m.If(self.cmd_stb & (self.cmd[24:32] == self.opcode)):
            v = self.cmd[0:20]
            with m.Switch(self.cmd[20:24]):
                with m.Case(0):
                    m.d.sync += inc_lo.eq(v[:16])
                with m.Case(1):
                    m.d.sync += inc.eq(Cat(inc_lo, v[:16]))
                with m.Case(2):
                    m.d.sync += k.eq(v[:8])
                with m.Case(3):
                    m.d.sync += [en.eq(v[0]), thr.eq(v[1:4])]
                with m.Case(4):
                    m.d.sync += acq.eq(v[:8])
                with m.Case(5):
                    m.d.sync += sfo.eq(v[:16])
                with m.Case(6):
                    m.d.sync += [ed_m.eq(v[:8]), ed_e.eq(v[8:14])]
                with m.Case(7):
                    m.d.sync += a_hold[:16].eq(v[:16])
                with m.Case(8):
                    m.d.sync += a_hold[16:32].eq(v[:16])
                with m.Case(9):
                    for s_ in range(4):
                        with m.If(self.cmd[18:20] == s_):
                            m.d.sync += [addr[48 * s_:48 * s_ + 48].eq(Cat(a_hold, v[:16])), addr_ok[s_].eq(v[16])]
                with m.Case(10):
                    m.d.sync += stat_now.eq(1)
                with m.Case(11):
                    m.d.sync += g_snr.eq(v[:8])
                with m.Case(12):
                    m.d.sync += g_cfo.eq(v[:8])
        run = en
        if self.csi:
            # the CSI receiver's command fields (wifirx.py): reset values fixed.py's, label CHAN_DEFAULT
            c_en = Signal(init=self.csi_en_reset); c_chan = Signal(3, init=1)
            c_snr = Signal(8, init=fx.MIN_SNR_Q & 0xFF); c_cfo = Signal(8, init=fx.MAX_CFO_Q)
            c_limn = Signal(8, init=fx.LIM_N); c_limw = Signal(5, init=fx.LIM_W)
            with m.If(self.cmd_stb & (self.cmd[24:32] == self.csi_opcode)):
                v = self.cmd[0:16]
                with m.Switch(self.cmd[20:24]):
                    if not self.ap_ports:
                        with m.Case(0):
                            m.d.sync += inc_lo.eq(v)
                        with m.Case(1):
                            m.d.sync += inc.eq(Cat(inc_lo, v))
                        with m.Case(2):
                            m.d.sync += k.eq(v[:8])
                    with m.Case(3):
                        m.d.sync += [c_en.eq(v[0]), c_chan.eq(v[1:4])]
                    with m.Case(4):
                        m.d.sync += c_snr.eq(v[:8])
                    with m.Case(5):
                        m.d.sync += [c_limn.eq(v[:8]), c_limw.eq(v[8:13])]
                    with m.Case(6):
                        m.d.sync += c_cfo.eq(v[:8])
            if not self.ap_ports:
                run = Signal()
                m.d.comb += run.eq(en & c_en)
        core = _Core(self.block, self.nblk, self.debug, self.source, self.csi, self.csi_source, self.rotator,
                     self.max_rate, self.htsig)
        m.submodules.core = ResetInserter(~run)(core)
        if self.csi:
            m.d.comb += [core.csi_en.eq(c_en), core.csi_chan.eq(c_chan), core.csi_min_snr.eq(c_snr),
                         core.csi_max_cfo.eq(c_cfo), core.csi_lim_n.eq(c_limn), core.csi_lim_w.eq(c_limw),
                         self.csi_word.eq(core.csi_word), self.csi_valid.eq(core.csi_valid & run),
                         core.csi_ready.eq(self.csi_ready), self.csi_enabled.eq(c_en & run)]
        if self.ap_ports:
            inc, sfo, addr, addr_ok = self.inc, self.sfo_k, self.addr, self.addr_ok
            g_snr, g_cfo = self.gate_snr, self.gate_cfo
            m.d.comb += [self.y_i.eq(core.y_i), self.y_q.eq(core.y_q), self.y_stb.eq(core.y_stb & run),
                         self.rx_fc.eq(core.rx_fc), self.rx_len.eq(core.rx_len)]
        m.d.comb += [
            core.i_in.eq(self.i_in), core.q_in.eq(self.q_in), core.stb_in.eq(self.stb_in & run), core.now.eq(self.now),
            core.inc.eq(inc), core.floor_k.eq(k), core.thr_sh.eq(thr), core.acq_min.eq(acq), core.sfo_k.eq(sfo),
            core.gain.eq(self.gain), core.addr.eq(addr), core.addr_ok.eq(addr_ok), core.stat_now.eq(stat_now),
            core.ed_m.eq(ed_m), core.ed_e.eq(ed_e), core.gate_snr.eq(g_snr), core.gate_cfo.eq(g_cfo),
            self.snr_gated.eq(core.snr_gated), self.cfo_gated.eq(core.cfo_gated),
            self.word.eq(core.word), self.valid.eq(core.valid & run), core.ready.eq(self.ready),
            self.rx_end.eq(core.rx_end & run), self.rx_fcs_ok.eq(core.rx_fcs_ok), self.rx_to_us.eq(core.rx_to_us),
            self.rx_ack_req.eq(core.rx_ack_req), self.rx_group.eq(core.rx_group), self.rx_ra.eq(core.rx_ra),
            self.rx_rate.eq(core.rx_rate), self.rx_end_ts.eq(core.rx_end_ts),
            self.cca.eq(core.cca & run), self.cca_ed.eq(core.cca_ed & run), self.enabled.eq(run),
            self.frames.eq(core.frames), self.fcs_oks.eq(core.fcs_oks), self.cand_drops.eq(core.cand_drops),
            self.dbg_stb.eq(core.dbg_stb), self.dbg_code.eq(core.dbg_code), self.dbg_val.eq(core.dbg_val),
        ]
        return m


class _Core(Elaboratable):
    def __init__(self, block, nblk, debug, source=SRC, csi=False, csi_source=ax.CSI_SRC, rotator="cordic",
                 max_rate=54, htsig=False):
        self.block, self.nblk, self.debug, self.source = block, nblk, debug, source
        self.rotator, self.max_rate, self.htsig = rotator, max_rate, htsig
        self.csi, self.csi_source = csi, csi_source
        if csi:
            for n, w in (("csi_word", 32), ("csi_valid", 1), ("csi_ready", 1), ("csi_en", 1), ("csi_chan", 3),
                         ("csi_min_snr", 8), ("csi_max_cfo", 8), ("csi_lim_n", 8), ("csi_lim_w", 5)):
                setattr(self, n, Signal(w, name=n))
        for n, w in (("i_in", signed(12)), ("q_in", signed(12)), ("stb_in", 1), ("now", 24), ("inc", 32),
                     ("floor_k", 8), ("thr_sh", 3), ("acq_min", 8), ("sfo_k", 16), ("gain", 8), ("addr", 192),
                     ("addr_ok", 4), ("stat_now", 1), ("ed_m", 8), ("ed_e", 6), ("word", 32), ("valid", 1),
                     ("ready", 1), ("rx_end", 1), ("rx_fcs_ok", 1), ("rx_to_us", 1), ("rx_ack_req", 1),
                     ("rx_group", 1), ("rx_ra", 48), ("rx_rate", 4), ("rx_end_ts", 24), ("cca", 1), ("cca_ed", 1),
                     ("frames", 16), ("fcs_oks", 16), ("cand_drops", 16), ("dbg_stb", 1), ("dbg_code", 8),
                     ("dbg_val", signed(64)), ("y_i", signed(16)), ("y_q", signed(16)), ("y_stb", 1),
                     ("rx_fc", 16), ("rx_len", 12), ("gate_snr", 8), ("gate_cfo", 8), ("snr_gated", 16),
                     ("cfo_gated", 16)):
            setattr(self, n, Signal(w, name=n))

    def elaborate(self, platform):
        m = Module()
        m.submodules.front = fr = WifiFront(self.block, self.nblk, thr_port=True)
        opt = {}
        if self.rotator != "cordic" or self.max_rate != 54:
            opt = dict(rotator=self.rotator, max_rate=self.max_rate)
        if self.csi:
            if self.htsig:
                opt = dict(opt, htsig=True)
            m.submodules.proc = pr = ApProc(debug=self.debug, source=self.source, csi=True, csi_source=self.csi_source,
                                            **opt)
            m.d.comb += [pr.csi_en.eq(self.csi_en), pr.csi_chan.eq(self.csi_chan), pr.csi_min_snr.eq(self.csi_min_snr),
                         pr.csi_max_cfo.eq(self.csi_max_cfo), pr.csi_lim_n.eq(self.csi_lim_n),
                         pr.csi_lim_w.eq(self.csi_lim_w), self.csi_word.eq(pr.csi_word),
                         self.csi_valid.eq(pr.csi_valid), pr.csi_ready.eq(self.csi_ready)]
        else:
            m.submodules.proc = pr = ApProc(debug=self.debug, source=self.source, **opt)
        m.submodules.sb = sb = memory.Memory(shape=32, depth=BUFN, init=[])
        sbw = sb.write_port(); sbr = sb.read_port()
        m.submodules.rail = rl = memory.Memory(shape=1, depth=BUFN, init=[])
        rlw = rl.write_port(); rlr = rl.read_port()
        # rail bits per 20 MS/s index (fixed.rails: |v| >= 2047 on either rail among inputs 3N .. 3N + 2)
        ph3 = Signal(2); racc = Signal(); rn = Signal(IDX)
        hit = (self.i_in >= fx.RAIL) | (self.i_in <= -fx.RAIL) | (self.q_in >= fx.RAIL) | (self.q_in <= -fx.RAIL)
        m.d.comb += [rlw.en.eq(0), rlw.addr.eq(rn[:BUF]), rlw.data.eq(racc | hit)]
        with m.If(self.stb_in):
            with m.If(ph3 == 2):
                m.d.comb += rlw.en.eq(1)
                m.d.sync += [ph3.eq(0), racc.eq(0), rn.eq(rn + 1)]
            with m.Else():
                m.d.sync += [ph3.eq(ph3 + 1), racc.eq(racc | hit)]
        m.d.comb += [
            fr.i_in.eq(self.i_in), fr.q_in.eq(self.q_in), fr.stb_in.eq(self.stb_in), fr.inc.eq(self.inc),
            fr.floor_k.eq(self.floor_k), fr.thr_sh.eq(self.thr_sh), fr.cand_ready.eq(pr.cand_ready),
            sbw.addr.eq(fr.sb_addr[:BUF]), sbw.data.eq(fr.sb_data), sbw.en.eq(fr.sb_en),
            pr.cand.eq(fr.cand), pr.cand_valid.eq(fr.cand_valid), pr.cand_drops.eq(fr.cand_drops),
            pr.yn.eq(fr.yn), pr.rn.eq(rn),
            sbr.addr.eq(pr.sb_raddr), pr.sb_rdata.eq(sbr.data), rlr.addr.eq(pr.sb_raddr), pr.rail_rdata.eq(rlr.data),
            pr.gain.eq(self.gain), pr.acq_min.eq(self.acq_min), pr.sfo_k.eq(self.sfo_k), pr.addr.eq(self.addr),
            pr.addr_ok.eq(self.addr_ok), pr.stat_now.eq(self.stat_now),
            pr.gate_snr.eq(self.gate_snr), pr.gate_cfo.eq(self.gate_cfo),
            self.snr_gated.eq(pr.snr_gated), self.cfo_gated.eq(pr.cfo_gated),
            self.word.eq(pr.word), self.valid.eq(pr.valid), pr.ready.eq(self.ready),
            self.rx_end.eq(pr.rx_end), self.rx_fcs_ok.eq(pr.rx_fcs_ok), self.rx_to_us.eq(pr.rx_to_us),
            self.rx_ack_req.eq(pr.rx_ack_req), self.rx_group.eq(pr.rx_group), self.rx_ra.eq(pr.rx_ra),
            self.rx_rate.eq(pr.rx_rate), self.rx_end_ts.eq(pr.rx_end_ts),
            self.frames.eq(pr.frames), self.fcs_oks.eq(pr.fcs_oks), self.cand_drops.eq(fr.cand_drops),
            self.dbg_stb.eq(pr.dbg_stb), self.dbg_code.eq(pr.dbg_code), self.dbg_val.eq(pr.dbg_val),
            self.y_i.eq(fr.y_i), self.y_q.eq(fr.y_q), self.y_stb.eq(fr.y_stb),
            self.rx_fc.eq(pr.rx_fc), self.rx_len.eq(pr.rx_len),
        ]
        # energy detect: P_48 > mantissa << exponent (0 = off)
        ed = Signal()
        with m.If(fr.p_stb):
            m.d.sync += ed.eq((self.ed_m != 0) & (fr.p_now > (self.ed_m << self.ed_e)))
        m.d.comb += [self.cca_ed.eq(ed), self.cca.eq(ed | pr.busy_pre)]
        base = Signal(24); got = Signal()
        with m.If(self.stb_in & ~got):
            m.d.sync += [base.eq(self.now), got.eq(1)]
        m.d.comb += pr.ts_base.eq(base)
        return m
