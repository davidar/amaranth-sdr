r"""WifiAp: the 802.11g access-point PHY in gateware .

One block binding the AP's receivers and transmitters to a small real-time MAC:

    60 MS/s window --> WifiApRx (OFDM, all legacy rates; its WifiFront = the shared mixer + /3 decimator)
                         |  y (20 MS/s) --> DsssRx (1/2 Mbit/s, CCK headers)
                         v
                       ApMac: channel / address / timing registers (opcode 0x45), ACK responder (SIFS timer),
                              CSMA/CA for host frames, 2-frame TX buffer (opcodes 0x46/0x47), TSF, ACK wait,
                              TX results + DSSS frames + counters as source-50 words
                         |
                       WifiTx (OFDM, ACK fast path, beacon TSF insertion) | DsssTx (1/2 Mbit/s, ACK fast path)
                         --> o_i/o_q/tx_active (to the DAC mux) ; ack_req/frm_req <-> the host design's TX arbiter

Everything runs in one 120 MHz domain on its 60 MS/s strobe and 24-bit `now`, so the ACK can be scheduled to
the sample: T = (end of the received frame, in `now` units) + D (+ trim). The receivers give that end directly
(WifiApRx rx_end_ts) or as a 20 MS/s index (DsssRx ev_n), which ApMac maps to `now` through the last y strobe.

Commands (32-bit command words, [31:24] opcode; the opcodes are constructor parameters, defaults shown):
  0x45 CMD_WIFI_AP, [23:20] field, [19:0] value:
     0  NCO increment [15:0] (held)          1  NCO increment [31:16]: the channel (RX mixer and both TX NCOs) changes
     2  address bytes 0, 1 (held)            3  address bytes 2, 3 (held)
     4  [19:18] slot, [16] valid, [15:0] bytes 4, 5: the slot takes the held address. Slot 0 = the AP's own MAC/BSSID
        (the DSSS receiver's RA, the ACK-wait match); any valid slot is "to us" for the OFDM receiver and gets ACKs
     5  control [5:0] (reset 0x3F): [0] OFDM ACKs, [1] DSSS ACKs, [2] DSSS receiver, [3] host TX, [4] CSMA (0: a
        committed frame goes as soon as the chain is free), [5] blank the DSSS receiver during our own TX
     6  SIFS trim, OFDM ACK, signed [15:0] in 60 MS/s samples (added to D_OFDM)
     7  SIFS trim, DSSS ACK, signed [15:0] samples (added to D_DSSS)
     8  CW [9:0] (reset 15): backoff = (LFSR & CW) slots, so CW should be 2^k - 1
     9  [7:0] DIFS in us (reset 28), [15:8] slot in us (reset 9)
     10 ACK wait [11:0] in us after our frame's last sample (reset 150)
     11 maximum deferral [15:0] in 1024 us units (reset 100; 0 = for ever): then the frame's result is CCA_FAIL
     12 TSF shift-in: hold = hold << 20 | value          13 TSF = hold (the counter jumps)
     14 SFO constant [15:0] for the OFDM receiver (reset: Wi-Fi channel 8)
     15 [19:16] sub: 0 status record now; 1 OFDM candidate gate, SNR half [7:0] (minimum LTF SNR, signed, 0.25 dB,
        reset 24 = 6 dB, 0 = off); 2 OFDM candidate gate, CFO half [7:0] (maximum |CFO|, 2.56 kHz units, reset 49 =
        125.44 kHz, 0 = off). The gate is tested before L-SIG (aprx.py): a candidate that fails is dropped (busy
        20 us) instead of committing the receiver to a garbage frame; counters in source 52's status record
  0x46 CMD_WIFI_TXD [23:0]: three octets of the frame being filled (first in [7:0])
  0x47 CMD_WIFI_TXH, [23:20] field, [19:0] value:
     0  start a frame: [11:0] MPDU length without FCS, [15:12] rate (0-7 = 6..54 OFDM, 8 = DSSS 1, 9 = DSSS 2 long,
        10 = DSSS 2 short), [16] needs ACK (wait for one after the frame), [17] TSF insertion (octets 24-31 get the
        timestamp; OFDM only: beacons and probe responses), [18] timed (not before TSF[31:0] >= T), [19] no CSMA
     1  [7:0] tag (comes back in the result)     2  T [19:0]      3  T [31:20] in [11:0]
     15 commit: the frame enters the queue (two buffers of 3072 octets; a third frame is refused)
With WifiAp(csi=True) the OFDM receiver's channel-state reports (source 53, opcode 0x40: aprx.py, APRX_NOTES
"Channel-state reports") follow on the same word stream, after the receiver's and ApMac's words.
Words, source 50 (SRC_WAP; source 52 stays the OFDM receiver's frame words, aprx.py):
  DSSS frame: kind 0 start (`now` at the PLCP's end of the SFD window), kind 1 header [23:22] rate (0 1, 1 2, 2 5.5,
  3 11 Mbit/s), [21] short, [20] CCK (rate 5.5 or 11), [19:8] PSDU octets, [7:0] power (log2 of |y| x 8), kind 1
  octets (three per word, first in [7:0]; none for a CCK frame the receiver does not decode), kind 1 end (`now`),
  kind 2 EOF [23] FCS ok, [22] RA = slot 0, [21] ACK requested, [20] CCK header only (PSDU not decoded), [19] lost,
  [18] truncated, [11:0] octets sent.
  kind 3 [23:20] type: 0 TX result [19:12] tag, [11:8] status (ST_*), [7:0] deferrals (saturating);
                       1 TSF at the frame's start [19:0]; 2 [11:0] TSF [31:20], [15:12] rate code
                       3 counter [19:16] index (COUNTERS), [15:0] value (16 bits, wrapping)
                       4/5/6 TSF [19:0] / [39:20] / [59:40] and 7/8 now [19:0] / [23:20], latched together
  A status record (16 counter words then types 4-8) comes every 2^22 strobes (70 ms) and on field 15.
TX arbiter handshakes: ack_req (the ACK, held until grant or deny) and frm_req (a host frame, now or never); `hold` is
high from the grant until the frame (or ACK) is finished, and the host design keeps its transmit chain busy for as long.

Implemented from IEEE Std 802.11-2024: timing rules from clause 10 (DCF, SIFS, ACK procedure), 17 (OFDM) and
15/16 (DSSS).
"""
from amaranth import *
from amaranth.lib import wiring, memory, fifo
from amaranth.lib.wiring import In, Out

from . import fixed as fx

SRC_WAP = 50
CMD_WIFI_AP, CMD_WIFI_TXD, CMD_WIFI_TXH = 0x45, 0x46, 0x47
CTL_ACK_OFDM, CTL_ACK_DSSS, CTL_DSSS_RX, CTL_TX, CTL_CSMA, CTL_BLANK = 1, 2, 4, 8, 16, 32
CTL_DEFAULT = 0x3F
LO_MHZ = 2429
CHANNEL_DEFAULT = 8                       # 2447 MHz (with the LO at 2429 MHz: clear of 802.15.4 ch 13 and BLE 37/38)


def channel_mhz(ch):
    return 2484 if ch == 14 else 2407 + 5 * ch


def inc_for_channel(ch, lo_mhz=LO_MHZ):
    return fx.inc_for((channel_mhz(ch) - lo_mhz) * 1e6)


def sfo_for_channel(ch):
    return int(round(5e6 / (channel_mhz(ch) * 1e6) * (1 << 24)))


INC_DEFAULT = inc_for_channel(CHANNEL_DEFAULT)
SFO_DEFAULT = sfo_for_channel(CHANNEL_DEFAULT)
CW_DEFAULT, DIFS_DEFAULT, SLOT_DEFAULT, ACKW_DEFAULT, MAXDEF_DEFAULT = 15, 28, 9, 150, 100
# OFDM candidate gate (aprx.py fields 11/12, aprx_fixed "candidate gate"), set through field 15 sub 1 / 2: the CSI
# receiver's record-gate values (WIFI_NOTES): LTF SNR >= 6 dB and |CFO| <= 125.44 kHz, tested before L-SIG
GATE_SNR_DEFAULT = 24                     # 0.25 dB units, signed; 0 = off
GATE_CFO_DEFAULT = 49                     # 2.56 kHz units; 0 = off
GATE_SUB_STATUS, GATE_SUB_SNR, GATE_SUB_CFO = 0, 1, 2

# SIFS: the ACK's first sample at the antenna 16.15 us (OFDM: aSIFSTime 10 + aSignalExtension 6, centre of the
# measured 16.0-16.3 us window of real stations) or its first chip 10.0 us (DSSS, no extension) after the received
# frame's last sample at the antenna. The radio outside the block adds RADIO_EXTRA (87 samples receive +
# transmit, measured by loopback on one AD9361 board), so at the block's ports the gap is the target less 87. D_* turn the receivers'
# end stamps into the TX start strobe; they are calibrated in simulation (test_ap.py measures the port-to-port gap
# for every rate and length class) so that the port gap is SIFS_*_PORT.
RADIO_EXTRA = 87
SIFS_OFDM_AIR = 969                       # 16.15 us
SIFS_DSSS_AIR = 600                       # 10.0 us to the first chip
SIFS_OFDM_PORT = SIFS_OFDM_AIR - RADIO_EXTRA      # 882
SIFS_DSSS_PORT = SIFS_DSSS_AIR - RADIO_EXTRA      # 513
D_OFDM = 837                              # rx_end_ts -> WifiTx start strobe (port gap SIFS_OFDM_PORT; test_ap.py)
D_DSSS = 425                              # DSSS end (mapped ev_n) -> DsssTx start strobe (first chip at SIFS_DSSS_PORT)

ST_SENT, ST_ACKED, ST_NOACK, ST_CCA_FAIL, ST_LATE, ST_UNDERRUN, ST_REFUSED, ST_CANCELLED = range(8)
STATUS = ["sent", "acked", "no-ack", "cca-fail", "late", "underrun", "refused", "cancelled"]
COUNTERS = ["ofdm_frames", "ofdm_fcs_ok", "dsss_frames", "dsss_fcs_ok", "acks_ofdm", "acks_dsss", "acks_late",
            "acks_lost", "tx_sent", "tx_acked", "tx_noack", "tx_cca_fail", "cca_busy_64us", "rx_words_dropped",
            "tx_refused", "dsss_cck"]
RATE_DSSS1, RATE_DSSS2, RATE_DSSS2S = 8, 9, 10
F_NEEDS_ACK, F_TSF, F_TIMED, F_NO_CSMA = 1, 2, 4, 8
BANK_ENTRIES = 1024                       # 24-bit entries: 3072 octets per buffer
STATUS_PERIOD_LOG2 = 22
WACK_WAIT = 960                           # clocks (8 us) a Wi-Fi ACK may wait for the chain (TxArb max_wait)


def _sx(v, w=24):
    return v[:w].as_signed()


class ApMac(wiring.Component):
    """The AP's real-time MAC (module docstring): registers, ACK responder, CSMA/CA, TX buffer, TSF, words.
    Pure control: the receivers' events in, the transmitters' arm ports out. Testable alone (test_ap.py)."""

    def __init__(self, d_ofdm=D_OFDM, d_dsss=D_DSSS, status_log2=STATUS_PERIOD_LOG2, dfifo_depth=512,
                 opcodes=(CMD_WIFI_AP, CMD_WIFI_TXD, CMD_WIFI_TXH), source=SRC_WAP, beacon_pifs=False):
        # opcodes: the command words' [31:24] for the registers, TX data and TX header; source: the 6-bit tag in
        # [31:26] of the words this block emits.
        # beacon_pifs: a beacon (a frame with TSF insertion AND a start time, and no ACK wanted) waits PIFS = DIFS
        # - one slot (= SIFS + slot) of idle medium and no random backoff (IEEE Std 802.11-2024 10.3.2.3.4 lists a
        # Beacon frame among the PIFS users). Frames go in commit order as before: a frame committed ahead of the
        # beacon still goes first. Off: netlist unchanged (DIFS + backoff for every frame).
        self.beacon_pifs = beacon_pifs
        self.d_ofdm, self.d_dsss, self.status_log2, self.dfifo_depth = d_ofdm, d_dsss, status_log2, dfifo_depth
        self.opcodes, self.source = tuple(opcodes), source
        super().__init__({
            "stb": In(1), "now": In(24), "cmd": In(32), "cmd_stb": In(1),
            # OFDM receiver (WifiApRx)
            "o_end": In(1), "o_fcs_ok": In(1), "o_to_us": In(1), "o_ack_req": In(1), "o_ra": In(48),
            "o_end_ts": In(24), "o_fc": In(16), "o_len": In(12), "o_cca": In(1),
            "o_frames": In(16), "o_fcs_oks": In(16),
            # DSSS receiver (DsssRx) and the shared y stream
            "y_i": In(signed(16)), "y_q": In(signed(16)), "y_stb": In(1), "d_n": In(24), "d_ev_n": In(24),
            "d_busy": In(1), "d_rx_start": In(1), "d_rate": In(2), "d_short": In(1), "d_nbytes": In(12),
            "d_byte_stb": In(1), "d_byte": In(8), "d_rx_end": In(1), "d_fcs_ok": In(1), "d_ra_match": In(1),
            "d_ack": In(1), "d_cck": In(1), "d_lost": In(1), "d_ack_req": In(1), "d_ack_ra": In(48),
            "d_ack_dur": In(16), "d_frames": In(16), "d_fcs_oks": In(16),
            # medium: the host design's other transmitters (ext_busy) and its tx_active
            "ext_busy": In(1), "tx_any": In(1),
            # TxArb
            "ack_req": Out(1), "ack_grant": In(1), "ack_deny": In(1),
            "frm_req": Out(1), "frm_grant": In(1), "frm_deny": In(1), "hold": Out(1),
            # WifiTx
            "ot_arm": Out(1), "ot_rate": Out(3), "ot_length": Out(12), "ot_tsf_mode": Out(1), "ot_ack": Out(1),
            "ot_ack_ra": Out(48), "ot_at_en": Out(1), "ot_start_at": Out(24),
            "ot_byte": Out(8), "ot_byte_valid": Out(1), "ot_byte_ready": In(1),
            "ot_busy": In(1), "ot_started": In(1), "ot_status": In(3), "ot_status_stb": In(1),
            # DsssTx
            "dt_arm": Out(1), "dt_rate": Out(1), "dt_short": Out(1), "dt_length": Out(12), "dt_ack": Out(1),
            "dt_ack_ra": Out(48), "dt_ack_dur": Out(16), "dt_at_en": Out(1), "dt_start_at": Out(24),
            "dt_byte_valid": Out(1), "dt_byte_ready": In(1),
            "dt_busy": In(1), "dt_started": In(1), "dt_status": In(3), "dt_status_stb": In(1),
            # configuration out
            "inc": Out(32, init=INC_DEFAULT), "sfo_k": Out(16, init=SFO_DEFAULT), "addr": Out(4 * 48),
            "addr_ok": Out(4), "mac0": Out(48), "tsf": Out(64), "dsss_en": Out(1), "dsss_blank": Out(1),
            "gate_snr": Out(8, init=GATE_SNR_DEFAULT), "gate_cfo": Out(8, init=GATE_CFO_DEFAULT),
            # words (valid/ready)
            "word": Out(32), "valid": Out(1), "ready": In(1),
            # observation (tests, debug)
            "tx_state": Out(4), "ack_state": Out(2),
        })

    def elaborate(self, platform):
        m = Module()
        cmd, op = self.cmd, self.cmd[24:32]
        fld, val = self.cmd[20:24], self.cmd[0:20]
        op_ap, op_txd, op_txh = self.opcodes
        is_ap = self.cmd_stb & (op == op_ap)
        is_txd = self.cmd_stb & (op == op_txd)
        is_txh = self.cmd_stb & (op == op_txh)

        # ------------------------------------------------------------------ registers (0x45)
        inc_lo = Signal(16); a_hold = Signal(32)
        ctl = Signal(6, init=CTL_DEFAULT)
        trim_o = Signal(signed(16)); trim_d = Signal(signed(16))
        cw = Signal(10, init=CW_DEFAULT); difs = Signal(8, init=DIFS_DEFAULT); slot_us = Signal(8, init=SLOT_DEFAULT)
        ackw = Signal(12, init=ACKW_DEFAULT); maxdef = Signal(16, init=MAXDEF_DEFAULT)
        tsf_hold = Signal(64); tsf = Signal(64); tsf_load = Signal()
        stat_now = Signal()
        m.d.sync += [stat_now.eq(0), tsf_load.eq(0)]
        with m.If(is_ap):
            with m.Switch(fld):
                with m.Case(0): m.d.sync += inc_lo.eq(val[:16])
                with m.Case(1): m.d.sync += self.inc.eq(Cat(inc_lo, val[:16]))
                with m.Case(2): m.d.sync += a_hold[:16].eq(val[:16])
                with m.Case(3): m.d.sync += a_hold[16:].eq(val[:16])
                with m.Case(4):
                    for s_ in range(4):
                        with m.If(val[18:20] == s_):
                            m.d.sync += [self.addr[48 * s_:48 * s_ + 48].eq(Cat(a_hold, val[:16])),
                                         self.addr_ok[s_].eq(val[16])]
                with m.Case(5): m.d.sync += ctl.eq(val[:6])
                with m.Case(6): m.d.sync += trim_o.eq(val[:16])
                with m.Case(7): m.d.sync += trim_d.eq(val[:16])
                with m.Case(8): m.d.sync += cw.eq(val[:10])
                with m.Case(9): m.d.sync += [difs.eq(val[:8]), slot_us.eq(val[8:16])]
                with m.Case(10): m.d.sync += ackw.eq(val[:12])
                with m.Case(11): m.d.sync += maxdef.eq(val[:16])
                with m.Case(12): m.d.sync += tsf_hold.eq(Cat(val, tsf_hold[:44]))
                with m.Case(13): m.d.sync += tsf_load.eq(1)
                with m.Case(14): m.d.sync += self.sfo_k.eq(val[:16])
                with m.Case(15):
                    with m.Switch(val[16:20]):
                        with m.Case(0): m.d.sync += stat_now.eq(1)
                        with m.Case(1): m.d.sync += self.gate_snr.eq(val[:8])
                        with m.Case(2): m.d.sync += self.gate_cfo.eq(val[:8])
        m.d.comb += [self.mac0.eq(self.addr[:48]), self.dsss_en.eq(ctl[2]), self.tsf.eq(tsf)]
        m.d.sync += self.dsss_blank.eq(ctl[5] & self.tx_any)

        # ------------------------------------------------------------------ TSF: 1 us from the 60 MS/s strobe
        div = Signal(6); us = Signal()
        m.d.comb += us.eq(self.stb & (div == 59))
        with m.If(self.stb):
            m.d.sync += div.eq(Mux(div == 59, 0, div + 1))
        with m.If(tsf_load):
            m.d.sync += tsf.eq(tsf_hold)
        with m.Elif(us):
            m.d.sync += tsf.eq(tsf + 1)

        lfsr = Signal(16, init=0xACE1)          # x^16 + x^14 + x^13 + x^11 + 1 (Galois), free-running
        m.d.sync += lfsr.eq(Mux(lfsr[0], (lfsr >> 1) ^ 0xB400, lfsr >> 1))

        # ------------------------------------------------------------------ y index -> now (DSSS events)
        y_idx = Signal(24); y_now = Signal(24)
        with m.If(self.y_stb):
            m.d.sync += [y_idx.eq(self.d_n), y_now.eq(self.now)]

        def ev_now(n):
            dn = Signal(24, name="dn"); r = Signal(24, name="evn")
            m.d.comb += [dn.eq(y_idx - n), r.eq(y_now - (dn << 1) - dn)]
            return r
        d_ev_now = ev_now(self.d_ev_n)

        # ------------------------------------------------------------------ counters
        cnt = {k: Signal(16, name="c_" + k) for k in COUNTERS}

        def bump(k):
            return cnt[k].eq(cnt[k] + 1)
        m.d.comb += [cnt["ofdm_frames"].eq(self.o_frames), cnt["ofdm_fcs_ok"].eq(self.o_fcs_oks),
                     cnt["dsss_frames"].eq(self.d_frames), cnt["dsss_fcs_ok"].eq(self.d_fcs_oks)]
        busy_rx = Signal()
        m.d.comb += busy_rx.eq(self.o_cca | self.d_busy)
        busy_us = Signal(6)
        with m.If(us & busy_rx):
            m.d.sync += busy_us.eq(busy_us + 1)
            with m.If(busy_us == 63):
                m.d.sync += bump("cca_busy_64us")

        # ------------------------------------------------------------------ result queue
        rq = m.submodules.rq = fifo.SyncFIFO(width=8 + 4 + 8 + 32 + 4, depth=4)
        r_tag = Signal(8); r_st = Signal(4); r_def = Signal(8); r_tsf = Signal(32); r_rate = Signal(4)
        m.d.comb += rq.w_data.eq(Cat(r_tag, r_st, r_def, r_tsf, r_rate))
        r_push = Signal()
        m.d.comb += rq.w_en.eq(r_push)

        # ------------------------------------------------------------------ TX buffer: 2 banks of 1024 x 24 bits
        buf = m.submodules.buf = memory.Memory(shape=24, depth=2 * BANK_ENTRIES, init=[])
        bw = buf.write_port(); br = buf.read_port()
        fbank = Signal(); filling = Signal(); f_drop = Signal(); wp = Signal(11)
        b_ready = Signal(2)
        b_len = [Signal(12, name=f"b_len{k}") for k in range(2)]
        b_rate = [Signal(4, name=f"b_rate{k}") for k in range(2)]
        b_flags = [Signal(4, name=f"b_flags{k}") for k in range(2)]
        b_tag = [Signal(8, name=f"b_tag{k}") for k in range(2)]
        b_T = [Signal(32, name=f"b_T{k}") for k in range(2)]
        h_tag = Signal(8)                       # the tag of a frame being dropped (refused result)
        m.d.comb += [bw.addr.eq(Cat(wp[:10], fbank)), bw.data.eq(cmd[:24]),
                     bw.en.eq(is_txd & filling & (wp < BANK_ENTRIES))]
        with m.If(is_txd & filling):
            with m.If(wp < BANK_ENTRIES):
                m.d.sync += wp.eq(wp + 1)
            with m.Else():
                m.d.sync += f_drop.eq(1)
        refuse_commit = Signal()
        wp3 = Signal(14)                         # octets the filled entries hold
        m.d.comb += wp3.eq((wp << 1) + wp)
        with m.If(is_txh):
            with m.Switch(fld):
                with m.Case(0):
                    with m.If(~Array(b_ready)[fbank]):
                        m.d.sync += [filling.eq(1), f_drop.eq(0), wp.eq(0)]
                        for k in range(2):
                            with m.If(fbank == k):
                                m.d.sync += [b_len[k].eq(val[:12]), b_rate[k].eq(val[12:16]), b_flags[k].eq(val[16:20]),
                                             b_tag[k].eq(0), b_T[k].eq(0)]
                    with m.Else():
                        m.d.sync += [filling.eq(0), f_drop.eq(1), h_tag.eq(0)]
                with m.Case(1):
                    m.d.sync += h_tag.eq(val[:8])
                    for k in range(2):
                        with m.If(filling & (fbank == k)):
                            m.d.sync += b_tag[k].eq(val[:8])
                with m.Case(2):
                    for k in range(2):
                        with m.If(filling & (fbank == k)):
                            m.d.sync += b_T[k][:20].eq(val)
                with m.Case(3):
                    for k in range(2):
                        with m.If(filling & (fbank == k)):
                            m.d.sync += b_T[k][20:].eq(val[:12])
                with m.Case(15):
                    ln = Array(b_len)[fbank]; rt = Array(b_rate)[fbank]
                    ok = filling & ~f_drop & (ln != 0) & (ln <= 3 * BANK_ENTRIES - 4) & (rt <= RATE_DSSS2S) & \
                        (ln <= wp3) & (ln + 3 > wp3) & ~(Array(b_flags)[fbank][1] & rt[3])
                    with m.If(ok):
                        for k in range(2):
                            with m.If(fbank == k):
                                m.d.sync += b_ready[k].eq(1)
                        m.d.sync += fbank.eq(~fbank)
                    with m.Else():
                        m.d.comb += refuse_commit.eq(1)
                    m.d.sync += [filling.eq(0), f_drop.eq(0)]

        # ------------------------------------------------------------------ ACK responder
        a_pend = Signal(); a_run = Signal(); a_kind = Signal(); a_T = Signal(24); a_ra = Signal(48); a_dur = Signal(16)
        a_busy = Signal()
        m.d.comb += [a_busy.eq(a_pend | a_run), self.ack_req.eq(a_pend), self.ack_state.eq(Cat(a_pend, a_run))]
        o_want = self.o_end & self.o_ack_req & ctl[0]
        d_want = self.d_ack_req & ctl[1] & self.addr_ok[0]
        with m.If(~a_busy & o_want):
            m.d.sync += [a_pend.eq(1), a_kind.eq(0), a_ra.eq(self.o_ra), a_dur.eq(0),
                         a_T.eq(self.o_end_ts + self.d_ofdm + trim_o)]
        with m.Elif(~a_busy & d_want):
            m.d.sync += [a_pend.eq(1), a_kind.eq(1), a_ra.eq(self.d_ack_ra), a_dur.eq(self.d_ack_dur),
                         a_T.eq(d_ev_now + self.d_dsss + trim_d)]
        with m.Elif(a_busy & (o_want | d_want)):
            m.d.sync += bump("acks_lost")
        a_arm_o = Signal(); a_arm_d = Signal()
        with m.If(a_pend & self.ack_grant):
            m.d.sync += [a_pend.eq(0), a_run.eq(1)]
            m.d.comb += [a_arm_o.eq(~a_kind), a_arm_d.eq(a_kind)]
        with m.If(a_pend & self.ack_deny):
            m.d.sync += [a_pend.eq(0), bump("acks_lost")]
        a_done = Signal(); a_st = Signal(3)
        m.d.comb += [a_done.eq(a_run & Mux(a_kind, self.dt_status_stb, self.ot_status_stb)),
                     a_st.eq(Mux(a_kind, self.dt_status, self.ot_status))]
        with m.If(a_done):
            m.d.sync += a_run.eq(0)
            with m.If((a_st == 0) & a_kind):               # sent
                m.d.sync += bump("acks_dsss")
            with m.Elif(a_st == 0):
                m.d.sync += bump("acks_ofdm")
            with m.Elif(a_st == 1):                        # late
                m.d.sync += bump("acks_late")
            with m.Else():
                m.d.sync += bump("acks_lost")

        # ------------------------------------------------------------------ host frames: CSMA/CA, TX, ACK wait
        tb = Signal()                                       # the bank to send next (frames go in commit order)
        f_len = Signal(12); f_rate = Signal(4); f_flags = Signal(4); f_tag = Signal(8); f_T = Signal(32)
        # DIFS and slots are counted in 60 MS/s strobes (exact, not in TSF microseconds)
        bo = Signal(10); idle_us = Signal(14); slot_c = Signal(14); defers = Signal(8); def_t = Signal(10)
        difs_s = Signal(14); slot_s = Signal(14)
        m.d.sync += [difs_s.eq((difs << 6) - (difs << 2)), slot_s.eq((slot_us << 6) - (slot_us << 2))]
        def_k = Signal(16); tsf_start = Signal(32); ackw_t = Signal(12)
        is_dsss = f_rate[3]
        if self.beacon_pifs:                # PIFS = SIFS + slot = DIFS - slot (DIFS = SIFS + 2 slots), no backoff
            is_bcn = Signal(); pifs_s = Signal(14); ifs_s = Signal(14)
            m.d.comb += [is_bcn.eq(f_flags[1] & f_flags[2] & ~f_flags[0]), pifs_s.eq(difs_s - slot_s),
                         ifs_s.eq(Mux(is_bcn, pifs_s, difs_s))]
        else:
            ifs_s = difs_s
        medium_busy = Signal()
        m.d.comb += medium_busy.eq(busy_rx | self.ext_busy | self.tx_any | a_busy | self.ot_busy | self.dt_busy)
        res_st = Signal(4); res_go = Signal()
        t_arm = Signal()
        # byte reader: 24-bit entries -> octets
        rd_e = Signal(10); rd_sel = Signal(2); rd_have = Signal(); rd_cur = Signal(24); rd_load = Signal()
        # the read port answers one clock after its address: rd_load2 (with the new rd_e) -> rd_load -> rd_cur
        rd_load2 = Signal()
        m.d.sync += rd_load2.eq(0)
        m.d.comb += br.addr.eq(Cat(rd_e, tb))
        byte = Mux(rd_sel == 0, rd_cur[0:8], Mux(rd_sel == 1, rd_cur[8:16], rd_cur[16:24]))
        take = Signal()
        m.d.comb += [self.ot_byte.eq(byte), self.ot_byte_valid.eq(rd_have & ~is_dsss),
                     self.dt_byte_valid.eq(rd_have & is_dsss),
                     take.eq(rd_have & Mux(is_dsss, self.dt_byte_ready, self.ot_byte_ready))]
        with m.If(rd_load):
            m.d.sync += [rd_cur.eq(br.data), rd_have.eq(1), rd_load.eq(0)]
        with m.Elif(take):
            with m.If(rd_sel == 2):
                m.d.sync += [rd_sel.eq(0), rd_have.eq(0), rd_e.eq(rd_e + 1), rd_load2.eq(1)]
            with m.Else():
                m.d.sync += rd_sel.eq(rd_sel + 1)
        ack_rx = Signal()
        m.d.comb += ack_rx.eq((self.o_end & self.o_fcs_ok & self.o_to_us & (self.o_fc[:8] == 0xD4)) |
                              (self.d_rx_end & self.d_fcs_ok & self.d_ra_match & (self.d_nbytes == 14) & ~self.d_cck))
        tx_hold = Signal()
        with m.FSM(name="aptx") as fsm:
            with m.State("IDLE"):
                with m.If(ctl[3] & Array(b_ready)[tb]):
                    m.d.sync += [f_len.eq(Array(b_len)[tb]), f_rate.eq(Array(b_rate)[tb]), f_flags.eq(Array(b_flags)[tb]),
                                 f_tag.eq(Array(b_tag)[tb]), f_T.eq(Array(b_T)[tb]), bo.eq(lfsr[:10] & cw),
                                 idle_us.eq(0), slot_c.eq(0), defers.eq(0), def_t.eq(0), def_k.eq(0)]
                    m.next = "TIMED"
            with m.State("TIMED"):
                with m.If(~f_flags[2] | ~(tsf[:32] - f_T)[31]):
                    m.next = "DEFER"
            with m.State("DEFER"):
                # deferral bookkeeping (1024 us units)
                with m.If(us):
                    m.d.sync += def_t.eq(def_t + 1)
                    with m.If(def_t == 1023):
                        m.d.sync += def_k.eq(def_k + 1)
                with m.If((maxdef != 0) & (def_k == maxdef)):
                    m.d.comb += [res_go.eq(1), res_st.eq(ST_CCA_FAIL)]
                    m.d.sync += bump("tx_cca_fail")
                    m.next = "IDLE"
                with m.Elif(medium_busy):
                    with m.If(idle_us != 0):
                        m.d.sync += defers.eq(Mux(defers == 255, 255, defers + 1))
                    m.d.sync += [idle_us.eq(0), slot_c.eq(0)]
                with m.Elif(~ctl[4] | f_flags[3]):
                    m.next = "REQ"
                with m.Elif(idle_us < ifs_s):
                    with m.If(self.stb):
                        m.d.sync += idle_us.eq(idle_us + 1)
                with m.Elif(((bo == 0) | is_bcn) if self.beacon_pifs else (bo == 0)):
                    m.next = "REQ"
                with m.Elif(self.stb):
                    with m.If(slot_c + 1 >= slot_s):
                        m.d.sync += [slot_c.eq(0), bo.eq(bo - 1)]
                    with m.Else():
                        m.d.sync += slot_c.eq(slot_c + 1)
            with m.State("REQ"):
                m.d.comb += self.frm_req.eq(1)
                with m.If(self.frm_grant):
                    m.d.comb += t_arm.eq(1)
                    m.d.sync += [rd_e.eq(0), rd_sel.eq(0), rd_have.eq(0), rd_load2.eq(1), tx_hold.eq(1)]
                    m.next = "RUN"
                with m.Elif(self.frm_deny):
                    m.d.sync += [idle_us.eq(0), slot_c.eq(0), defers.eq(Mux(defers == 255, 255, defers + 1))]
                    m.next = "DEFER"
            with m.State("RUN"):
                st_stb = Mux(is_dsss, self.dt_status_stb, self.ot_status_stb)
                st = Mux(is_dsss, self.dt_status, self.ot_status)
                with m.If(Mux(is_dsss, self.dt_started, self.ot_started)):
                    m.d.sync += tsf_start.eq(tsf[:32])
                with m.If(st_stb):
                    m.d.sync += [tx_hold.eq(0), rd_have.eq(0)]
                    with m.If(st == 0):
                        m.d.sync += bump("tx_sent")
                        with m.If(f_flags[0]):
                            m.d.sync += ackw_t.eq(0)
                            m.next = "ACKWAIT"
                        with m.Else():
                            m.d.comb += [res_go.eq(1), res_st.eq(ST_SENT)]
                            m.next = "IDLE"
                    with m.Else():
                        # WifiTx/DsssTx statuses 1 late, 2 cancelled, 3 underrun, 4 refused
                        m.d.comb += [res_go.eq(1),
                                     res_st.eq(Array([C(ST_SENT, 4), C(ST_LATE, 4), C(ST_CANCELLED, 4),
                                                      C(ST_UNDERRUN, 4), C(ST_REFUSED, 4), C(ST_REFUSED, 4),
                                                      C(ST_REFUSED, 4), C(ST_REFUSED, 4)])[st])]
                        m.next = "IDLE"
            with m.State("ACKWAIT"):
                with m.If(ack_rx):
                    m.d.comb += [res_go.eq(1), res_st.eq(ST_ACKED)]
                    m.d.sync += bump("tx_acked")
                    m.next = "IDLE"
                with m.Elif(us):
                    m.d.sync += ackw_t.eq(ackw_t + 1)
                    with m.If(ackw_t + 1 >= ackw):
                        m.d.comb += [res_go.eq(1), res_st.eq(ST_NOACK)]
                        m.d.sync += bump("tx_noack")
                        m.next = "IDLE"
        with m.If(rd_load2):
            m.d.sync += rd_load.eq(1)
        m.d.comb += self.tx_state.eq(fsm.state)
        with m.If(res_go):
            for k in range(2):
                with m.If(tb == k):
                    m.d.sync += b_ready[k].eq(0)
            m.d.sync += tb.eq(~tb)
        # a refused commit and a TX result in the same clock: the TX result wins the queue, the refusal is counted
        m.d.comb += [r_push.eq(res_go | refuse_commit),
                     r_tag.eq(Mux(res_go, f_tag, h_tag)), r_st.eq(Mux(res_go, res_st, ST_REFUSED)),
                     r_def.eq(Mux(res_go, defers, 0)), r_tsf.eq(Mux(res_go, tsf_start, tsf[:32])),
                     r_rate.eq(Mux(res_go, f_rate, 0))]
        with m.If(refuse_commit):
            m.d.sync += bump("tx_refused")
        m.d.comb += self.hold.eq(a_run | tx_hold)

        # arm ports (the ACK and the host frame never arm in the same clock: TxArb grants one client per clock)
        o_ack = a_arm_o
        m.d.comb += [
            self.ot_arm.eq(a_arm_o | (t_arm & ~is_dsss)), self.ot_ack.eq(o_ack),
            self.ot_rate.eq(f_rate[:3]), self.ot_length.eq(f_len + 4), self.ot_tsf_mode.eq(f_flags[1] & ~o_ack),
            self.ot_ack_ra.eq(a_ra), self.ot_at_en.eq(o_ack), self.ot_start_at.eq(a_T),
            self.dt_arm.eq(a_arm_d | (t_arm & is_dsss)), self.dt_ack.eq(a_arm_d),
            self.dt_rate.eq(f_rate != RATE_DSSS1), self.dt_short.eq(f_rate == RATE_DSSS2S), self.dt_length.eq(f_len + 4),
            self.dt_ack_ra.eq(a_ra), self.dt_ack_dur.eq(a_dur), self.dt_at_en.eq(a_arm_d), self.dt_start_at.eq(a_T),
        ]

        # ------------------------------------------------------------------ DSSS frame words
        df = m.submodules.dfifo = fifo.SyncFIFO(width=32, depth=self.dfifo_depth)
        pmag = Signal(20)                                    # EMA of |yi| + |yq| (x 16)
        mag = Signal(17)
        m.d.comb += mag.eq(abs(self.y_i) + abs(self.y_q))
        with m.If(self.y_stb):
            m.d.sync += pmag.eq(pmag + mag - (pmag >> 4))
        pw = Signal(8)
        bl = Signal(5)
        for i in range(20):
            with m.If(pmag[i]):
                m.d.comb += bl.eq(i + 1)
        frac = Signal(3)
        m.d.comb += frac.eq((pmag >> Mux(bl > 4, (bl - 4)[:5], 0))[0:3])
        m.d.comb += pw.eq(Cat(frac, bl))
        # staged words: start, header, data, end, eof (pushed one per clock, in that order)
        p_start = Signal(); p_hdr = Signal(); p_data = Signal(); p_end = Signal(); p_eof = Signal()
        w_start = Signal(24); w_hdr = Signal(24); w_data = Signal(24); w_end = Signal(24); w_eof = Signal(24)
        acc = Signal(24); k3 = Signal(2); nsent = Signal(12); trunc = Signal(); in_fr = Signal()
        e_d = Signal(); e_fok = Signal(); e_ra = Signal(); e_ack = Signal(); e_cck = Signal(); e_lost = Signal()
        e_now = Signal(24)
        m.d.sync += e_d.eq(self.d_rx_end & in_fr)
        with m.If(self.d_rx_end):
            m.d.sync += [e_fok.eq(self.d_fcs_ok), e_ra.eq(self.d_ra_match), e_ack.eq(self.d_ack), e_cck.eq(self.d_cck),
                         e_lost.eq(self.d_lost), e_now.eq(d_ev_now)]
        with m.If(self.d_rx_start):
            m.d.sync += [p_start.eq(1), p_hdr.eq(1), w_start.eq(d_ev_now), in_fr.eq(1), acc.eq(0), k3.eq(0),
                         nsent.eq(0), trunc.eq(0),
                         w_hdr.eq(Cat(pw, self.d_nbytes, self.d_rate[1], self.d_short, self.d_rate))]
            # the frame's own rate: d_cck is the receiver's end flag and still holds the previous frame's here
            with m.If(self.d_rate[1]):
                m.d.sync += bump("dsss_cck")
        with m.If(self.d_byte_stb & in_fr):
            nacc = Signal(24)
            m.d.comb += nacc.eq(Mux(k3 == 0, Cat(self.d_byte, C(0, 16)),
                                Mux(k3 == 1, Cat(acc[:8], self.d_byte, C(0, 8)), Cat(acc[:16], self.d_byte))))
            m.d.sync += [acc.eq(nacc), nsent.eq(nsent + 1)]
            with m.If(k3 == 2):
                m.d.sync += [k3.eq(0), p_data.eq(1), w_data.eq(nacc)]
            with m.Else():
                m.d.sync += k3.eq(k3 + 1)
        with m.If(e_d):
            m.d.sync += [p_end.eq(1), p_eof.eq(1), w_end.eq(e_now), in_fr.eq(0)]
            with m.If(k3 != 0):
                m.d.sync += [p_data.eq(1), w_data.eq(acc), k3.eq(0)]
        m.d.comb += w_eof.eq(Cat(nsent, C(0, 6), trunc, e_lost, e_cck, e_ack, e_ra, e_fok))
        pw_kind = Signal(2); pw_pay = Signal(24); pw_any = Signal()
        with m.If(p_start):
            m.d.comb += [pw_any.eq(1), pw_kind.eq(0), pw_pay.eq(w_start)]
            m.d.sync += p_start.eq(0)
        with m.Elif(p_hdr):
            m.d.comb += [pw_any.eq(1), pw_kind.eq(1), pw_pay.eq(w_hdr)]
            m.d.sync += p_hdr.eq(0)
        with m.Elif(p_data):
            m.d.comb += [pw_any.eq(1), pw_kind.eq(1), pw_pay.eq(w_data)]
            m.d.sync += p_data.eq(0)
        with m.Elif(p_end):
            m.d.comb += [pw_any.eq(1), pw_kind.eq(1), pw_pay.eq(w_end)]
            m.d.sync += p_end.eq(0)
        with m.Elif(p_eof):
            m.d.comb += [pw_any.eq(1), pw_kind.eq(2), pw_pay.eq(w_eof)]
            m.d.sync += p_eof.eq(0)
        m.d.comb += [df.w_data.eq(Cat(pw_pay, pw_kind, C(self.source, 6))), df.w_en.eq(pw_any)]
        with m.If(pw_any & ~df.w_rdy):
            m.d.sync += bump("rx_words_dropped")
            with m.If(in_fr):
                m.d.sync += trunc.eq(1)

        # ------------------------------------------------------------------ result / status emitter
        per = Signal(self.status_log2 + 1)
        tick = Signal()
        with m.If(self.stb):
            m.d.sync += per.eq(per + 1)
        m.d.comb += tick.eq(self.stb & (per[:self.status_log2] == (1 << self.status_log2) - 1))
        s_want = Signal(); s_idx = Signal(5); s_tsf = Signal(64); s_now = Signal(24)
        e_word = Signal(24); e_valid = Signal(); r_idx = Signal(2)
        with m.If((tick | stat_now) & ~s_want):
            m.d.sync += [s_want.eq(1), s_idx.eq(0), s_tsf.eq(tsf), s_now.eq(self.now)]
        rr = rq.r_data
        rr_tag, rr_st, rr_def, rr_tsf, rr_rate = rr[0:8], rr[8:12], rr[12:20], rr[20:52], rr[52:56]
        cvals = Array([cnt[k] for k in COUNTERS])
        snap = Array([s_tsf[0:20], s_tsf[20:40], s_tsf[40:60], s_now[0:20], Cat(s_now[20:24], C(0, 16))])
        sel_r = rq.r_rdy
        with m.If(sel_r):
            m.d.comb += [e_valid.eq(1),
                         e_word.eq(Array([Cat(rr_def, rr_st, rr_tag, C(0, 4)), Cat(rr_tsf[0:20], C(1, 4)),
                                          Cat(rr_tsf[20:32], rr_rate, C(0, 4), C(2, 4)), C(0, 24)])[r_idx])]
        with m.Elif(s_want):
            m.d.comb += [e_valid.eq(1),
                         e_word.eq(Mux(s_idx < 16, Cat(cvals[s_idx[:4]], s_idx[:4], C(3, 4)),
                                       Cat(snap[(s_idx - 16)[:3]], (s_idx - 12)[:4])))]
        e_take = Signal()
        with m.If(e_take):
            with m.If(sel_r):
                with m.If(r_idx == 2):
                    m.d.sync += r_idx.eq(0)
                    m.d.comb += rq.r_en.eq(1)
                with m.Else():
                    m.d.sync += r_idx.eq(r_idx + 1)
            with m.Else():
                with m.If(s_idx == 20):
                    m.d.sync += s_want.eq(0)
                with m.Else():
                    m.d.sync += s_idx.eq(s_idx + 1)

        # ------------------------------------------------------------------ output: DSSS frame words first
        with m.If(df.r_rdy):
            m.d.comb += [self.valid.eq(1), self.word.eq(df.r_data), df.r_en.eq(self.ready)]
        with m.Elif(e_valid):
            m.d.comb += [self.valid.eq(1), self.word.eq(Cat(e_word, C(3, 2), C(self.source, 6))), e_take.eq(self.ready)]
        return m


class WifiAp(wiring.Component):
    """WifiApRx + DsssRx (one front end) + WifiTx + DsssTx + ApMac (+ the receiver's channel-state reports with
    csi=True). Ports in one 120 MHz domain:
    i_in/q_in/stb_in (60 MS/s, registered), now, cmd/cmd_stb (default opcodes 0x41 for the OFDM receiver's detector,
    0x45-0x47 here), ext_busy (another transmitter of the host design), tx_any (its tx_active), TX arbiter handshakes, o_i/o_q/tx_active
    (the DAC while tx_active), word/valid/ready (default sources 52 and 50, the OFDM receiver's words first)."""

    def __init__(self, d_ofdm=D_OFDM, d_dsss=D_DSSS, status_log2=STATUS_PERIOD_LOG2, rx_opcode=None, rx_source=None,
                 opcodes=(CMD_WIFI_AP, CMD_WIFI_TXD, CMD_WIFI_TXH), source=SRC_WAP, csi=False, csi_opcode=None,
                 csi_source=None, csi_en_reset=1, rx_rotator="cordic", rx_max_rate=54, beacon_pifs=False,
                 rx_htsig=False, rx_cck=False, rx_capture=False):
        # beacon_pifs: ApMac(beacon_pifs=True): beacons go after PIFS of idle medium without backoff (default off)
        self.beacon_pifs = beacon_pifs
        # rx_rotator / rx_max_rate: the OFDM receiver's resource trades (WifiApRx rotator / max_rate, APRX_NOTES
        # "Build options"); the defaults are the full receiver. A max_rate below 54 also needs the host to keep
        # the BSS's rates at or below it (Supported Rates, the clients' rate choice): the receiver reports the
        # frames above it but cannot decode them.
        self.rx_rotator, self.rx_max_rate = rx_rotator, rx_max_rate
        # rx_htsig (needs csi): WifiApRx(htsig=True): HT-SIG fields in the channel-state reports (default off)
        assert csi or not rx_htsig, "rx_htsig needs csi=True"
        self.rx_htsig = rx_htsig
        # rx_cck: the DSSS receiver also decodes CCK PSDUs (5.5 and 11 Mbit/s; DsssRx(cck=True), DSSS_NOTES "CCK
        # decode"): their bytes reach the word stream and the ACK responder like the Barker rates'. Off: CCK frames
        # end header-only (EOF [20]) and the netlist is unchanged.
        self.rx_cck = rx_cck
        # rx_capture: the DSSS receiver drops a frame for a stronger DSSS preamble that starts inside it (DsssRx(
        # capture=True), DSSS_NOTES "Capture"): an ACK or a client frame that overlaps the tail of another frame is
        # received and answered. Off: netlist unchanged.
        self.rx_capture = rx_capture
        # rx_opcode / rx_source: the OFDM receiver's (WifiApRx defaults when None); opcodes / source: ApMac's.
        # csi: the OFDM receiver's channel-state reports (WifiApRx(csi=True); csi_opcode / csi_source: its defaults
        # 0x40 / 53 when None), on the word stream after the receiver's and ApMac's words. Off: netlist unchanged.
        self.d_ofdm, self.d_dsss, self.status_log2 = d_ofdm, d_dsss, status_log2
        self.rx_opcode, self.rx_source, self.opcodes, self.source = rx_opcode, rx_source, tuple(opcodes), source
        self.csi, self.csi_opcode, self.csi_source, self.csi_en_reset = csi, csi_opcode, csi_source, csi_en_reset
        super().__init__({
            "i_in": In(signed(12)), "q_in": In(signed(12)), "stb_in": In(1), "now": In(24),
            "cmd": In(32), "cmd_stb": In(1), "ext_busy": In(1), "tx_any": In(1),
            "ack_req": Out(1), "ack_grant": In(1), "ack_deny": In(1),
            "frm_req": Out(1), "frm_grant": In(1), "frm_deny": In(1), "hold": Out(1),
            "o_i": Out(signed(12)), "o_q": Out(signed(12)), "o_stb": Out(1), "tx_active": Out(1),
            "word": Out(32), "valid": Out(1), "ready": In(1),
            "tx_state": Out(4),
        })

    def elaborate(self, platform):
        from .aprx import WifiApRx
        from .dsssrx import DsssRx
        from .wifitx import WifiTx
        from .dssstx import DsssTx
        m = Module()
        rkw = {k: v for k, v in (("opcode", self.rx_opcode), ("source", self.rx_source)) if v is not None}
        if self.csi:
            rkw.update({k: v for k, v in (("csi_opcode", self.csi_opcode), ("csi_source", self.csi_source))
                        if v is not None}, csi=True, csi_en_reset=self.csi_en_reset)
        if self.rx_rotator != "cordic":
            rkw["rotator"] = self.rx_rotator
        if self.rx_max_rate != 54:
            rkw["max_rate"] = self.rx_max_rate
        if self.rx_htsig:
            rkw["htsig"] = True
        m.submodules.rx = rx = WifiApRx(ap_ports=True, **rkw)
        dsss_off = Signal()
        m.submodules.drx = drx = ResetInserter(dsss_off)(
            DsssRx(**({"cck": True} if self.rx_cck else {}), **({"capture": True} if self.rx_capture else {})))
        m.submodules.otx = otx = WifiTx(period=2)
        m.submodules.dtx = dtx = DsssTx(period=2)
        m.submodules.mac = mac = ApMac(self.d_ofdm, self.d_dsss, self.status_log2, opcodes=self.opcodes, source=self.source,
                                       **({"beacon_pifs": True} if self.beacon_pifs else {}))
        self.rx, self.drx, self.otx, self.dtx, self.mac = rx, drx, otx, dtx, mac
        m.d.comb += dsss_off.eq(~mac.dsss_en)
        m.d.comb += [
            rx.i_in.eq(self.i_in), rx.q_in.eq(self.q_in), rx.stb_in.eq(self.stb_in), rx.now.eq(self.now),
            rx.gain.eq(0), rx.cmd.eq(self.cmd), rx.cmd_stb.eq(self.cmd_stb),
            rx.inc.eq(mac.inc), rx.sfo_k.eq(mac.sfo_k), rx.addr.eq(mac.addr), rx.addr_ok.eq(mac.addr_ok),
            rx.gate_snr.eq(mac.gate_snr), rx.gate_cfo.eq(mac.gate_cfo),
            drx.y_i.eq(rx.y_i), drx.y_q.eq(rx.y_q), drx.y_stb.eq(rx.y_stb & mac.dsss_en), drx.mac.eq(mac.mac0),
            drx.blank.eq(mac.dsss_blank),
            mac.stb.eq(self.stb_in), mac.now.eq(self.now), mac.cmd.eq(self.cmd), mac.cmd_stb.eq(self.cmd_stb),
            mac.o_end.eq(rx.rx_end), mac.o_fcs_ok.eq(rx.rx_fcs_ok), mac.o_to_us.eq(rx.rx_to_us),
            mac.o_ack_req.eq(rx.rx_ack_req), mac.o_ra.eq(rx.rx_ra), mac.o_end_ts.eq(rx.rx_end_ts),
            mac.o_fc.eq(rx.rx_fc), mac.o_len.eq(rx.rx_len), mac.o_cca.eq(rx.cca),
            mac.o_frames.eq(rx.frames), mac.o_fcs_oks.eq(rx.fcs_oks),
            mac.y_i.eq(rx.y_i), mac.y_q.eq(rx.y_q), mac.y_stb.eq(rx.y_stb & mac.dsss_en), mac.d_n.eq(drx.n),
            mac.d_ev_n.eq(drx.ev_n), mac.d_busy.eq(drx.busy), mac.d_rx_start.eq(drx.rx_start), mac.d_rate.eq(drx.rate),
            mac.d_short.eq(drx.short), mac.d_nbytes.eq(drx.nbytes), mac.d_byte_stb.eq(drx.byte_stb),
            mac.d_byte.eq(drx.byte), mac.d_rx_end.eq(drx.rx_end), mac.d_fcs_ok.eq(drx.fcs_ok),
            mac.d_ra_match.eq(drx.ra_match), mac.d_ack.eq(drx.ack), mac.d_cck.eq(drx.cck), mac.d_lost.eq(drx.lost),
            mac.d_ack_req.eq(drx.ack_req), mac.d_ack_ra.eq(drx.ack_ra), mac.d_ack_dur.eq(drx.ack_dur),
            mac.d_frames.eq(drx.cnt_frames), mac.d_fcs_oks.eq(drx.cnt_fcs_ok),
            mac.ext_busy.eq(self.ext_busy), mac.tx_any.eq(self.tx_any | otx.tx_active | dtx.tx_active),
            self.ack_req.eq(mac.ack_req), mac.ack_grant.eq(self.ack_grant), mac.ack_deny.eq(self.ack_deny),
            self.frm_req.eq(mac.frm_req), mac.frm_grant.eq(self.frm_grant), mac.frm_deny.eq(self.frm_deny),
            self.hold.eq(mac.hold), self.tx_state.eq(mac.tx_state),
        ]
        for tx in (otx, dtx):
            m.d.comb += [tx.stb.eq(self.stb_in), tx.now.eq(self.now), tx.nco_en.eq(1), tx.nco_inc.eq(mac.inc),
                         tx.cancel.eq(0), tx.add_fcs.eq(1)]
        m.d.comb += [
            otx.arm.eq(mac.ot_arm), otx.rate.eq(mac.ot_rate), otx.length.eq(mac.ot_length),
            otx.tsf_mode.eq(mac.ot_tsf_mode), otx.ack.eq(mac.ot_ack), otx.ack_ra.eq(mac.ot_ack_ra), otx.ack_dur.eq(0),
            otx.at_en.eq(mac.ot_at_en), otx.start_at.eq(mac.ot_start_at), otx.byte_data.eq(mac.ot_byte),
            otx.byte_valid.eq(mac.ot_byte_valid), mac.ot_byte_ready.eq(otx.byte_ready),
            otx.scale.eq(12852), otx.seed_force.eq(0), otx.tsf.eq(mac.tsf), otx.tsf_adj.eq(0),
            mac.ot_busy.eq(otx.busy), mac.ot_started.eq(otx.started), mac.ot_status.eq(otx.status),
            mac.ot_status_stb.eq(otx.status_stb),
            dtx.arm.eq(mac.dt_arm), dtx.rate.eq(mac.dt_rate), dtx.short.eq(mac.dt_short), dtx.length.eq(mac.dt_length),
            dtx.ack.eq(mac.dt_ack), dtx.ack_ra.eq(mac.dt_ack_ra), dtx.ack_dur.eq(mac.dt_ack_dur),
            dtx.at_en.eq(mac.dt_at_en), dtx.start_at.eq(mac.dt_start_at), dtx.byte_data.eq(mac.ot_byte),
            dtx.byte_valid.eq(mac.dt_byte_valid), mac.dt_byte_ready.eq(dtx.byte_ready),
            mac.dt_busy.eq(dtx.busy), mac.dt_started.eq(dtx.started), mac.dt_status.eq(dtx.status),
            mac.dt_status_stb.eq(dtx.status_stb),
        ]
        # DAC: whichever Wi-Fi transmitter is active (never both: one chain, TxArb)
        m.d.comb += [self.o_i.eq(Mux(dtx.tx_active, dtx.o_i, otx.o_i)), self.o_q.eq(Mux(dtx.tx_active, dtx.o_q, otx.o_q)),
                     self.o_stb.eq(Mux(dtx.tx_active, dtx.o_stb, otx.o_stb)),
                     self.tx_active.eq(otx.tx_active | dtx.tx_active)]
        # words: the OFDM receiver's (its FIFO truncates if starved) before ApMac's
        m.d.comb += [rx.ready.eq(self.ready), mac.ready.eq(self.ready & ~rx.valid)]
        if self.csi:                     # ... and the channel-state reports last (their FIFO drops whole records)
            m.d.comb += [rx.csi_ready.eq(self.ready & ~rx.valid & ~mac.valid),
                         self.valid.eq(rx.valid | mac.valid | rx.csi_valid),
                         self.word.eq(Mux(rx.valid, rx.word, Mux(mac.valid, mac.word, rx.csi_word)))]
        else:
            m.d.comb += [self.valid.eq(rx.valid | mac.valid), self.word.eq(Mux(rx.valid, rx.word, mac.word))]
        return m


# ---------------------------------------------------------------------------------------------- host-side helpers
def cmd_ap(field, value):
    """One CMD_WIFI_AP (0x45) word."""
    return (CMD_WIFI_AP << 24) | ((field & 15) << 20) | (value & 0xFFFFF)


def cmds_gate(min_snr_db=None, max_cfo_khz=None):
    """CMD_WIFI_AP field 15 words for the OFDM candidate gate. None = leave as is; 0 = off."""
    out = []
    if min_snr_db is not None:
        q = int(round(min_snr_db * 4))
        q = max(-128, min(127, q)) & 0xFF
        out.append(cmd_ap(15, (GATE_SUB_SNR << 16) | q))
    if max_cfo_khz is not None:
        q = 0 if max_cfo_khz <= 0 else max(1, min(255, int(round(max_cfo_khz / 2.56))))
        out.append(cmd_ap(15, (GATE_SUB_CFO << 16) | q))
    return out


def cmds_channel(ch=None, inc=None):
    inc = inc_for_channel(ch) if inc is None else inc & 0xFFFFFFFF
    out = [cmd_ap(0, inc & 0xFFFF), cmd_ap(1, inc >> 16)]
    if ch is not None:
        out.append(cmd_ap(14, sfo_for_channel(ch)))
    return out


def cmds_addr(slot, mac, valid=True):
    """Address slot (0 = the AP's own MAC/BSSID). mac: 6 bytes (transmission order) or 'aa:bb:..'."""
    if isinstance(mac, str):
        mac = bytes(int(x, 16) for x in mac.split(":"))
    a = int.from_bytes(bytes(mac), "little")
    return [cmd_ap(2, a & 0xFFFF), cmd_ap(3, (a >> 16) & 0xFFFF),
            cmd_ap(4, ((slot & 3) << 18) | (int(valid) << 16) | ((a >> 32) & 0xFFFF))]


def rate_code(rate):
    """6..54 (OFDM Mbit/s) -> 0..7; 'dsss1' / 'dsss2' / 'dsss2s' (or 1, 2) -> 8 / 9 / 10; codes pass through."""
    ofdm = [6, 9, 12, 18, 24, 36, 48, 54]
    if rate in ("dsss1", 1):
        return RATE_DSSS1
    if rate in ("dsss2", 2):
        return RATE_DSSS2
    if rate == "dsss2s":
        return RATE_DSSS2S
    if rate in ofdm:
        return ofdm.index(rate)
    raise ValueError(f"rate {rate!r}")


def cmds_frame(mpdu, rate=6, needs_ack=False, tsf=False, timed=None, no_csma=False, tag=0):
    """Command words that queue one host frame: mpdu WITHOUT its FCS (the gateware appends it). timed: TSF us
    (low 32 bits) not before which the frame starts. Returns the list of 32-bit words (0x47 / 0x46)."""
    mpdu = bytes(mpdu)
    flags = (F_NEEDS_ACK if needs_ack else 0) | (F_TSF if tsf else 0) | (F_TIMED if timed is not None else 0) | \
        (F_NO_CSMA if no_csma else 0)
    h = lambda f, v: (CMD_WIFI_TXH << 24) | (f << 20) | (v & 0xFFFFF)
    out = [h(0, (flags << 16) | (rate_code(rate) << 12) | len(mpdu)), h(1, tag & 0xFF)]
    if timed is not None:
        out += [h(2, timed & 0xFFFFF), h(3, (timed >> 20) & 0xFFF)]
    pad = mpdu + bytes(-len(mpdu) % 3)
    out += [(CMD_WIFI_TXD << 24) | int.from_bytes(pad[k:k + 3], "little") for k in range(0, len(pad), 3)]
    out.append(h(15, 0))
    return out


class ApWords:
    """Decoder for the source-50 words (DSSS frames, TX results, TSF/now snapshots, counters). feed(word) for each
    source-50 word; results in .frames (dicts), .results (dicts), .counters, .snapshot."""

    def __init__(self):
        self.frames, self.results, self.counters, self.snapshot = [], [], {}, {}
        self._fr = None; self._res = None

    def feed(self, w):
        src, kind, p = w >> 26, (w >> 24) & 3, w & 0xFFFFFF
        assert src == SRC_WAP
        if kind == 0:
            self._fr = {"start": p, "bytes": bytearray(), "words": 0}
        elif kind == 1 and self._fr is not None:
            fr = self._fr
            if "rate" not in fr:
                fr.update(rate=["1M", "2M", "5.5M", "11M"][p >> 22], short=bool(p >> 21 & 1), cck=bool(p >> 20 & 1),
                          nbytes=(p >> 8) & 0xFFF, power=p & 0xFF)
            else:
                fr["words"] += 1
                fr.setdefault("_data", []).append(p)
        elif kind == 2 and self._fr is not None:
            fr = self._fr; self._fr = None
            data = fr.pop("_data", [])
            n = p & 0xFFF
            if data:
                fr["end"] = data[-1]; data = data[:-1]
            b = bytearray()
            for d in data:
                b += d.to_bytes(3, "little")
            fr["bytes"] = bytes(b[:n])
            fr.update(fcs_ok=bool(p >> 23 & 1), ra_match=bool(p >> 22 & 1), ack=bool(p >> 21 & 1), lost=bool(p >> 19 & 1),
                      trunc=bool(p >> 18 & 1), n=n, header_only=bool(p >> 20 & 1))
            fr.pop("words")
            self.frames.append(fr)
        elif kind == 3:
            t = p >> 20
            if t == 0:
                self._res = {"tag": (p >> 12) & 0xFF, "status": STATUS[(p >> 8) & 15], "deferrals": p & 0xFF}
            elif t == 1 and self._res is not None:
                self._res["tsf"] = p & 0xFFFFF
            elif t == 2 and self._res is not None:
                self._res["tsf"] |= (p & 0xFFF) << 20
                self._res["rate"] = (p >> 12) & 15
                self.results.append(self._res); self._res = None
            elif t == 3:
                self.counters[COUNTERS[(p >> 16) & 15]] = p & 0xFFFF
            elif 4 <= t <= 8:
                self.snapshot[t] = p & 0xFFFFF
                if t == 8:
                    s = self.snapshot
                    self.snapshot = {"tsf": s.get(4, 0) | s.get(5, 0) << 20 | s.get(6, 0) << 40,
                                     "now": s.get(7, 0) | (s.get(8, 0) & 15) << 20}
