# SPDX-License-Identifier: MIT
"""AD9361 fast-lock LO sequencer: retunes from stored profiles by inserting SPI writes between the host's messages,
with a transmit gate around every move.

The AD9361 holds 8 RX and 8 TX fast-lock profiles (UG-570 "Fast Lock Profiles"): synthesiser words with their VCO
calibration results, recalled by ONE SPI write of the setup register (0x25A RX / 0x29A TX: [7:5] profile, D0 fast-lock
mode enable, D1 pin select; UG-671). The host stores the profiles and enters fast-lock mode once (no-OS
ad9361_fastlock_store / _recall); from then on a move is this block's job, started by a command word, a dwell's end,
a watchdog trip or a time:

  GO    (opcodes["go"])    [23:21] RX profile, [20] RX recall, [19:17] TX profile, [16] TX recall, [15:14] RX port (0 keep,
                           1 B, 2 C, 3 A), [13] hold while away from home, [12:0] dwell in units of 2^dwell_unit_log2 clocks
                           (0 = stay)
  HOME  (opcodes["home"])  the same row layout ([12:0] ignored): what "home" is (a dwell's end, a watchdog trip and
                           CTL [2] go there)
  CTL   (opcodes["ctl"])   [0] clear a fault, [1] cancel the dwell, [2] go home now, [3] flush the timed queue
  AT    (opcodes["at"])    [23:0] a sample time: the NEXT GO is queued (timed_depth deep) and starts when `time24`
                           passes it; less than min_lead ahead or 2^23 or more ahead (the past) refuses that GO
  FREQ  (opcodes["freq"])  [23:21] RX profile, [20] valid, [13] not a whole MHz, [12:0] the profile's RX LO in MHz
(command word = opcode [31:24], argument [23:0]; AT and FREQ only with epoch_tags.)

A move: `gate` goes up (wire it to whatever must not transmit while the synthesiser moves: the transmit permit, the
front-end switches, the DAC), gate_lead clocks later the SPI ops go into the SpiMaster's op queue between host messages
(setup register writes, then 0x004 when the RX port changes, the TX port bit kept from the host's last 0x004 write),
the reply to them is taken here and never reaches the host, then the gate stays up 2^settle_log2 clocks, then it
drops, `epoch` counts up and band_bits follow the new port. A move whose SPI reply has not come back in
2^timeout_log2 clocks, or whose reply says an op was dropped, latches a fault with the gate UP until CTL [0]. Refused
requests (busy, fault, fast-lock mode not entered for that direction, unknown 0x004, nothing to do, no home row) leave
everything as it was and are counted. An AD9361 reset (`resetb` low) aborts to the power-up state. A write of 0x004,
0x25A or 0x29A that is not the sequencer's own hands the LO back to the host (at home, dwell off).

Event words ({src[31:26], kind[25:24], payload[23:0]}, sent in order through ev_word/ev_valid/ev_ready): a kind-3
time word (`time24` [23:0]) before each kind-1 GO word ([23:16] epoch the move will have, [15:5] the row, [4:0]
cause) and each kind-2 DONE word ([23:16] epoch now, [15:13] result, [12:0] gate time in units of 2^DUR_UNIT_LOG2
clocks, saturating); with epoch_tags a kind-2 word of result RES_LO follows every ok DONE ([23:16] epoch, [12:0] the
epoch's RX LO in MHz, 0 = unknown). Registers: stat / cnt / tim / aux / freq. Full description: docs/CONTROL.md
section 4.

Prior art: bladeRF 2.0 micro (same AD9361) retunes from its soft CPU with the same sequence: one 0x25A/0x29A write
with profile << 5 | 1, then 0x004 read-modify-write for the port, then its RF switches, timed by a sample-timestamp
queue.
"""
from amaranth.hdl import Array, C, Cat, Elaboratable, Module, Mux, Signal, signed
from amaranth.lib.fifo import SyncFIFOBuffered

from .spi import SPI_WRITE1, R_OVERFLOW_BIT

__all__ = ["LoSeq", "OPCODES", "GATE_LEAD", "SETTLE_LOG2", "TIMEOUT_LOG2", "DWELL_UNIT_LOG2", "DUR_UNIT_LOG2",
           "PORT_KEEP", "PORT_B", "PORT_C", "PORT_A", "PORT_BITS", "TX_PORT_BIT", "REG_PORT", "REG_RX_FL",
           "REG_TX_FL", "FL_ENABLE", "FL_PIN", "CAUSE_HOST", "CAUSE_DWELL", "CAUSE_WDT", "CAUSE_CTL", "CAUSE_TIMED",
           "RES_OK", "RES_REFUSED", "RES_TIMEOUT", "RES_OVF", "RES_ABORT", "RES_LO", "WHY_NONE", "WHY_BUSY",
           "WHY_FAULT", "WHY_RX_FL", "WHY_TX_FL", "WHY_PORT", "WHY_EMPTY", "WHY_NO_HOME", "WHY_RESET", "WHY_TIMEOUT",
           "WHY_OVF", "WHY_LATE", "WHY_QFULL", "CTL_CLEAR", "CTL_CANCEL", "CTL_HOME", "CTL_FLUSH", "go_word", "at_word",
           "freq_word",
           "decode_row", "decode_stat"]

OPCODES = dict(go=0x50, home=0x51, ctl=0x52, at=0x53, freq=0x54)   # default command opcodes (first board's map)
GATE_LEAD = 16                  # clocks the gate is up before the first op enters the SPI queue
SETTLE_LOG2 = 14                # 164 us at 100 MHz after the SPI reply (fast-lock relock "as quickly as the loop BW
                                # allows", UG-570; normal relock 45-60 us)
TIMEOUT_LOG2 = 24               # 168 ms at 100 MHz for the reply (host messages queued ahead of ours count)
DWELL_UNIT_LOG2 = 16            # 655.36 us per dwell unit at 100 MHz; 13 bits: up to 5.37 s
DUR_UNIT_LOG2 = 7               # DONE word gate time unit (1.28 us at 100 MHz)

PORT_KEEP, PORT_B, PORT_C, PORT_A = 0, 1, 2, 3
PORT_BITS = {PORT_B: 0x0C, PORT_C: 0x30, PORT_A: 0x03}   # 0x004 [5:0] balanced RX inputs (UG-671; no-OS
                                                         # ad9361_rf_port_setup: 3 << (2 * port))
TX_PORT_BIT = 0x40              # 0x004 D6 Tx output B: kept from the host's last write
REG_PORT, REG_RX_FL, REG_TX_FL = 0x004, 0x25A, 0x29A
FL_ENABLE, FL_PIN = 1, 2

CAUSE_HOST, CAUSE_DWELL, CAUSE_WDT, CAUSE_CTL, CAUSE_TIMED = 0, 1, 2, 3, 4
RES_OK, RES_REFUSED, RES_TIMEOUT, RES_OVF, RES_ABORT, RES_LO = 0, 1, 2, 3, 4, 5
# refusal / fault codes (stat [23:20]: the last one)
(WHY_NONE, WHY_BUSY, WHY_FAULT, WHY_RX_FL, WHY_TX_FL, WHY_PORT, WHY_EMPTY, WHY_NO_HOME, WHY_RESET, WHY_TIMEOUT,
 WHY_OVF, WHY_LATE, WHY_QFULL) = range(13)
CTL_CLEAR, CTL_CANCEL, CTL_HOME, CTL_FLUSH = 1, 2, 4, 8


def go_word(rx=None, tx=None, port=PORT_KEEP, hold=True, dwell=0, op=OPCODES["go"]):
    """A GO (or HOME with op=OPCODES["home"]) command word. rx / tx: profile 0-7 or None (no recall)."""
    if not 0 <= int(dwell) < (1 << 13): raise ValueError("dwell is 0..8191 units")
    w = op << 24
    if rx is not None:
        if not 0 <= rx < 8: raise ValueError("RX profile 0-7")
        w |= (rx << 21) | (1 << 20)
    if tx is not None:
        if not 0 <= tx < 8: raise ValueError("TX profile 0-7")
        w |= (tx << 17) | (1 << 16)
    return w | ((port & 3) << 14) | (int(bool(hold)) << 13) | int(dwell)


def at_word(t24, op=OPCODES["at"]):
    """AT: the next GO starts when the sample counter passes t24."""
    return (op << 24) | (int(t24) & 0xFFFFFF)


def freq_word(profile, hz, op=OPCODES["freq"]):
    """FREQ: RX profile `profile` holds an RX LO of `hz` (None = forget it); "not a whole MHz" beyond 1 kHz."""
    if not 0 <= profile < 8: raise ValueError("RX profile 0-7")
    if hz is None: return (op << 24) | (profile << 21)
    mhz = int(round(hz / 1e6))
    if not 0 < mhz < (1 << 13): raise ValueError("FREQ: 1-8191 MHz")
    frac = abs(hz - mhz * 1e6) > 1e3
    return (op << 24) | (profile << 21) | (1 << 20) | (int(frac) << 13) | mhz


def decode_row(row11):
    """The 11-bit row ([10:8] rx, [7] rx_en, [6:4] tx, [3] tx_en, [2:1] port, [0] hold) as a dict."""
    return {"rx": (row11 >> 8) & 7 if row11 & 0x80 else None, "tx": (row11 >> 4) & 7 if row11 & 8 else None,
            "port": ("keep", "B", "C", "A")[(row11 >> 1) & 3], "hold": bool(row11 & 1)}


def decode_stat(stat):
    """The stat register as a dict (field order of LoSeq.stat)."""
    return {"gate": bool(stat & 1), "moving": bool(stat & 2), "fault": bool(stat & 4), "at_home": bool(stat & 8),
            "away_hold": bool(stat & 16), "home_set": bool(stat & 32), "dwell_running": bool(stat & 64),
            "band_override": bool(stat & 128), "rx_profile": (stat >> 8) & 7, "rx_ready": bool(stat >> 11 & 1),
            "tx_profile": (stat >> 12) & 7, "tx_ready": bool(stat >> 15 & 1), "port_known": bool(stat >> 16 & 1),
            "state": (stat >> 17) & 7, "last_why": (stat >> 20) & 0xF, "epoch": stat >> 24}


class LoSeq(Elaboratable):
    """"sync" domain (a bus clock: the SpiMaster's). See the module docstring.

    Parameters:
      home_mhz          the home RX LO in MHz (what rx_mhz reads at home); required
      opcodes           dict go/home/ctl/at/freq -> 8-bit opcode (default OPCODES)
      src               6-bit source field of the event words (default 48)
      gate_lead, settle_log2, timeout_log2, dwell_unit_log2   timing (defaults: GATE_LEAD etc., for a 100 MHz clock)
      skid_depth, ev_depth   host op skid FIFO / event FIFO depths
      timed_depth, min_lead  timed-GO queue depth and the least lead (samples) an AT time may have
      epoch_tags        build AT / FREQ, the RES_LO word, rx_mhz tracking and lo_ble (else they are constant)
      shift_range       (min, max) of lo_ble's shift in 2 MHz steps (default the full 7-bit range)

    Ports ("sync"):
      cmd/cmd_stb             in   command words (only the five opcodes are taken; the caller may hand every word)
      resetb, wdt_tripped     in   the chip's RESETB; a host-liveness watchdog's trip (goes home once)
      time24                  in   the sample counter, low 24 bits (any few-clocks-old copy)
      wr_stb / wr_word        in   SpiMaster's snoop (completed AD9361 ops): shadows of 0x004/0x25A/0x29A
      h_valid/h_data/h_last/h_tag   in   the host's SPI op stream
      op_valid/op_data/op_last/op_tag  out  -> SpiMaster.op_*
      s_r_valid/s_r_data/s_r_idx/s_r_done  SpiMaster's reply side;  a_r_valid/a_r_idx/a_r_done  the host's reply side
      gate                    out  a move is under way (or faulted): no transmission
      moving                  out  the SPI ops are queued / running or the synthesiser is settling
      away_hold               out  away from home on a row with the hold bit (unless slots_ok and lo_ble is valid)
      band_ovr, band_bits     out  an RX port was chosen by a move; [0] A [1] B [2] C (for the board's band switches)
      lo_change               out  one clock at each release
      epoch                   out  8-bit move counter
      ev_word/ev_valid/ev_ready  event words (ev_ready pops)
      stat/cnt/tim/aux/freq   out  the five status registers (docs/CONTROL.md section 4)
      mine_on_wire            out  the sequencer's own message is the one the SpiMaster runs now
      hold_timed              in   queued (timed) GOs wait while high: a due head stays queued and starts when it falls
                                   (a client that moved the LO with an immediate GO keeps it there for its own use
                                   without cancelling the queue; immediate GOs and home requests are unaffected)
      slots_ok                in   the receivers follow lo_ble: a hold row away from home releases away_hold while
                                   the epoch's window is on the 2 MHz grid
      lo_ble                  out  [6:0] shift of the epoch's RX LO from home in 2 MHz steps (signed: BLE channels),
                                   [7] valid (a whole, even number of MHz from home within shift_range)
      rx_mhz                  out  the epoch's RX LO in MHz (0 = unknown: a profile without FREQ)"""

    def __init__(self, home_mhz, opcodes=None, src=48, gate_lead=GATE_LEAD, settle_log2=SETTLE_LOG2,
                 timeout_log2=TIMEOUT_LOG2, dwell_unit_log2=DWELL_UNIT_LOG2, skid_depth=8, ev_depth=16, timed_depth=4,
                 min_lead=2, epoch_tags=True, shift_range=None):
        op = {**OPCODES, **(opcodes or {})}
        self.op_go, self.op_home, self.op_ctl, self.op_at, self.op_freq = (op[k] for k in ("go", "home", "ctl", "at",
                                                                                         "freq"))
        self.src, self.home_mhz = src, home_mhz
        self.timed_depth, self.min_lead = timed_depth, min_lead
        self.shift_min, self.shift_max = shift_range if shift_range is not None else (-64, 63)
        self.epoch_tags = epoch_tags
        self.gate_lead, self.settle_log2, self.timeout_log2 = gate_lead, settle_log2, timeout_log2
        self.dwell_unit_log2, self.skid_depth, self.ev_depth = dwell_unit_log2, skid_depth, ev_depth
        self.cmd = Signal(32); self.cmd_stb = Signal()
        self.resetb = Signal(); self.wdt_tripped = Signal(); self.time24 = Signal(24); self.hold_timed = Signal()
        self.wr_stb = Signal(); self.wr_word = Signal(24)
        self.h_valid = Signal(); self.h_data = Signal(32); self.h_last = Signal(); self.h_tag = Signal(8)
        self.op_valid = Signal(); self.op_data = Signal(32); self.op_last = Signal(); self.op_tag = Signal(8)
        self.s_r_valid = Signal(); self.s_r_data = Signal(32); self.s_r_idx = Signal(6); self.s_r_done = Signal()
        self.a_r_valid = Signal(); self.a_r_idx = Signal(6); self.a_r_done = Signal()
        self.gate = Signal(); self.moving = Signal(); self.away_hold = Signal()
        self.band_ovr = Signal(); self.band_bits = Signal(3); self.lo_change = Signal(); self.epoch = Signal(8)
        self.ev_word = Signal(32); self.ev_valid = Signal(); self.ev_ready = Signal()
        self.stat = Signal(32); self.cnt = Signal(32); self.tim = Signal(32); self.aux = Signal(32)
        self.mine_on_wire = Signal()        # our message is the one the SpiMaster runs now (tests, formal)
        self.slots_ok = Signal(); self.lo_ble = Signal(8, init=0x80); self.rx_mhz = Signal(13, init=home_mhz)
        self.freq = Signal(32)

    def elaborate(self, platform):
        m = Module()
        # ---- shadows (completed single-byte writes; ours and the host's) ------------------------------------------
        w = self.wr_word
        wr1 = self.wr_stb & w[23] & (w[20:23] == 0)
        waddr, wdata = w[8:18], w[0:8]
        p004 = Signal(8); p004_v = Signal(); fl_rx = Signal(8); fl_tx = Signal(8)
        mine_pend = Signal(); ahead = Signal(12); pend_host = Signal(12)
        m.d.comb += self.mine_on_wire.eq(mine_pend & (ahead == 0))
        foreign = wr1 & ~self.mine_on_wire & ((waddr == REG_PORT) | (waddr == REG_RX_FL) | (waddr == REG_TX_FL))

        at_home = Signal(init=1); cur_hold = Signal(); home_row = Signal(11); home_v = Signal()
        band_ovr = self.band_ovr; band_bits = self.band_bits
        dwell = Signal(13); dsub = Signal(self.dwell_unit_log2); dwell_on = Signal()
        fault = Signal(); why = Signal(4)
        moves = Signal(16); refused = Signal(8); faults = Signal(8); tim = Signal(32)
        rx_prof = Signal(3); tx_prof = Signal(3)
        wdt_tried = Signal(); skid_drops = Signal(4)
        # the epoch's RX LO (epoch_tags): LO_FREQ table per RX profile, the value in effect, its BLE shift
        ft_mhz = Array([Signal(14, name=f"lo_ft{k}") for k in range(8)]); ft_v = Signal(8)
        rx_mhz = self.rx_mhz; rx_frac = Signal()

        # ---- events: one FIFO entry {time24, word} per event, sent as two words (kind-3 time, then the word) ---------
        # (epoch_tags: an entry may carry a third word, the RES_LO announcement: {epoch of the word, RES_LO, MHz})
        xw = 14 if self.epoch_tags else 0
        m.submodules.evq = evq = SyncFIFOBuffered(width=56 + xw, depth=self.ev_depth)
        ev_req = Signal(); ev_req_w = Signal(32); ev_req_x = Signal(14); phase = Signal(2)
        m.d.sync += ev_req.eq(0)
        ew = evq.r_data[24:56]
        m.d.comb += [evq.w_data.eq(Cat(self.time24, ev_req_w, ev_req_x[:xw])), evq.w_en.eq(ev_req),
                     self.ev_valid.eq(evq.r_rdy)]
        with m.Switch(phase):
            with m.Case(0): m.d.comb += self.ev_word.eq(Cat(evq.r_data[0:24], C(3, 2), C(self.src, 6)))
            with m.Case(1): m.d.comb += self.ev_word.eq(ew)
            with m.Default():
                if self.epoch_tags:
                    m.d.comb += self.ev_word.eq(Cat(evq.r_data[56:69], C(RES_LO, 3), ew[16:24], C(2, 2), C(self.src, 6)))
        last_phase = Signal()
        if self.epoch_tags:
            m.d.comb += last_phase.eq((phase == 2) | ((phase == 1) & ~evq.r_data[69]))
        else:
            m.d.comb += last_phase.eq(phase == 1)
        with m.If(self.ev_ready & evq.r_rdy):
            m.d.sync += phase.eq(Mux(last_phase, 0, phase + 1))
            m.d.comb += evq.r_en.eq(last_phase)

        def post(kind, payload, mhz=None):  # registered: the entry is written one clock later
            return [ev_req.eq(1), ev_req_w.eq(Cat(payload, C(kind, 2), C(self.src, 6))),
                    ev_req_x.eq(0 if mhz is None else Cat(mhz, C(1, 1)))]

        def refuse(code):
            return [why.eq(code), refused.eq(Mux(refused.all(), refused, refused + 1))] + \
                post(2, Cat(C(0, 13), C(RES_REFUSED, 3), self.epoch))

        # ---- host op skid and our insertion --------------------------------------------------------------------
        m.submodules.skid = skid = SyncFIFOBuffered(width=41, depth=self.skid_depth)
        m.d.comb += [skid.w_data.eq(Cat(self.h_data, self.h_last, self.h_tag)), skid.w_en.eq(self.h_valid)]
        with m.If(self.h_valid & ~skid.w_rdy & ~skid_drops.all()):
            m.d.sync += skid_drops.eq(skid_drops + 1)
        h_mid = Signal()
        with m.If(self.h_valid):
            m.d.sync += h_mid.eq(~self.h_last)
        ops = Array([Signal(32, name=f"lo_op{k}") for k in range(3)]); n_ops = Signal(2); k_op = Signal(2)
        ins_ok = ~skid.r_rdy & ~h_mid & ~self.h_valid
        pushing = Signal()                  # comb: we write an op this clock (a burst, once started, is never split)
        host_push_last = Signal()
        with m.If(pushing):
            m.d.comb += [self.op_valid.eq(1), self.op_data.eq(ops[k_op]), self.op_last.eq(k_op == n_ops - 1),
                         self.op_tag.eq(0)]
        with m.Else():
            m.d.comb += [skid.r_en.eq(skid.r_rdy), self.op_valid.eq(skid.r_rdy), self.op_data.eq(skid.r_data[0:32]),
                         self.op_last.eq(skid.r_data[32]), self.op_tag.eq(skid.r_data[33:41]),
                         host_push_last.eq(skid.r_rdy & skid.r_data[32])]

        # ---- reply interception --------------------------------------------------------------------------------
        mine_reply = self.s_r_valid & mine_pend & (ahead == 0)
        host_reply_done = Signal(); mine_done = Signal(); mine_ovf = Signal()
        with m.If(mine_reply):
            m.d.comb += [self.a_r_valid.eq(0), self.s_r_idx.eq(0), self.s_r_done.eq(1), mine_done.eq(1),
                         mine_ovf.eq(self.s_r_data[R_OVERFLOW_BIT])]
        with m.Else():
            m.d.comb += [self.a_r_valid.eq(self.s_r_valid), self.s_r_idx.eq(self.a_r_idx),
                         self.s_r_done.eq(self.a_r_done), host_reply_done.eq(self.a_r_done)]
        pend_next = Signal(12)
        m.d.comb += pend_next.eq(pend_host + host_push_last - host_reply_done)
        m.d.sync += pend_host.eq(pend_next)
        with m.If(mine_pend & host_reply_done & (ahead != 0)):
            m.d.sync += ahead.eq(ahead - 1)
        with m.If(mine_done):
            m.d.sync += mine_pend.eq(0)

        # ---- shadows -------------------------------------------------------------------------------------------
        with m.If(wr1):
            with m.Switch(waddr):
                with m.Case(REG_PORT): m.d.sync += [p004.eq(wdata), p004_v.eq(1)]
                with m.Case(REG_RX_FL): m.d.sync += fl_rx.eq(wdata)
                with m.Case(REG_TX_FL): m.d.sync += fl_tx.eq(wdata)
        with m.If(foreign):                 # the host moved something itself: it owns the LO again
            m.d.sync += [at_home.eq(1), dwell_on.eq(0), rx_mhz.eq(self.home_mhz), rx_frac.eq(0)]
            with m.If(waddr == REG_PORT):
                m.d.sync += band_ovr.eq(0)
        rx_ready = fl_rx[0] & ~fl_rx[1]
        tx_ready = fl_tx[0] & ~fl_tx[1]

        # ---- request selection (IDLE) --------------------------------------------------------------------------
        op_ = self.cmd[24:32]
        is_go = self.cmd_stb & (op_ == self.op_go)
        is_home = self.cmd_stb & (op_ == self.op_home)
        is_ctl = self.cmd_stb & (op_ == self.op_ctl)
        # ---- LO_AT / LO_FREQ and the timed-GO queue (epoch_tags) ---------------------------------------------------
        at_v = Signal(); at_t = Signal(24); tq_flush = Signal()
        tq_head = Signal(); tq_due = Signal(); tq_take = Signal(); tq_row = Signal(11); tq_dwell = Signal(13)
        tq_level = Signal(3)
        is_go_timed = Signal()
        if self.epoch_tags:
            is_at = self.cmd_stb & (op_ == self.op_at)
            is_freq = self.cmd_stb & (op_ == self.op_freq)
            with m.If(is_at):
                m.d.sync += [at_t.eq(self.cmd[0:24]), at_v.eq(1)]
            with m.If(is_freq):
                with m.Switch(self.cmd[21:24]):
                    for k in range(8):
                        with m.Case(k):
                            m.d.sync += [ft_mhz[k].eq(self.cmd[0:14]), ft_v[k].eq(self.cmd[20])]
            m.d.comb += is_go_timed.eq(is_go & at_v)
            m.submodules.tq = tq = SyncFIFOBuffered(width=24 + 24, depth=self.timed_depth)
            lead = Signal(24)
            m.d.comb += lead.eq(at_t - self.time24)
            late = (lead < self.min_lead) | lead[23]
            with m.If(is_go_timed):
                m.d.sync += at_v.eq(0)
                with m.If(late):
                    m.d.sync += refuse(WHY_LATE)
                with m.Elif(~tq.w_rdy):
                    m.d.sync += refuse(WHY_QFULL)
                with m.Else():
                    m.d.comb += [tq.w_en.eq(1), tq.w_data.eq(Cat(at_t, self.cmd[0:24]))]
            flushing = Signal()             # a flush empties the whole queue, one entry per clock
            with m.If(tq_flush):
                m.d.sync += flushing.eq(1)
            with m.Elif(~tq.r_rdy):
                m.d.sync += flushing.eq(0)
            m.d.comb += [tq_head.eq(tq.r_rdy),
                         tq_due.eq(tq.r_rdy & ~flushing & ~self.hold_timed & ~(self.time24 - tq.r_data[0:24])[23]),
                         tq_row.eq(tq.r_data[24 + 13:48]), tq_dwell.eq(tq.r_data[24:24 + 13]),
                         tq.r_en.eq(tq_take | ((tq_flush | flushing) & tq.r_rdy)), tq_level.eq(tq.level)]
            with m.If(is_ctl & self.cmd[3]):
                m.d.comb += tq_flush.eq(1)
                m.d.sync += at_v.eq(0)
        with m.If(is_home):
            m.d.sync += [home_row.eq(self.cmd[13:24]), home_v.eq(1)]
        with m.If(is_ctl & self.cmd[1]):
            m.d.sync += dwell_on.eq(0)
        # dwell timer (runs in any state; only acted on in IDLE)
        dwell_exp = Signal()
        with m.If(dwell_on):
            m.d.sync += dsub.eq(dsub + 1)
            with m.If(dsub.all()):
                with m.If(dwell <= 1):
                    m.d.sync += [dwell.eq(0)]
                with m.Else():
                    m.d.sync += dwell.eq(dwell - 1)
        m.d.comb += dwell_exp.eq(dwell_on & (dwell == 0))
        with m.If(~self.wdt_tripped):
            m.d.sync += wdt_tried.eq(0)
        ctl_home = Signal()                 # LO_CTL [2] latched until IDLE takes it
        with m.If(is_ctl & self.cmd[2]):
            m.d.sync += ctl_home.eq(1)

        req = Signal(); req_row = Signal(11); req_dwell = Signal(13); req_cause = Signal(3); req_is_home = Signal()
        row = Signal(11); dwl = Signal(13); cause = Signal(3); is_home_mv = Signal()
        cnt = Signal(max(self.timeout_log2, self.settle_log2) + 1)
        gt = Signal(32)                     # gate time of the move

        # what a request would do, and why it might not
        r_rx_en, r_tx_en, r_port = req_row[7], req_row[3], req_row[1:3]
        r_why = Signal(4)
        with m.If(~self.resetb): m.d.comb += r_why.eq(WHY_RESET)
        with m.Elif(fault): m.d.comb += r_why.eq(WHY_FAULT)
        with m.Elif(r_rx_en & ~rx_ready): m.d.comb += r_why.eq(WHY_RX_FL)
        with m.Elif(r_tx_en & ~tx_ready): m.d.comb += r_why.eq(WHY_TX_FL)
        with m.Elif((r_port != 0) & ~p004_v): m.d.comb += r_why.eq(WHY_PORT)
        with m.Elif(~r_rx_en & ~r_tx_en & (r_port == 0)): m.d.comb += r_why.eq(WHY_EMPTY)
        with m.Else(): m.d.comb += r_why.eq(WHY_NONE)

        st_code = Signal(3)
        abort = Signal()                    # comb, below: the chip is in reset and a move can be dropped now
        with m.FSM(name="loseq") as fsm:
            with m.State("IDLE"):
                m.d.comb += st_code.eq(0)
                with m.If(is_go & ~is_go_timed):
                    m.d.comb += [req.eq(1), req_row.eq(self.cmd[13:24]), req_dwell.eq(self.cmd[0:13]),
                                 req_cause.eq(CAUSE_HOST)]
                with m.Elif(tq_due & ~tq_flush):
                    m.d.comb += [req.eq(1), req_row.eq(tq_row), req_dwell.eq(tq_dwell), req_cause.eq(CAUSE_TIMED),
                                 tq_take.eq(1)]
                with m.Elif(ctl_home | dwell_exp | (self.wdt_tripped & ~at_home & ~wdt_tried & home_v)):
                    m.d.comb += [req.eq(1), req_row.eq(home_row), req_is_home.eq(1),
                                 req_cause.eq(Mux(ctl_home, CAUSE_CTL, Mux(dwell_exp, CAUSE_DWELL, CAUSE_WDT)))]
                    m.d.sync += [ctl_home.eq(0), dwell_on.eq(0)]
                    with m.If(self.wdt_tripped):
                        m.d.sync += wdt_tried.eq(1)
                with m.If(req):
                    with m.If(req_is_home & ~home_v):
                        m.d.sync += refuse(WHY_NO_HOME)
                    with m.Elif(r_why != WHY_NONE):
                        m.d.sync += refuse(r_why)
                    with m.Else():
                        # build the ops: setup registers first, then the port (bladeRF's order)
                        o_rx = C(SPI_WRITE1 | (REG_RX_FL << 8), 32) | (req_row[8:11] << 5) | FL_ENABLE
                        o_tx = C(SPI_WRITE1 | (REG_TX_FL << 8), 32) | (req_row[4:7] << 5) | FL_ENABLE
                        pb = Array([C(0, 8)] + [C(PORT_BITS[p], 8) for p in (PORT_B, PORT_C, PORT_A)])[r_port]
                        o_pt = C(SPI_WRITE1 | (REG_PORT << 8), 32) | (p004 & TX_PORT_BIT) | pb
                        # pack the enabled ops into ops[0..2]
                        n = Signal(2, name="lo_nops")
                        m.d.comb += n.eq(r_rx_en + r_tx_en + (r_port != 0))
                        m.d.sync += [n_ops.eq(n), k_op.eq(0)]
                        i1 = r_rx_en                       # index of the TX op
                        i2 = r_rx_en + r_tx_en             # index of the port op
                        with m.If(r_rx_en): m.d.sync += ops[0].eq(o_rx)
                        with m.If(r_tx_en): m.d.sync += ops[i1].eq(o_tx)
                        with m.If(r_port != 0): m.d.sync += ops[i2].eq(o_pt)
                        m.d.sync += [row.eq(req_row), dwl.eq(Mux(req_is_home, 0, req_dwell)), cause.eq(req_cause),
                                     is_home_mv.eq(req_is_home), cnt.eq(0), gt.eq(0), why.eq(WHY_NONE)]
                        m.d.sync += post(1, Cat(req_cause, C(0, 2), req_row, (self.epoch + 1)[0:8]))
                        m.next = "LEAD"
            with m.State("LEAD"):
                m.d.comb += st_code.eq(1)
                m.d.sync += cnt.eq(cnt + 1)
                with m.If(cnt == self.gate_lead - 1):
                    m.next = "PUSH"
                with m.If(abort):
                    m.next = "IDLE"
            with m.State("PUSH"):
                m.d.comb += st_code.eq(2)
                with m.If((k_op != 0) | (ins_ok & ~mine_pend)):
                    m.d.comb += pushing.eq(1)
                    m.d.sync += k_op.eq(k_op + 1)
                    with m.If(k_op == n_ops - 1):
                        m.d.sync += [mine_pend.eq(1), ahead.eq(pend_next), cnt.eq(0)]
                        m.next = "REPLY"
                with m.If(abort):
                    m.next = "IDLE"
            with m.State("REPLY"):
                m.d.comb += st_code.eq(3)
                m.d.sync += cnt.eq(cnt + 1)
                with m.If(mine_done):
                    with m.If(mine_ovf):
                        m.d.sync += [fault.eq(1), why.eq(WHY_OVF), faults.eq(faults + 1)]
                        m.d.sync += post(2, Cat(Mux(gt[DUR_UNIT_LOG2 + 13:].any(), 0x1FFF, gt[DUR_UNIT_LOG2:DUR_UNIT_LOG2 + 13]), C(RES_OVF, 3), self.epoch))
                        m.next = "FAULT"
                    with m.Else():
                        m.d.sync += cnt.eq(0)
                        with m.If(row[1:3] != 0):
                            m.d.sync += [band_ovr.eq(1),
                                         band_bits.eq(Array([C(0, 3), C(2, 3), C(4, 3), C(1, 3)])[row[1:3]])]
                        m.next = "SETTLE"
                with m.Elif(cnt[self.timeout_log2]):
                    m.d.sync += [fault.eq(1), why.eq(WHY_TIMEOUT), faults.eq(faults + 1)]
                    m.d.sync += post(2, Cat(C(0x1FFF, 13), C(RES_TIMEOUT, 3), self.epoch))
                    m.next = "FAULT"
                with m.If(abort):
                    m.next = "IDLE"
            with m.State("SETTLE"):
                m.d.comb += st_code.eq(4)
                m.d.sync += cnt.eq(cnt + 1)
                with m.If(cnt == (1 << self.settle_log2) - 1):
                    same = (row[1:11] == home_row[1:11]) & home_v
                    home_now = is_home_mv | same
                    m.d.sync += [self.epoch.eq(self.epoch + 1), moves.eq(moves + 1), tim.eq(gt + 1),
                                 at_home.eq(home_now), cur_hold.eq(row[0]),
                                 dwell.eq(dwl), dwell_on.eq((dwl != 0) & ~home_now), dsub.eq(0)]
                    with m.If(row[7]): m.d.sync += rx_prof.eq(row[8:11])
                    with m.If(row[3]): m.d.sync += tx_prof.eq(row[4:7])
                    m.d.comb += self.lo_change.eq(1)
                    new_mhz = Signal(13, name="lo_new_mhz"); new_frac = Signal(name="lo_new_frac")
                    pk = row[8:11]
                    with m.If(home_now):
                        m.d.comb += [new_mhz.eq(self.home_mhz), new_frac.eq(0)]
                    with m.Elif(row[7]):
                        m.d.comb += [new_mhz.eq(Mux(ft_v.bit_select(pk, 1), ft_mhz[pk][0:13], 0)),
                                     new_frac.eq(ft_v.bit_select(pk, 1) & ft_mhz[pk][13])]
                    with m.Else():
                        m.d.comb += [new_mhz.eq(rx_mhz), new_frac.eq(rx_frac)]
                    if self.epoch_tags:
                        m.d.sync += [rx_mhz.eq(new_mhz), rx_frac.eq(new_frac)]
                    m.d.sync += post(2, Cat(Mux(gt[DUR_UNIT_LOG2 + 13:].any(), 0x1FFF,
                                                gt[DUR_UNIT_LOG2:DUR_UNIT_LOG2 + 13]), C(RES_OK, 3),
                                            (self.epoch + 1)[0:8]), new_mhz if self.epoch_tags else None)
                    m.next = "IDLE"
                with m.If(abort):
                    m.next = "IDLE"
            with m.State("FAULT"):
                m.d.comb += st_code.eq(5)
                m.d.comb += tq_flush.eq(1)          # a queued time would be stale by the time the fault clears
                with m.If(is_ctl & self.cmd[0] & ~mine_pend):
                    m.d.sync += [fault.eq(0)]
                    m.next = "IDLE"
                with m.If(abort):
                    m.next = "IDLE"
        with m.If(~fsm.ongoing("IDLE") & is_go & ~is_go_timed):   # busy (or faulted): refused, nothing changes
            m.d.sync += refuse(Mux(fault, WHY_FAULT, WHY_BUSY))
        m.d.comb += abort.eq(~self.resetb & ~fsm.ongoing("IDLE") & ~(fsm.ongoing("PUSH") & (k_op != 0)))
        moving = fsm.ongoing("PUSH") | fsm.ongoing("REPLY") | fsm.ongoing("SETTLE")
        with m.If(~fsm.ongoing("IDLE") & ~fsm.ongoing("FAULT")):
            m.d.sync += gt.eq(Mux(gt.all(), gt, gt + 1))
        # BLE shift of the epoch's window (registered from rx_mhz): home_mhz + 2 s MHz, s in shift_range
        ble_valid = Signal(init=1); ble_s = Signal(signed(7))
        if self.epoch_tags:
            d = Signal(signed(14), name="lo_d")
            m.d.comb += d.eq(rx_mhz - self.home_mhz)
            bv = Signal(name="lo_bv")
            m.d.comb += bv.eq((rx_mhz != 0) & ~rx_frac & ~d[0] & (d >= 2 * self.shift_min) & (d <= 2 * self.shift_max))
            m.d.sync += [ble_valid.eq(bv), ble_s.eq(Mux(bv, d[1:8], 0))]
        m.d.comb += self.lo_ble.eq(Cat(ble_s, ble_valid))
        m.d.comb += [self.moving.eq(moving), self.gate.eq(~fsm.ongoing("IDLE")),
                     self.away_hold.eq(~at_home & cur_hold & ~(self.slots_ok & ble_valid))]

        # ---- AD9361 reset: back to the power-up state ----------------------------------------------------------
        with m.If(~self.resetb):
            m.d.sync += [p004_v.eq(0), fl_rx.eq(0), fl_tx.eq(0), at_home.eq(1), home_v.eq(0), dwell_on.eq(0),
                         band_ovr.eq(0), ctl_home.eq(0), fault.eq(0), rx_mhz.eq(self.home_mhz), rx_frac.eq(0), ft_v.eq(0),
                         at_v.eq(0)]
            m.d.comb += tq_flush.eq(1)
            with m.If(abort):
                m.d.sync += [why.eq(WHY_RESET)] + post(2, Cat(C(0, 13), C(RES_ABORT, 3), self.epoch))

        # ---- registers -----------------------------------------------------------------------------------------
        m.d.comb += [
            self.stat.eq(Cat(self.gate, moving, fault, at_home, self.away_hold, home_v, dwell_on, band_ovr,
                             rx_prof, rx_ready, tx_prof, tx_ready, p004_v, st_code, why, self.epoch)),
            self.cnt.eq(Cat(moves, refused, faults)), self.tim.eq(tim),
            self.aux.eq(Cat(dwell, tq_level, pend_host, skid_drops)),
            self.freq.eq(Cat(rx_mhz, rx_frac, ble_valid, ble_s, at_v, C(0, 1), ft_v) if self.epoch_tags else 0)]
        return m
