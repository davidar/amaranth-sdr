"""TimedTx: when a link layer's frame goes out. A PDU at a given sample time, or a fixed time after the end of a
received frame (T_IFS), with an address match for active scanning.

The two ways to start a frame are the ones a radio peripheral gives a link layer (a timer compare that enables the
transmitter, and an "end of receive -> transmit after T_IFS" shortcut). This block only decides the clock in which
the frame starts and holds its bytes; the modulator, the transmit chain's owner and the host interface are outside.

Time: `now` counts input samples (any width, `time_bits`); `now_stb` marks the clocks in which it is valid. The
trigger is the clock where `now_stb` comes with `now` == the armed time.

Buffer: two banks of 512 bytes (a PDU is at most 257: header, 251 octets, MIC). `push_stb` writes `push_data` to the
fill bank. Arming takes the fill bank and its byte count for the armed frame and switches pushes to the other bank, so
the next PDU can be prepared while one waits. The transmitter reads the armed bank: `rd_pos` -> `rd_data` one clock
later (`rd_hold` reads position 0), `count` bytes.

Arming (one-clock strobes; every one, refused or not, empties the fill bank):
  arm_at      transmit at `t`. Accepted when t - now (mod 2^time_bits) is in [2, 2^(time_bits-1)); else LATE.
  arm_after   transmit `d` samples after the end of the next frame from the receivers selected by `sel` (one bit per
              receiver); `need_crc`: only after a frame with a good CRC. d >= 2, else LATE.
  cancel      drops an armed frame that has not triggered (CANCELLED).
An arm while a frame is armed or on the air is refused (ARMED) and leaves that frame alone.
`meta` is carried with the frame, untouched: its value at the arm strobe appears as `f_meta` until the frame ends and
in the frame's results. Use it for whatever the transmitter needs per frame (a channel, a power setting).

Match (for arm_after; levels, sampled as frames arrive): with `match_en` the arm fires only on a frame whose PDU type
(header byte 0 [3:0]) has its bit set in `match_types` and whose bytes 2..7 equal `match_addr` (byte 2 the least
significant: AdvA of an advertising PDU); other frames are ignored and the arm stays. Only the receivers listed in
`match_rx` feed the match; an arm on another receiver never fires while the match is on. With `match_rearm` an
arm_after frame goes back to waiting (same bytes, same d and receivers, sequence number + 1) after it is done,
pre-empted or refused at the trigger, instead of ending.

Transmit chain: `req` for one clock at the trigger. `grant` in the same clock starts the frame (SENT); without it
the frame is dropped: INHIBITED if `inhibited` is high in that clock, else BUSY. While on the air, `preempted` or
`done` (pulses from the transmitter) end it.

Results: a stream (r_valid / r_ready) of (r_t, r_status, r_seq, r_meta), four deep. r_t is the armed time (0 for an
arm_after that never triggered); for a refused arm it is the `t` input at the strobe, whichever arm it was. r_meta is
the frame's; for a refused arm, `meta` at the strobe. r_seq (8 bits) tells frames apart: a counter that advances at
every accepted arm, every LATE refusal and every re-arm. A frame's results carry the value after its own advance (the
first accepted frame reports 1); a LATE refusal carries the value before it (a first LATE reports 0); an ARMED refusal
carries the armed frame's value.
"""
from amaranth import *
from amaranth.lib import memory
from amaranth.lib.fifo import SyncFIFO

__all__ = ["TimedTx", "STATUS", "ST_SENT", "ST_BUSY", "ST_INHIBITED", "ST_LATE", "ST_PREEMPTED", "ST_CANCELLED",
           "ST_ARMED", "ST_DONE"]

ST_SENT, ST_BUSY, ST_INHIBITED, ST_LATE, ST_PREEMPTED, ST_CANCELLED, ST_ARMED, ST_DONE = range(8)
STATUS = ["sent", "busy", "inhibited", "late", "preempted", "cancelled", "armed", "done"]


class TimedTx(Elaboratable):
    """n_rx: receivers whose frame ends can start a frame. match_rx: positions of the receivers whose bytes feed the
    match (default all). meta_bits: width of the per-frame `meta`. time_bits: width of `now`."""

    def __init__(self, n_rx, match_rx=None, meta_bits=8, time_bits=24):
        self.n_rx = n_rx
        self.match_rx = list(range(n_rx)) if match_rx is None else list(match_rx)
        self.meta_bits = meta_bits
        self.time_bits = time_bits
        # buffer
        self.push_data = Signal(8); self.push_stb = Signal()
        # arming
        self.meta = Signal(meta_bits)
        self.arm_at = Signal(); self.arm_after = Signal(); self.cancel = Signal()
        self.t = Signal(time_bits); self.d = Signal(16); self.sel = Signal(n_rx); self.need_crc = Signal()
        # match
        self.match_addr = Signal(48); self.match_types = Signal(16); self.match_en = Signal()
        self.match_rearm = Signal()
        # time and receivers (receiver k's byte: bits 8k..8k+7 of rx_data)
        self.now = Signal(time_bits); self.now_stb = Signal()
        self.rx_eof = Signal(n_rx); self.rx_crc_ok = Signal(n_rx)
        self.rx_sof = Signal(n_rx); self.rx_stb = Signal(n_rx); self.rx_data = Signal(8 * n_rx)
        # transmit chain
        self.req = Signal(); self.grant = Signal(); self.inhibited = Signal()
        self.preempted = Signal(); self.done = Signal()
        # the armed frame
        self.armed = Signal(); self.f_meta = Signal(meta_bits); self.count = Signal(9)
        self.rd_pos = Signal(9); self.rd_hold = Signal(); self.rd_data = Signal(8)
        # results
        self.r_valid = Signal(); self.r_ready = Signal()
        self.r_t = Signal(time_bits); self.r_status = Signal(8); self.r_seq = Signal(8)
        self.r_meta = Signal(meta_bits)

    def elaborate(self, platform):
        m = Module()
        tb, mb, nb = self.time_bits, self.meta_bits, self.n_rx

        # ---- buffer: 2 banks x 512 bytes ----------------------------------------------------------------------
        m.submodules.buf = buf = memory.Memory(shape=8, depth=1024, init=[])
        wr = buf.write_port(); rd = buf.read_port(domain="sync")
        fbank = Signal(); fill = Signal(9); tbank = Signal()
        m.d.comb += [wr.addr.eq(Cat(fill, fbank)), wr.data.eq(self.push_data), wr.en.eq(self.push_stb)]
        with m.If(wr.en):
            m.d.sync += fill.eq(fill + 1)
        m.d.comb += [rd.addr.eq(Cat(Mux(self.rd_hold, 0, self.rd_pos), tbank)), rd.en.eq(1),
                     self.rd_data.eq(rd.data)]

        # ---- results -------------------------------------------------------------------------------------------
        m.submodules.resq = resq = SyncFIFO(width=tb + 8 + 8 + mb, depth=4)
        seq = Signal(8); t = Signal(tb)

        def result(status, tt=None, meta=None):
            code = Signal(8, name="res_code")
            return [code.eq(status),
                    resq.w_data.eq(Cat(t if tt is None else tt, code, seq, self.f_meta if meta is None else meta)),
                    resq.w_en.eq(1)]

        m.d.comb += [self.r_valid.eq(resq.r_rdy), resq.r_en.eq(self.r_ready),
                     Cat(self.r_t, self.r_status, self.r_seq, self.r_meta).eq(resq.r_data)]

        # ---- the armed receivers' frame bytes, for the match -----------------------------------------------------
        S_IDLE, S_AT, S_AFTER, S_AIR = range(4)
        st = Signal(2)
        d = Signal(16); w_crc = Signal(); is_after = Signal(); wsel = Signal(nb)
        m.d.comb += self.armed.eq(st != S_IDLE)
        lead = Signal(tb)
        m.d.comb += lead.eq(self.t - self.now)
        sel_sof = Signal(); sel_stb = Signal(); sel_data = Signal(8)
        mr = self.match_rx
        m.d.comb += [sel_sof.eq(Cat(*(self.rx_sof[k] & wsel[k] for k in mr)).any()),
                     sel_stb.eq(Cat(*(self.rx_stb[k] & wsel[k] for k in mr)).any())]
        or_data = C(0, 8)
        for k in mr:
            or_data = or_data | (self.rx_data[8 * k:8 * k + 8] & wsel[k].replicate(8))
        m.d.comb += sel_data.eq(or_data)

        # type mask + the 6 bytes after the header, compared byte by byte as the frame comes in
        mcnt = Signal(4); mok = Signal()             # bytes of the frame so far (stops at 8); all equal so far
        abyte = Signal(8)
        m.d.comb += abyte.eq(Array([C(0, 8)] * 2 + [self.match_addr[8 * k:8 * k + 8] for k in range(6)])[mcnt[0:3]])
        with m.If(self.arm_after & (st == S_IDLE)):  # an accepted arm: a frame already in flight never matches
            m.d.sync += mok.eq(0)
        with m.Elif(sel_sof):
            m.d.sync += [mcnt.eq(0), mok.eq(1)]
        with m.Elif(sel_stb & ~mcnt[3]):
            m.d.sync += mcnt.eq(mcnt + 1)
            with m.If(mcnt == 0):
                with m.If(~self.match_types.bit_select(sel_data[0:4], 1)):
                    m.d.sync += mok.eq(0)
            with m.Elif((mcnt != 1) & (sel_data != abyte)):
                m.d.sync += mok.eq(0)
        matched = Signal()
        m.d.comb += matched.eq(mok & mcnt[3])
        eof_hit = Signal()
        m.d.comb += eof_hit.eq((self.rx_eof & wsel & (self.rx_crc_ok | ~w_crc.replicate(nb))).any()
                               & (~self.match_en | matched))

        # ---- arm / trigger ----------------------------------------------------------------------------------------
        def arm():
            return [self.f_meta.eq(self.meta), self.count.eq(fill),
                    tbank.eq(fbank), fbank.eq(~fbank), fill.eq(0), seq.eq(seq + 1)]

        again = Signal()                             # re-arm: an arm_after frame that ended waits again
        m.d.comb += again.eq(is_after & self.match_rearm)
        end = [st.eq(Mux(again, S_AFTER, S_IDLE)), t.eq(Mux(again, 0, t)), seq.eq(seq + again)]
        arm_at, arm_after = self.arm_at, self.arm_after
        with m.If(arm_at | arm_after):
            m.d.sync += fill.eq(0)
        with m.If((arm_at | arm_after) & (st != S_IDLE)):
            m.d.comb += result(ST_ARMED, tt=self.t, meta=self.meta)
        with m.Elif(arm_at & ((lead < 2) | lead[-1])):
            m.d.comb += result(ST_LATE, tt=self.t, meta=self.meta)
            m.d.sync += seq.eq(seq + 1)
        with m.Elif(arm_after & (self.d < 2)):
            m.d.comb += result(ST_LATE, tt=self.t, meta=self.meta)
            m.d.sync += seq.eq(seq + 1)
        with m.Elif(arm_at):
            m.d.sync += [t.eq(self.t), st.eq(S_AT), is_after.eq(0)] + arm()
        with m.Elif(arm_after):
            m.d.sync += [d.eq(self.d), w_crc.eq(self.need_crc), st.eq(S_AFTER), t.eq(0), is_after.eq(1),
                         wsel.eq(self.sel)] + arm()
        with m.Elif(self.cancel & ((st == S_AT) | (st == S_AFTER))):
            m.d.comb += result(ST_CANCELLED)
            m.d.sync += st.eq(S_IDLE)
        with m.Elif(st == S_AFTER):
            with m.If(eof_hit):
                m.d.sync += [t.eq(self.now + d), st.eq(S_AT)]
        with m.Elif(st == S_AT):
            with m.If(self.now_stb & (self.now == t)):
                m.d.comb += self.req.eq(1)
                with m.If(self.grant):
                    m.d.comb += result(ST_SENT)
                    m.d.sync += st.eq(S_AIR)
                with m.Else():
                    m.d.comb += result(Mux(self.inhibited, ST_INHIBITED, ST_BUSY))
                    m.d.sync += end
        with m.Elif(st == S_AIR):
            with m.If(self.preempted):
                m.d.comb += result(ST_PREEMPTED)
                m.d.sync += end
            with m.Elif(self.done):
                m.d.comb += result(ST_DONE)
                m.d.sync += end
        return m
