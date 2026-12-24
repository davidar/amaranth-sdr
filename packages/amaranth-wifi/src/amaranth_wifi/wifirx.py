r"""WifiCsi: a Wi-Fi OFDM channel-state receiver (docs/WIFI_NOTES.md "Gateware plan"); words tagged source 53 by default.

Deprecated: WifiApRx(csi=True) (aprx.py, docs/APRX_NOTES.md "Channel-state reports") sends the same records, in the
same format and with the same record gate, rate limiter and command fields 3-6, from the access point receiver's
own channel estimate, so a design needs one OFDM receiver instead of two. WifiCsi stays for this release as the
reference those reports are compared with (apcsicmp.py) and will be removed in 0.2.0. fixed.py, the record format
and the host-side tools stay.

    60 MS/s complex window --> WifiFront (mixer to the Wi-Fi channel, /3, detector) --> sample buffer
                                                                                  \--> WifiProc --> words

Commands (opcode 0x40 by default, WifiCsi(opcode=)): [23:20] field, [15:0] value
    0  NCO increment, low half (held until field 1)
    1  NCO increment, high half: the 32-bit increment (channel centre - LO, as a fraction of 60 MHz) takes effect
    2  power gate K (8 bits): a detection needs 8 P > K floor (default 52, fixed.FLOOR_K)
    3  control: [0] enable (a disabled receiver is held in reset), [3:1] channel label copied into each record
    4  record gate: [7:0] minimum LTF SNR, signed, 0.25 dB units (0 = gate off). A frame that passed L-SIG is sent
       only if (parity, legal RATE, LENGTH >= 14 and SNR >= the minimum) or its FCS passed (fixed.gate_pass)
    5  rate limiter: [7:0] N records at most per window (0 = off), [12:8] log2 of the window in 20 MS/s samples of
       the record's LTF position (max 23) (fixed.Limiter)
    6  CFO gate: [7:0] maximum |CFO|, unsigned, 2.56 kHz units (= 128 of the record's 20 Hz units; reset 49 =
       125.44 kHz; 0 = off). Part of the record gate: sent only if (the field 4 test and |CFO| <= maximum) or the
       FCS passed (fixed.gate_drop; a frame the SNR half stops counts as gated, one only the CFO half stops as
       cfo_gated)
Reset values: Wi-Fi channel 1 at LO 2429 MHz (increment for -17 MHz), K 52, enabled, label 1, minimum SNR 6 dB, maximum |CFO| 125.44 kHz,
16 records per 2^20 samples (52.4 ms).

Output: source-53 records on a valid/ready word interface (the caller's priority chain decides when a word goes),
exactly fixed.record_words: 0 SOF timestamp (`now` units, of the LTF start), CFO/SNR, rate/length/flags,
HT-SIG, CSI exponent and mean, 52 CSI words, the first 24 PSDU bytes when the FCS of a 6 or 9 Mbit/s frame passed,
and EOF. Between records, every 2^20 samples (20 MS/s, 52.4 ms), a status record of six kind-3 words
(fixed.status_words: [23:21] index, [15:0] counter): records stopped by the gate's SNR half, by the limiter,
overflowed frames, candidates dropped by a full candidate FIFO, L-SIG decodes, records stopped by the CFO half. 16-bit counters from reset, wrapping. The timestamp base is `now` at the first input sample after reset (or enable).
"""
import warnings

from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out
from amaranth.hdl import ResetInserter

from . import fixed as fx
from .wififront import WifiFront, SB_BITS, RAIL_WBITS, IDX
from .wifiproc import WifiProc

CMD_WIFI = 0x40
INC_DEFAULT = fx.inc_for(2412e6 - 2429e6)
CHAN_DEFAULT = 1


class _Core(Elaboratable):
    def __init__(self, block, nblk, debug, source=fx.SRC_WIFI):
        self.block, self.nblk, self.debug, self.source = block, nblk, debug, source
        self.i_in = Signal(signed(12)); self.q_in = Signal(signed(12)); self.stb_in = Signal()
        self.inc = Signal(32); self.floor_k = Signal(8); self.chan = Signal(3); self.now = Signal(24)
        self.min_snr = Signal(8); self.max_cfo = Signal(8); self.lim_n = Signal(8); self.lim_w = Signal(5)
        self.gated = Signal(16); self.limited = Signal(16); self.cfo_gated = Signal(16)
        self.word = Signal(32); self.valid = Signal(); self.ready = Signal()
        self.ovf = Signal(16); self.cand_drops = Signal(16); self.frames = Signal(16)
        self.dbg_stb = Signal(); self.dbg_code = Signal(8); self.dbg_val = Signal(signed(64))

    def elaborate(self, platform):
        m = Module()
        m.submodules.front = fr = WifiFront(self.block, self.nblk)
        m.submodules.proc = pr = WifiProc(debug=self.debug, source=self.source)
        m.submodules.sb = sb = memory.Memory(shape=32, depth=1 << SB_BITS, init=[])
        sbw = sb.write_port(); sbr = sb.read_port()
        m.submodules.rr = rr = memory.Memory(shape=32, depth=1 << RAIL_WBITS, init=[])
        rrw = rr.write_port(); rrr = rr.read_port()
        m.d.comb += [
            fr.i_in.eq(self.i_in), fr.q_in.eq(self.q_in), fr.stb_in.eq(self.stb_in), fr.inc.eq(self.inc),
            fr.floor_k.eq(self.floor_k),
            sbw.addr.eq(fr.sb_addr), sbw.data.eq(fr.sb_data), sbw.en.eq(fr.sb_en),
            rrw.addr.eq(fr.rr_addr), rrw.data.eq(fr.rr_data), rrw.en.eq(fr.rr_en),
            pr.cand.eq(fr.cand), pr.cand_valid.eq(fr.cand_valid), fr.cand_ready.eq(pr.cand_ready),
            pr.yn.eq(fr.yn), pr.rn.eq(fr.rn),
            sbr.addr.eq(pr.sb_raddr), pr.sb_rdata.eq(sbr.data),
            rrr.addr.eq(pr.rr_raddr), pr.rr_rdata.eq(rrr.data),
            pr.chan.eq(self.chan), pr.min_snr.eq(self.min_snr), pr.max_cfo.eq(self.max_cfo), pr.lim_n.eq(self.lim_n), pr.lim_w.eq(self.lim_w),
            pr.cand_drops.eq(fr.cand_drops), self.gated.eq(pr.gated), self.limited.eq(pr.limited), self.cfo_gated.eq(pr.cfo_gated),
            self.word.eq(pr.word), self.valid.eq(pr.valid), pr.ready.eq(self.ready),
            self.ovf.eq(pr.ovf), self.cand_drops.eq(fr.cand_drops), self.frames.eq(pr.frames),
            self.dbg_stb.eq(pr.dbg_stb), self.dbg_code.eq(pr.dbg_code), self.dbg_val.eq(pr.dbg_val),
        ]
        # timestamp base: `now` at the first input sample
        base = Signal(24); got = Signal()
        with m.If(self.stb_in & ~got):
            m.d.sync += [base.eq(self.now), got.eq(1)]
        m.d.comb += pr.ts_base.eq(base)
        return m


class WifiCsi(wiring.Component):
    def __init__(self, block=fx.FLOOR_BLOCK, nblk=fx.FLOOR_NBLK, debug=False, en_reset=1, opcode=CMD_WIFI,
                 source=fx.SRC_WIFI):
        # en_reset: the receiver's enable after reset (command field 3 bit 0). 0 = held (reset + no strobes) until
        # the host enables it (a staged start-up that brings blocks up one at a time).
        # opcode: the command words' [31:24] this receiver answers; source: the 6-bit tag in [31:26] of its words.
        warnings.warn("WifiCsi is deprecated and will be removed in amaranth-wifi 0.2.0: use WifiApRx(csi=True), "
                      "which sends the same records (docs/APRX_NOTES.md, \"Channel-state reports\")",
                      DeprecationWarning, stacklevel=2)
        self.block, self.nblk, self.debug, self.en_reset = block, nblk, debug, en_reset
        self.opcode, self.source = opcode, source
        super().__init__({
            "i_in": In(signed(12)), "q_in": In(signed(12)), "stb_in": In(1), "now": In(24),
            "cmd": In(32), "cmd_stb": In(1),
            "word": Out(32), "valid": Out(1), "ready": In(1),
            "ovf": Out(16), "cand_drops": Out(16), "frames": Out(16), "enabled": Out(1),
            "gated": Out(16), "limited": Out(16), "cfo_gated": Out(16),
            "dbg_stb": Out(1), "dbg_code": Out(8), "dbg_val": Out(signed(64)),
        })

    def elaborate(self, platform):
        m = Module()
        inc = Signal(32, init=INC_DEFAULT); inc_lo = Signal(16); k = Signal(8, init=fx.FLOOR_K)
        en = Signal(init=self.en_reset); chan = Signal(3, init=CHAN_DEFAULT)
        min_snr = Signal(8, init=fx.MIN_SNR_Q & 0xFF); lim_n = Signal(8, init=fx.LIM_N); lim_w = Signal(5, init=fx.LIM_W)
        max_cfo = Signal(8, init=fx.MAX_CFO_Q)
        with m.If(self.cmd_stb & (self.cmd[24:32] == self.opcode)):
            v = self.cmd[0:16]
            with m.Switch(self.cmd[20:24]):
                with m.Case(0):
                    m.d.sync += inc_lo.eq(v)
                with m.Case(1):
                    m.d.sync += inc.eq(Cat(inc_lo, v))
                with m.Case(2):
                    m.d.sync += k.eq(v[:8])
                with m.Case(3):
                    m.d.sync += [en.eq(v[0]), chan.eq(v[1:4])]
                with m.Case(4):
                    m.d.sync += min_snr.eq(v[:8])
                with m.Case(5):
                    m.d.sync += [lim_n.eq(v[:8]), lim_w.eq(v[8:13])]
                with m.Case(6):
                    m.d.sync += max_cfo.eq(v[:8])
        core = _Core(self.block, self.nblk, self.debug, self.source)
        m.submodules.core = ResetInserter(~en)(core)
        m.d.comb += [
            core.i_in.eq(self.i_in), core.q_in.eq(self.q_in), core.stb_in.eq(self.stb_in & en), core.now.eq(self.now),
            core.inc.eq(inc), core.floor_k.eq(k), core.chan.eq(chan),
            core.min_snr.eq(min_snr), core.max_cfo.eq(max_cfo), core.lim_n.eq(lim_n), core.lim_w.eq(lim_w),
            self.gated.eq(core.gated), self.limited.eq(core.limited), self.cfo_gated.eq(core.cfo_gated),
            self.word.eq(core.word), self.valid.eq(core.valid & en), core.ready.eq(self.ready),
            self.ovf.eq(core.ovf), self.cand_drops.eq(core.cand_drops), self.frames.eq(core.frames),
            self.enabled.eq(en),
            self.dbg_stb.eq(core.dbg_stb), self.dbg_code.eq(core.dbg_code), self.dbg_val.eq(core.dbg_val),
        ]
        return m
