"""802.15.4 lower MAC for a radio co-processor: CSMA-CA with CCA, ACK wait, frame pending by source match.

Blocks meant to sit beside a bank of ZigbeeRx slots and one ZigbeeTx (see docs/MAC_NOTES.md for the design, timings and the host contract):

- `AckFilter`, one per 802.15.4 slot: decides at the receiver's end of frame whether the frame asks us for an
  acknowledgement (incoming frame filtering on the destination PAN and address, AR set, not an ACK itself) and
  holds the sequence number to echo.
- `FrameParse`, one per 802.15.4 slot, beside AckFilter: walks the MAC header of each received frame and
  holds frame type, frame-pending bit, sequence number, source address mode and address, and whether
  the frame is a Data Request command (id 0x04), including frames with an auxiliary security header.
- `FrameParseBank`, one for many slots: FrameParse folded onto a tagged event stream (one slot's sof or byte per
  clock, as a folded receiver bank such as `fold.ZigbeeRxBank` reports them), each slot's parser state in LUT RAM
  (`amaranth_dsp.fold.SlotState`), its fields read through combinational read ports by slot number.
- `SrcMatch`, one: the host-written source match table (8 short, 8 extended addresses) and the decision
  whether an automatic ACK carries Frame Pending.
- `MacTx`, one: unslotted CSMA-CA (802.15.4-2015 6.2.5.1) in front of host transmissions, the ACK wait
  after a frame with AR set, and one result per host-initiated 802.15.4 transmission.

`parse_header` is the Python reference for FrameParse (the tests check the gateware against it).
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

# ---- host interface (opcodes 0x23-0x2F and cfg 24-31 belong to the MAC) ------------------------------
CMD_PUSH3 = 0x23          # push cmd[7:0], cmd[15:8], cmd[23:16] into the TX buffer, in that order
CMD_SRC_SHORT = 0x24      # [15:0] short address, [18:16] entry, [23] valid
CMD_SRC_EXT = 0x25        # [15:0] 16 bits of the address, [17:16] which (0 = bits 15:0), [20:18] entry, [23] valid
CMD_SRC_CLEAR = 0x26      # [0] invalidate all short entries, [1] all extended entries

CFG_MAC = 24              # b0 CSMA-CA on host CMD_GO, b1 frame pending on every Data Request ACK,
                          # b2 CCA uses energy (mode 1), b3 CCA uses carrier sense (a frame being received)
CFG_CCA_THRESH = 25       # energy threshold, ZigbeeRx.energy units (log power, 8 per octave); busy if mean > it
CFG_MAX_BACKOFFS = 26     # macMaxCSMABackoffs
CFG_BE = 27               # [3:0] macMinBE, [7:4] macMaxBE
CFG_ACK_WAIT = 28         # macAckWaitDuration in symbols (16 us)
MAC_CFG_DEFAULTS = {CFG_MAC: 0b1100, CFG_CCA_THRESH: 0xFF, CFG_MAX_BACKOFFS: 4, CFG_BE: 0x53,
                    CFG_ACK_WAIT: 54, 29: 0, 30: 0, 31: 0}

SRC_TX_RESULT = 60        # output word source of the TX result (kind EOF)
ST_ACKED, ST_NO_ACK, ST_CAF, ST_SENT = 0, 1, 2, 3

SYM_CLOCKS = 1920         # one 802.15.4 symbol (16 us) at 120 MHz
UNIT_BACKOFF = 20         # aUnitBackoffPeriod, symbols
CCA_SYMS = 8              # CCA duration, symbols

FT_ACK, FT_CMD = 2, 3
CMDID_DATA_REQUEST = 0x04


def result_payload(status, seq, backoffs, ack_fp=0):
    """Payload of a TX result word: [23:16] status, [15:8] seq, [7] FP of the received ACK, [4:0] busy CCAs."""
    return (status << 16) | (seq << 8) | (ack_fp << 7) | (backoffs & 0x1F)


def _alen(mode):
    return {2: 2, 3: 8}.get(mode, 0)


def parse_header(psdu):
    """Python reference of FrameParse: dict(ftype, fp, ar, seq, src_mode, src, dreq) for a PSDU (FCS optional)."""
    f = bytes(psdu) + bytes(40)
    fc = f[0] | (f[1] << 8)
    ftype, sec, fp, ar, comp = fc & 7, (fc >> 3) & 1, (fc >> 4) & 1, (fc >> 5) & 1, (fc >> 6) & 1
    seqsup, iep = (fc >> 8) & 1, (fc >> 9) & 1
    dmode, ver, smode = (fc >> 10) & 3, (fc >> 12) & 3, (fc >> 14) & 3
    v2 = ver == 2
    seqsup = seqsup and v2
    dp, sp = dmode >= 2, smode >= 2
    if v2:                                   # 802.15.4-2015 Table 7-2
        both_ext = dmode == 3 and smode == 3
        if dp and sp: dpan = (not comp) if both_ext else True
        elif dp: dpan = not comp
        elif sp: dpan = False
        else: dpan = bool(comp)
        span = sp and not comp and not (dp and both_ext)
    else:                                    # 2003/2006: PAN ID compression drops the source PAN only
        dpan, span = dp, sp and not comp
    o_src = 2 + (0 if seqsup else 1) + 2 * dpan + _alen(dmode) + 2 * span
    o_aux = o_src + _alen(smode)
    src = int.from_bytes(f[o_src:o_aux], "little")
    o_cmd = o_aux
    if sec:
        sc = f[o_aux]
        o_cmd = o_aux + 1 + (0 if (v2 and (sc >> 5) & 1) else 4) + [0, 1, 5, 9][(sc >> 3) & 3]
    dreq = ftype == FT_CMD and not iep and o_cmd < len(psdu) and f[o_cmd] == CMDID_DATA_REQUEST
    return dict(ftype=ftype, fp=fp, ar=ar, seq=0 if seqsup else f[2], src_mode=smode, src=src, dreq=int(dreq))


class FrameParse(wiring.Component):
    """Byte-serial MAC header walker; outputs are valid once the header has gone past and are held until the
    next `sof` (so at the receiver's `eof` they describe the frame just ended). Bytes must be at least 2 clocks
    apart (the receiver's are 32 us apart). Frames with IEs present are never Data Requests here."""
    sof: In(1); data: In(8); stb: In(1)
    ftype: Out(3); fp: Out(1); ar: Out(1); seq: Out(8); src_mode: Out(2); src: Out(64); dreq: Out(1)

    def elaborate(self, platform):
        m = Module()
        idx = Signal(7)
        fc0 = Signal(8); fc1 = Signal(8)
        comp = fc0[6]; sec = fc0[3]
        seqsup_b = fc1[0]; iep = fc1[1]; dmode = fc1[2:4]; ver = fc1[4:6]; smode = fc1[6:8]
        v2 = ver == 2
        seqsup = seqsup_b & v2
        dp = dmode[1]; sp = smode[1]; both_ext = (dmode == 3) & (smode == 3)
        dpan = Mux(v2, Mux(dp & sp, Mux(both_ext, ~comp, 1), Mux(dp, ~comp, Mux(sp, 0, comp))), dp)
        span = Mux(v2, sp & ~comp & ~(dp & both_ext), sp & ~comp)

        def alen(mode):
            return Mux(mode == 3, 8, Mux(mode == 2, 2, 0))

        # Offsets from the frame control, registered (stable from the clock after byte 1).
        o_src = Signal(7); o_aux = Signal(7); o_cmd_sec = Signal(7); sec_seen = Signal()
        m.d.sync += [o_src.eq(2 + ~seqsup + (dpan << 1) + alen(dmode) + (span << 1)),
                     o_aux.eq(o_src + alen(smode))]
        o_cmd = Mux(sec, o_cmd_sec, o_aux)
        cmd_known = ~sec | sec_seen

        src_b = [Signal(8, name=f"src{k}") for k in range(8)]
        m.d.comb += [self.src.eq(Cat(*src_b)), self.src_mode.eq(smode), self.ftype.eq(fc0[0:3]),
                     self.fp.eq(fc0[4]), self.ar.eq(fc0[5])]
        sk = Signal(7)
        m.d.comb += sk.eq(idx - o_src)
        with m.If(self.sof):
            m.d.sync += [idx.eq(0), self.dreq.eq(0), sec_seen.eq(0), self.seq.eq(0), fc0.eq(0), fc1.eq(0)]
            m.d.sync += [b.eq(0) for b in src_b]
        with m.Elif(self.stb):
            with m.If(idx != 127):
                m.d.sync += idx.eq(idx + 1)
            with m.If(idx == 0):
                m.d.sync += fc0.eq(self.data)
            with m.If(idx == 1):
                m.d.sync += fc1.eq(self.data)
            with m.If((idx == 2) & ~seqsup):
                m.d.sync += self.seq.eq(self.data)
            with m.If((idx >= o_src) & (idx < o_aux)):
                with m.Switch(sk[:3]):
                    for k in range(8):
                        with m.Case(k):
                            m.d.sync += src_b[k].eq(self.data)
            with m.If(sec & (idx == o_aux) & (idx >= 2)):
                kid = self.data[3:5]
                klen = Mux(kid == 3, 9, Mux(kid == 2, 5, kid))
                m.d.sync += [sec_seen.eq(1),
                             o_cmd_sec.eq(o_aux + 1 + Mux(v2 & self.data[5], 0, 4) + klen)]
            with m.If((idx >= 2) & (idx == o_cmd) & cmd_known & (fc0[0:3] == FT_CMD) & ~iep
                      & (self.data == CMDID_DATA_REQUEST)):
                m.d.sync += self.dreq.eq(1)
        return m


FIELDS = {"ftype": 3, "fp": 1, "ar": 1, "seq": 8, "src_mode": 2, "src": 64, "dreq": 1}

# what each FrameParse output is made of in FrameParseBank's per-slot state
_FIELD_STATE = {"ftype": ("fc0",), "fp": ("fc0",), "ar": ("fc0",), "seq": ("seq",), "src_mode": ("fc1",),
                "src": tuple(f"src{k}" for k in range(8)), "dreq": ("dreq",)}


class AckFilterBank(Elaboratable):
    """AckFilter for n slots on a folded receiver's tagged stream: one filter, each slot's state (27 bits) in LUT RAM
    (amaranth_dsp.fold.SlotState). Per slot it is AckFilter decision for decision; `clear[s]` stands for a
    ResetInserter on slot s's AckFilter.

    Main lane (one event per clock): m_slot, m_sof, m_stb, m_data. End lane: e_slot, e_eof, e_crc_ok, e_enable (the
    AckFilter `enable` of slot e_slot). Outputs, combinational, for the slot on the end lane: `ack` (AckFilter.ack
    in the clock of that slot's eof), `seq`, `ack_req` (AckFilter's held outputs of slot e_slot, meant to be read at
    that slot's eof). pan / short / ext as for AckFilter."""

    LAYOUT = {"idx": 5, "ar": 1, "is_ack_frame": 1, "mode": 2, "comp": 1, "seqsup": 1, "ver": 2, "smode": 2, "seq": 8,
              "pan_bcast": 1, "pan_ok": 1, "addr_ok": 1}
    INIT = {"pan_ok": 1, "addr_ok": 1}

    def __init__(self, n):
        self.n = n
        self.m_slot = Signal(range(max(n, 2))); self.m_sof = Signal(); self.m_stb = Signal(); self.m_data = Signal(8)
        self.e_slot = Signal(range(max(n, 2))); self.e_eof = Signal(); self.e_crc_ok = Signal(); self.e_enable = Signal()
        self.pan = Signal(16); self.short = Signal(16); self.ext = Signal(64)
        self.clear = Signal(n)
        self.ack = Signal(); self.seq = Signal(8); self.ack_req = Signal()

    def _layout(self, m, r, tag):
        """AckFilter's frame-control derived layout signals for state view r (same widths as AckFilter)."""
        v2 = Signal(name=f"{tag}_v2"); seq_p = Signal(name=f"{tag}_seq_p"); dpan_p = Signal(name=f"{tag}_dpan_p")
        o_pan = Signal(5, name=f"{tag}_o_pan"); o_addr = Signal(5, name=f"{tag}_o_addr")
        rel = Signal(5, name=f"{tag}_rel")
        dp, sp = r.mode[1], r.smode[1]
        both_ext = (r.mode == 3) & (r.smode == 3)
        m.d.comb += [
            v2.eq(r.ver == 2),
            seq_p.eq(~(v2 & r.seqsup)),
            dpan_p.eq(Mux(v2, dp & Mux(sp, ~(both_ext & r.comp), ~r.comp), dp)),
            o_pan.eq(2 + seq_p),
            o_addr.eq(o_pan + Mux(dpan_p, 2, 0)),
            rel.eq(r.idx - o_addr),
        ]
        return seq_p, dpan_p, o_pan, o_addr, rel

    def elaborate(self, platform):
        from amaranth_dsp.fold import SlotState
        m = Module()
        m.submodules.state = st = SlotState(self.LAYOUT, self.n, {"walk": None, "eof": None}, init=self.INIT, name="af")
        m.d.comb += [st.clear.eq(self.clear), st.wr_slot.eq(self.m_slot), st.rd_slot["walk"].eq(self.m_slot),
                     st.rd_slot["eof"].eq(self.e_slot)]
        r = st.rd["walk"]; w = st.wr
        seq_p, dpan_p, o_pan, o_addr, rel = self._layout(m, r, "w")
        idx, d = r.idx, self.m_data
        pan_b = Array([self.pan[0:8], self.pan[8:16]])
        short_b = Array([self.short[0:8], self.short[8:16]])
        ext_b = Array([self.ext[8 * k:8 * k + 8] for k in range(8)])
        m.d.comb += [w.eq(r), st.wr_en.eq(self.m_sof | self.m_stb)]
        with m.If(self.m_sof):
            m.d.comb += [w.idx.eq(0), w.pan_bcast.eq(1), w.pan_ok.eq(1), w.addr_ok.eq(1)]
        with m.Elif(self.m_stb):
            with m.If(idx != 31):
                m.d.comb += w.idx.eq(idx + 1)
            with m.Switch(idx):
                with m.Case(0):
                    m.d.comb += [w.ar.eq(d[5]), w.is_ack_frame.eq(d[0:3] == 2), w.comp.eq(d[6])]
                with m.Case(1):
                    m.d.comb += [w.mode.eq(d[2:4]), w.seqsup.eq(d[0]), w.ver.eq(d[4:6]), w.smode.eq(d[6:8])]
                with m.Default():
                    pass
            with m.If((idx == 1) & (d[4:6] == 2) & d[0]):
                m.d.comb += w.seq.eq(0)
            with m.If((idx == 2) & seq_p):
                m.d.comb += w.seq.eq(d)
            with m.If(dpan_p & ((idx == o_pan) | (idx == o_pan + 1))):
                m.d.comb += w.pan_bcast.eq(r.pan_bcast & (d == 0xFF))
            with m.If((idx >= 2) & dpan_p & ((idx == o_pan) | (idx == o_pan + 1))):
                with m.If(d != pan_b[(idx - o_pan)[0]]):
                    m.d.comb += w.pan_ok.eq(0)
            with m.If((idx >= 2) & (idx >= o_addr)):
                with m.If((r.mode == 2) & (rel < 2) & (d != short_b[rel[0]])):
                    m.d.comb += w.addr_ok.eq(0)
                with m.If((r.mode == 3) & (rel < 8) & (d != ext_b[rel[:3]])):
                    m.d.comb += w.addr_ok.eq(0)
        # the decision, for the slot on the end lane
        e = st.rd["eof"]
        _, _, _, e_addr, e_rel = self._layout(m, e, "e")
        long_enough = Signal()
        m.d.comb += long_enough.eq((e.idx >= e_addr) & Mux(e.mode == 3, e_rel >= 8, e_rel >= 2))
        m.d.comb += [self.seq.eq(e.seq), self.ack_req.eq(e.ar),
                     self.ack.eq(self.e_eof & self.e_crc_ok & self.e_enable & e.ar & ~e.is_ack_frame & e.mode[1]
                                 & (e.pan_ok | e.pan_bcast) & e.addr_ok & long_enough)]
        return m


class FrameParseBank(Elaboratable):
    """FrameParse for n slots on one tagged event stream: one header walker, each slot's state in LUT RAM.

    The stream carries at most one event per clock: `slot` says whose, `sof` / `stb` (with `data`) what, with sof
    taking precedence as in FrameParse. Per slot the parser is FrameParse decision for decision: a slot's fields read
    through a port equal, in every clock, the outputs of a FrameParse fed that slot's sof / stb / data (bytes of one
    slot at least 2 clocks apart, as for FrameParse). `clear[s]` high stands for a ResetInserter on slot s's
    FrameParse: its events are ignored and its fields read as after reset (0) until its next event after clear falls.

    readers: {port name: FIELDS names} (ftype, fp, ar, seq, src_mode, src, dreq). Each port has `rd_slot[name]` in
    (8 bits; a slot number >= n reads 0, as an out-of-range `Array` index of FrameParse outputs does) and
    `rd[name][field]` out, combinational. A port costs LUT RAM for the bits it names only (`src` is 64).
    """

    def __init__(self, n, readers):
        self.n = n
        self.readers = {k: tuple(v) for k, v in readers.items()}
        for k, v in self.readers.items():
            assert set(v) <= set(FIELDS), (k, v)
        self.slot = Signal(range(max(n, 2))); self.sof = Signal(); self.stb = Signal(); self.data = Signal(8)
        self.clear = Signal(n)
        self.rd_slot = {k: Signal(8, name=f"{k}_slot") for k in self.readers}
        self.rd = {k: {f: Signal(FIELDS[f], name=f"{k}_{f}") for f in v} for k, v in self.readers.items()}

    def elaborate(self, platform):
        from amaranth_dsp.fold import SlotState
        m = Module()
        hdr = {"idx": 7, "fc0": 8, "fc1": 8, "seq": 8, "dreq": 1, "sec_seen": 1, "o_cmd_sec": 7}
        layout = dict(hdr, **{f"src{k}": 8 for k in range(8)})
        lanes = dict({"hdr": tuple(hdr)}, **{f"src{k}": (f"src{k}",) for k in range(8)})
        reads = {"walk": tuple(hdr)}
        for k, fs in self.readers.items():
            reads["r_" + k] = tuple(dict.fromkeys(x for f in fs for x in _FIELD_STATE[f]))
        m.submodules.state = st = SlotState(layout, self.n, reads, lanes=lanes, name="fp")
        m.d.comb += [st.clear.eq(self.clear), st.wr_slot.eq(self.slot), st.rd_slot["walk"].eq(self.slot)]

        # ---- the walker: FrameParse's logic on the read entry (registers -> st.rd["walk"], updates -> st.wr) -----
        r = st.rd["walk"]; w = st.wr
        idx = r.idx; fc0 = r.fc0; fc1 = r.fc1
        comp = fc0[6]; sec = fc0[3]
        seqsup_b = fc1[0]; iep = fc1[1]; dmode = fc1[2:4]; ver = fc1[4:6]; smode = fc1[6:8]
        v2 = ver == 2
        seqsup = seqsup_b & v2
        dp = dmode[1]; sp = smode[1]; both_ext = (dmode == 3) & (smode == 3)
        dpan = Mux(v2, Mux(dp & sp, Mux(both_ext, ~comp, 1), Mux(dp, ~comp, Mux(sp, 0, comp))), dp)
        span = Mux(v2, sp & ~comp & ~(dp & both_ext), sp & ~comp)

        def alen(mode):
            return Mux(mode == 3, 8, Mux(mode == 2, 2, 0))

        # FrameParse registers these offsets from the frame control every clock; a slot's bytes are many clocks
        # apart, so at a byte they are the same function of the entry's frame control
        o_src = Signal(7); o_aux = Signal(7)
        m.d.comb += [o_src.eq(2 + ~seqsup + (dpan << 1) + alen(dmode) + (span << 1)), o_aux.eq(o_src + alen(smode))]
        o_cmd = Mux(sec, r.o_cmd_sec, o_aux)
        cmd_known = ~sec | r.sec_seen
        sk = Signal(7)
        m.d.comb += sk.eq(idx - o_src)
        m.d.comb += [w.idx.eq(idx), w.fc0.eq(fc0), w.fc1.eq(fc1), w.sec_seen.eq(r.sec_seen),
                     w.o_cmd_sec.eq(r.o_cmd_sec), w.seq.eq(r.seq), w.dreq.eq(r.dreq)]
        with m.If(self.sof):
            m.d.comb += [w.idx.eq(0), w.dreq.eq(0), w.sec_seen.eq(0), w.seq.eq(0), w.fc0.eq(0), w.fc1.eq(0),
                         st.wr_en.eq(~0)]
            m.d.comb += [w[f"src{k}"].eq(0) for k in range(8)]
        with m.Elif(self.stb):
            m.d.comb += st.wr_en[0].eq(1)
            with m.If(idx != 127):
                m.d.comb += w.idx.eq(idx + 1)
            with m.If(idx == 0):
                m.d.comb += w.fc0.eq(self.data)
            with m.If(idx == 1):
                m.d.comb += w.fc1.eq(self.data)
            with m.If((idx >= o_src) & (idx < o_aux)):
                with m.Switch(sk[:3]):
                    for k in range(8):
                        with m.Case(k):
                            m.d.comb += [w[f"src{k}"].eq(self.data), st.wr_en[1 + k].eq(1)]
            with m.If(sec & (idx == o_aux) & (idx >= 2)):
                kid = self.data[3:5]
                klen = Mux(kid == 3, 9, Mux(kid == 2, 5, kid))
                m.d.comb += [w.sec_seen.eq(1), w.o_cmd_sec.eq(o_aux + 1 + Mux(v2 & self.data[5], 0, 4) + klen)]
        with m.If(~self.sof & self.stb):
            with m.If((idx == 2) & ~seqsup):
                m.d.comb += w.seq.eq(self.data)
            with m.If((idx >= 2) & (idx == o_cmd) & cmd_known & (fc0[0:3] == FT_CMD) & ~iep
                      & (self.data == CMDID_DATA_REQUEST)):
                m.d.comb += w.dreq.eq(1)

        # ---- reader ports ----------------------------------------------------------------------------------------
        for k, fs in self.readers.items():
            p = "r_" + k
            v = st.rd[p]
            m.d.comb += st.rd_slot[p].eq(self.rd_slot[k])
            out = self.rd[k]
            for f in fs:
                if f == "ftype": m.d.comb += out[f].eq(v.fc0[0:3])
                elif f == "fp": m.d.comb += out[f].eq(v.fc0[4])
                elif f == "ar": m.d.comb += out[f].eq(v.fc0[5])
                elif f == "src_mode": m.d.comb += out[f].eq(v.fc1[6:8])
                elif f == "src": m.d.comb += out[f].eq(Cat(*(v[f"src{j}"] for j in range(8))))
                else: m.d.comb += out[f].eq(v[f])
        return m


class AckFilter(wiring.Component):
    """Watches one 802.15.4 receiver's bytes and decides whether we owe an acknowledgement.

    `ack` (combinational, in the clock of `eof`) = crc_ok & enable & AR set & not an ACK frame & a destination
    address present & destination PAN ours or broadcast (0xFFFF) & destination address ours (short `short` or
    extended `ext`) & the frame long enough to hold it. IEEE 802.15.4-2024 6.6.2 (incoming frame filtering, and the
    rule that valid frames with AR set and not broadcast are acknowledged); a frame to the broadcast short address
    is not ours (`short` is never 0xFFFF on a device), so it is not acknowledged.

    The layout follows the frame version (7.2.2.10): 2003/2006 frames always carry the sequence number and, with a
    destination address, the destination PAN (bytes 3-4, address from 5); version 2 frames may suppress the sequence
    number (Sequence Number Suppression, FC bit 8, 7.2.2.7) and drop the destination PAN as Table 7-2 (7.2.2.6) lays
    it out: both addresses extended with PAN ID Compression set, or a destination address alone with compression set.
    A frame without a destination PAN is taken as ours. FC bit 8 of a 2003/2006 frame is reserved and ignored.

    `seq` holds the sequence number (byte 2) from that byte on, until the next frame; it is 0 for a frame whose
    sequence number is suppressed (an Enh-Ack cannot echo one; a top level that builds Enh-Acks refuses such frames).
    `ack_req` is the frame's AR bit. Addresses are integers as they read in the frame, little-endian (an EUI-64 as
    normally printed). Bytes at least 2 clocks apart; `sof` restarts the walk.
    """
    sof: In(1); data: In(8); stb: In(1); eof: In(1); crc_ok: In(1)
    pan: In(16); short: In(16); ext: In(64); enable: In(1)
    ack: Out(1); seq: Out(8); ack_req: Out(1)

    def elaborate(self, platform):
        m = Module()
        idx = Signal(5)
        ar = Signal(); is_ack_frame = Signal(); mode = Signal(2)
        comp = Signal(); seqsup = Signal(); ver = Signal(2); smode = Signal(2)
        pan_b = Array([self.pan[0:8], self.pan[8:16]])
        short_b = Array([self.short[0:8], self.short[8:16]])
        ext_b = Array([self.ext[8 * k:8 * k + 8] for k in range(8)])
        pan_bcast = Signal()

        # Layout from the frame control field (registered at bytes 0-1, used from byte 2 on): sequence number present,
        # destination PAN present (802.15.4-2015 Table 7-2 for version 2, the 2006 rule otherwise), their offsets
        v2 = Signal(); seq_p = Signal(); dpan_p = Signal(); o_pan = Signal(5); o_addr = Signal(5)
        dp, sp = mode[1], smode[1]
        both_ext = (mode == 3) & (smode == 3)
        m.d.comb += [
            v2.eq(ver == 2),
            seq_p.eq(~(v2 & seqsup)),
            dpan_p.eq(Mux(v2, dp & Mux(sp, ~(both_ext & comp), ~comp), dp)),
            o_pan.eq(2 + seq_p),
            o_addr.eq(o_pan + Mux(dpan_p, 2, 0)),
        ]
        rel = Signal(5)
        m.d.comb += rel.eq(idx - o_addr)

        with m.If(self.sof):
            m.d.sync += [idx.eq(0), pan_bcast.eq(1)]
        with m.Elif(self.stb):
            with m.If(idx != 31):
                m.d.sync += idx.eq(idx + 1)
            with m.Switch(idx):
                with m.Case(0):
                    m.d.sync += [ar.eq(self.data[5]), is_ack_frame.eq(self.data[0:3] == 2), comp.eq(self.data[6])]
                with m.Case(1):
                    m.d.sync += [mode.eq(self.data[2:4]), seqsup.eq(self.data[0]), ver.eq(self.data[4:6]),
                                 smode.eq(self.data[6:8])]
                with m.Default():
                    pass
            with m.If((idx == 1) & (self.data[4:6] == 2) & self.data[0]):
                m.d.sync += self.seq.eq(0)                     # sequence number suppressed
            with m.If((idx == 2) & seq_p):
                m.d.sync += self.seq.eq(self.data)
            with m.If(dpan_p & ((idx == o_pan) | (idx == o_pan + 1))):
                m.d.sync += pan_bcast.eq(pan_bcast & (self.data == 0xFF))
        # PAN comparison is kept separately so that broadcast can override it.
        pan_ok = Signal(init=1)
        with m.If(self.sof):
            m.d.sync += pan_ok.eq(1)
        with m.Elif(self.stb & (idx >= 2) & dpan_p & ((idx == o_pan) | (idx == o_pan + 1))):
            with m.If(self.data != pan_b[(idx - o_pan)[0]]):
                m.d.sync += pan_ok.eq(0)
        addr_ok = Signal(init=1)
        with m.If(self.sof):
            m.d.sync += addr_ok.eq(1)
        with m.Elif(self.stb & (idx >= 2) & (idx >= o_addr)):
            with m.If((mode == 2) & (rel < 2) & (self.data != short_b[rel[0]])):
                m.d.sync += addr_ok.eq(0)
            with m.If((mode == 3) & (rel < 8) & (self.data != ext_b[rel[:3]])):
                m.d.sync += addr_ok.eq(0)
        long_enough = Signal()
        m.d.comb += long_enough.eq((idx >= o_addr) & Mux(mode == 3, rel >= 8, rel >= 2))
        m.d.comb += [
            self.ack_req.eq(ar),
            self.ack.eq(self.eof & self.crc_ok & self.enable & ar & ~is_ack_frame & mode[1]
                        & (pan_ok | pan_bcast) & addr_ok & long_enough),
        ]
        return m


class SrcMatch(wiring.Component):
    """Source address match table and the Frame Pending decision for automatic ACKs.

    `req` (one clock, with mode/addr/dreq valid) -> `pending` two clocks later, held until the next req:
    pending = dreq & (pend_all | short entry match (mode 2) | extended entry match (mode 3)).
    Addresses are integers as they read in the frame, little-endian (an EUI-64 as normally printed).
    """
    cmd: In(32); cmd_stb: In(1)
    req: In(1); mode: In(2); addr: In(64); dreq: In(1); pend_all: In(1)
    pending: Out(1); done: Out(1)

    def __init__(self, n_short=8, n_ext=8):
        self.n_short, self.n_ext = n_short, n_ext
        super().__init__()

    def elaborate(self, platform):
        m = Module()
        op = self.cmd[24:32]
        sv = Signal(self.n_short); ev = Signal(self.n_ext)
        sa = [Signal(16, name=f"short{k}") for k in range(self.n_short)]
        ea = [Signal(64, name=f"ext{k}") for k in range(self.n_ext)]
        with m.If(self.cmd_stb & (op == CMD_SRC_SHORT)):
            with m.Switch(self.cmd[16:19]):
                for k in range(self.n_short):
                    with m.Case(k):
                        m.d.sync += [sa[k].eq(self.cmd[0:16]), sv[k].eq(self.cmd[23])]
        with m.If(self.cmd_stb & (op == CMD_SRC_EXT)):
            with m.Switch(self.cmd[16:21]):
                for k in range(self.n_ext):
                    for qd in range(4):
                        with m.Case(k * 4 + qd):
                            m.d.sync += [ea[k][16 * qd:16 * qd + 16].eq(self.cmd[0:16]), ev[k].eq(self.cmd[23])]
        with m.If(self.cmd_stb & (op == CMD_SRC_CLEAR)):
            with m.If(self.cmd[0]):
                m.d.sync += sv.eq(0)
            with m.If(self.cmd[1]):
                m.d.sync += ev.eq(0)

        hs = Signal(self.n_short); he = Signal(self.n_ext); mode = Signal(2); dreq = Signal(); pall = Signal(); v1 = Signal()
        m.d.sync += [v1.eq(self.req), self.done.eq(v1)]
        with m.If(self.req):
            m.d.sync += [hs.eq(Cat(*[sv[k] & (sa[k] == self.addr[:16]) for k in range(self.n_short)])),
                         he.eq(Cat(*[ev[k] & (ea[k] == self.addr) for k in range(self.n_ext)])),
                         mode.eq(self.mode), dreq.eq(self.dreq), pall.eq(self.pend_all)]
        with m.If(v1):
            m.d.sync += self.pending.eq(dreq & (pall | ((mode == 2) & hs.any()) | ((mode == 3) & he.any())))
        return m


class MacTx(wiring.Component):
    """CSMA-CA, ACK wait and the TX result for host 802.15.4 frames.

    `go`: a host CMD_GO with CSMA on: run unslotted CSMA-CA, then hold `tx_req` until `tx_start`.
    `go_direct`: a host frame started at once (CSMA off). Either way, after `tx_done` a frame whose AR bit
    was set waits `ack_wait` symbols for an ACK (`rx_*`, from the same slot) with the same sequence number.
    `res_stb`/`res` give one result per frame (see result_payload). The AR bit and sequence number are
    snooped from the TX buffer writes (`wr_*`) and latched at go. `pending` is high from go to tx_done.
    """
    go: In(1); go_direct: In(1)
    max_backoffs: In(4); min_be: In(4); max_be: In(4); ack_wait: In(8)
    cca_ed: In(1); cca_cs: In(1); cca_thresh: In(8); energy: In(8); rx_busy: In(1)
    tx_req: Out(1); tx_start: In(1); tx_done: In(1)
    wr_en: In(1); wr_addr: In(8); wr_data: In(8)
    rx_eof: In(1); rx_crc_ok: In(1); rx_ftype: In(3); rx_seq: In(8); rx_fp: In(1)
    pending: Out(1); res_stb: Out(1); res: Out(24)
    dbg_state: Out(4)   # the FSM state, for a debug/logic-analyser port; encoding in fsm_encoding after elaborate

    def __init__(self, sym_clocks=SYM_CLOCKS):
        assert sym_clocks % 2 == 0 and sym_clocks >= 4
        self.hs = sym_clocks // 2                       # timer unit: half a symbol
        super().__init__()

    def elaborate(self, platform):
        m = Module()
        hs = self.hs

        lfsr = Signal(16, init=0xACE1)                  # Galois, x^16 + x^14 + x^13 + x^11 + 1, one step per clock
        m.d.sync += lfsr.eq(Mux(lfsr[0], (lfsr >> 1) ^ 0xB400, lfsr >> 1))

        nxt_ar = Signal(); nxt_seq = Signal(8); ar = Signal(); seq = Signal(8)
        with m.If(self.wr_en & (self.wr_addr == 1)):
            m.d.sync += nxt_ar.eq(self.wr_data[5])
        with m.If(self.wr_en & (self.wr_addr == 3)):
            m.d.sync += nxt_seq.eq(self.wr_data)

        # timer: t half-symbols, then expired (t == 0)
        t = Signal(14); pre = Signal(range(hs))
        tick = Signal()
        m.d.comb += tick.eq((t != 0) & (pre == 0))
        with m.If(t != 0):
            m.d.sync += pre.eq(Mux(pre == 0, hs - 1, pre - 1))
            with m.If(pre == 0):
                m.d.sync += t.eq(t - 1)

        def load(n):
            return [t.eq(n), pre.eq(hs - 1)]

        be = Signal(4); nb = Signal(5); r = Signal(8)
        seen = Signal(); esum = Signal(12)
        mask = Array([Const((1 << min(k, 8)) - 1, 8) for k in range(16)])
        m.d.sync += self.res_stb.eq(0)

        def result(status, fp=0):
            return [self.res_stb.eq(1), self.res.eq(Cat(nb, Const(0, 2), fp, seq, Const(status, 8)))]

        def start():
            return [ar.eq(nxt_ar), seq.eq(nxt_seq), nb.eq(0), be.eq(self.min_be)]

        with m.FSM() as fsm:
            with m.State("IDLE"):
                with m.If(self.go):
                    m.d.sync += start()
                    m.next = "LOAD"
                with m.Elif(self.go_direct):
                    m.d.sync += start()
                    m.next = "TX"
            with m.State("LOAD"):                       # random number of unit backoff periods
                m.d.sync += r.eq(lfsr[:8] & mask[be])
                m.next = "LOAD2"
            with m.State("LOAD2"):
                m.d.sync += load((r << 5) + (r << 3))  # r * 20 symbols, in half-symbols
                m.next = "BACKOFF"
            with m.State("BACKOFF"):
                with m.If(t == 0):
                    m.d.sync += load(2 * CCA_SYMS) + [seen.eq(0), esum.eq(0)]
                    m.next = "CCA"
            with m.State("CCA"):                        # 8 symbols: carrier sense throughout, 16 energy samples
                with m.If(self.cca_cs & self.rx_busy):
                    m.d.sync += seen.eq(1)
                with m.If(tick):
                    m.d.sync += esum.eq(esum + self.energy)
                with m.If(t == 0):
                    m.next = "DECIDE"
            with m.State("DECIDE"):
                with m.If(~seen & ~(self.cca_ed & (esum[4:] > self.cca_thresh))):
                    m.next = "REQ"
                with m.Elif(nb >= self.max_backoffs):
                    m.d.sync += result(ST_CAF) + [self.res[0:5].eq(nb + 1)]
                    m.next = "IDLE"
                with m.Else():
                    m.d.sync += [nb.eq(nb + 1), be.eq(Mux(be >= self.max_be, self.max_be, be + 1))]
                    m.next = "LOAD"
            with m.State("REQ"):
                m.d.comb += self.tx_req.eq(1)
                with m.If(self.tx_start):
                    m.next = "TX"
            with m.State("TX"):
                with m.If(self.tx_done):
                    with m.If(ar):
                        m.d.sync += load(2 * self.ack_wait)
                        m.next = "ACKWAIT"
                    with m.Else():
                        m.d.sync += result(ST_SENT)
                        m.next = "IDLE"
            with m.State("ACKWAIT"):
                with m.If(self.rx_eof & self.rx_crc_ok & (self.rx_ftype == FT_ACK) & (self.rx_seq == seq)):
                    m.d.sync += result(ST_ACKED, self.rx_fp)
                    m.next = "IDLE"
                with m.Elif((t == 0) | self.go | self.go_direct):
                    m.d.sync += result(ST_NO_ACK)
                    with m.If(self.go):                 # a new frame ends the wait (the host did not wait)
                        m.d.sync += start()
                        m.next = "LOAD"
                    with m.Elif(self.go_direct):
                        m.d.sync += start()
                        m.next = "TX"
                    with m.Else():
                        m.next = "IDLE"
        m.d.comb += self.pending.eq(~fsm.ongoing("IDLE") & ~fsm.ongoing("ACKWAIT"))
        m.d.comb += self.dbg_state.eq(fsm.state)
        self.fsm_encoding = dict(fsm.encoding)
        return m
