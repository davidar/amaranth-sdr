"""Header sanity rules for a BLE receiver: give up on a frame whose PDU header is impossible for the channel.

Why: a correlator receiver locks onto false syncs in noise, and then receives a "frame" of whatever length the
noise put in the header, up to 255 bytes = 2 ms. A real frame on that channel inside those 2 ms is lost. Most false
syncs carry a header no transmitter could send on that channel, so checking the header cuts them after 8 or 16 us.

Rules (Core 5.4 Vol 6 Part B 2.3; header byte 0 = PDU type [3:0], byte 1 = length):

  advertising channel (index 37-39, legacy PDUs and ADV_EXT_IND), at the length byte:
    ADV_IND 0, ADV_NONCONN_IND 2, SCAN_RSP 4, ADV_SCAN_IND 6   6..37   (AdvA + 0..31 bytes of AdvData)
    ADV_DIRECT_IND 1, SCAN_REQ 3                                12      (two addresses)
    CONNECT_IND 5                                               34      (InitA, AdvA, LLData 22)
    ADV_EXT_IND 7                                               1..64   (extended header only: the length field is
                                                                         6 bits; no AdvData on a primary channel)
    8 (AUX_CONNECT_RSP, secondary channels only) and 9-15 (reserved): abort
  data channel (index 0-36), at the length byte: length <= max_len (default 251, the LE Data Length Extension
    maximum; 255 turns the check off).
  data channel on the advertising access address (`aux_only`), at the type byte: only the secondary advertising
    channel's PDUs can be heard there: AUX_SCAN_REQ 3, AUX_CONNECT_REQ 5, AUX_ADV_IND / AUX_SCAN_RSP / AUX_SYNC_IND /
    AUX_CHAIN_IND 7, AUX_CONNECT_RSP 8. Any other type aborts after the first header byte (the legacy types are
    primary-channel only, 9-15 are reserved). A channel following a connection or a periodic train (its own access
    address) never has this rule. Whether the channel is on the advertising access address is taken at sync.

An abort ends the frame early: the header bytes received so far, then an end of frame with crc_ok 0 and
`aborted` set (`aborted_type` too for the type rule). Consumers see an ordinary end of frame with a bad CRC, so none
of them waits for an end that never comes. The receiver is back in sync search at once (BleRx `abort`).

`GuardedBleRx` is BleRx behind these rules (one channel), the reference for `BleRxBank(guard=True)`.
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from .rx import BleRx, AA_ADV

ADV_INDICES = (37, 38, 39)
DATA_MAX_DEFAULT = 251
AUX_TYPES = (3, 5, 7, 8)
# advertising PDU type -> (min, max) length; types not listed abort
ADV_LEN = {0: (6, 37), 2: (6, 37), 4: (6, 37), 6: (6, 37), 1: (12, 12), 3: (12, 12), 5: (34, 34), 7: (1, 64)}


def adv_len_ok(pdu_type, length):
    lo, hi = ADV_LEN.get(pdu_type & 0xF, (1, 0))
    return lo <= length <= hi


def aux_type_ok(pdu_type):
    return (pdu_type & 0xF) in AUX_TYPES


def adv_len_expr(m, hdr0, length):
    """Amaranth: 1 when `length` is legal for advertising PDU type hdr0[3:0]."""
    ok = Signal()
    with m.Switch(hdr0[0:4]):
        for t, (lo, hi) in ADV_LEN.items():
            with m.Case(t):
                m.d.comb += ok.eq((length >= lo) & (length <= hi) if lo != hi else (length == lo))
    return ok


def aux_type_expr(m, byte0):
    ok = Signal()
    with m.Switch(byte0[0:4]):
        with m.Case(*AUX_TYPES):
            m.d.comb += ok.eq(1)
    return ok


class GuardedBleRx(wiring.Component):
    """BleRx plus the header rules. Extra ports: `adv` in (1 = advertising-channel rule, else the data rule),
    `max_len` in, `aborted` / `aborted_type` out (one-clock pulses with eof, one clock after the header byte)."""

    def __init__(self, aux_only=True, **rx_kw):
        self.aux_only = aux_only
        self.rx = BleRx(**rx_kw)
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
            "access_address": In(32, init=AA_ADV), "channel_index": In(6, init=37), "crc_init": In(24, init=0x555555),
            "adv": In(1, init=1), "max_len": In(8, init=DATA_MAX_DEFAULT),
            "data": Out(8), "stb": Out(1), "sof": Out(1), "eof": Out(1), "crc_ok": Out(1), "rssi": Out(16),
            "aborted": Out(1), "aborted_type": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.rx = rx = self.rx
        abort = Signal(); t_abort = Signal()
        m.d.comb += [rx.abort.eq(abort), rx.i_in.eq(self.i_in), rx.q_in.eq(self.q_in), rx.stb_in.eq(self.stb_in),
                     rx.access_address.eq(self.access_address), rx.channel_index.eq(self.channel_index),
                     rx.crc_init.eq(self.crc_init)]
        idx = Signal(2); hdr0 = Signal(8); on_adv = Signal(init=1)
        maxl = Signal(8, init=DATA_MAX_DEFAULT); adv = Signal(init=1)
        m.d.sync += [maxl.eq(self.max_len), adv.eq(self.adv)]
        with m.If(rx.sof):
            m.d.sync += [idx.eq(0), on_adv.eq(self.access_address == AA_ADV)]
        with m.Elif(rx.stb & (idx != 2)):
            m.d.sync += idx.eq(idx + 1)
            with m.If(idx == 0):
                m.d.sync += hdr0.eq(rx.data)
        ok = Mux(adv, adv_len_expr(m, hdr0, rx.data), rx.data <= maxl)
        t_bad = Const(0, 1)
        if self.aux_only:
            t_bad = rx.stb & (idx == 0) & on_adv & ~adv & ~aux_type_expr(m, rx.data)
        m.d.sync += [abort.eq((rx.stb & (idx == 1) & ~ok) | t_bad), t_abort.eq(t_bad)]
        m.d.comb += [self.sof.eq(rx.sof), self.stb.eq(rx.stb), self.data.eq(rx.data), self.rssi.eq(rx.rssi),
                     self.eof.eq(rx.eof | abort), self.crc_ok.eq(rx.crc_ok & ~abort),
                     self.aborted.eq(abort), self.aborted_type.eq(t_abort)]
        return m
