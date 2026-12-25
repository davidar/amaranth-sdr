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
  the same channels (`aux_ext`, with `aux_only`), PDU types 7 and 8 (AUX_ADV_IND / AUX_SCAN_RSP / AUX_CHAIN_IND,
    AUX_CONNECT_RSP), which carry the Common Extended Advertising Payload (Vol 6 Part B 2.3.4): byte 2 = AdvMode
    [7:6] | Extended Header Length [5:0], byte 3 = Extended Header Flags when that length is not 0, then the fields
    the flags name (AdvA 6, TargetA 6, CTEInfo 1, ADI 2, AuxPtr 3, SyncInfo 18, TxPower 1 octets, flag bits 0-6).
    The checks are the ones a receiving link layer makes before it parses the header (Apache NimBLE's
    ble_ll_scan_aux_ext_hdr_valid and the zero-length test before it):
      length 0                                                   -> abort after the length byte (byte 1)
      Extended Header Length > length - 1                        -> abort after byte 2
      Extended Header Length not 0 and 1 + the flagged fields' sizes > Extended Header Length
                                                                 -> abort after byte 3 (the flags byte)
    Flag bit 7 (reserved) and AdvMode 0b11 are not checked. Types 3 and 5 have the legacy SCAN_REQ / CONNECT_IND
    layouts and no extended header: no check. A cut is reported as a type abort (`aborted_type`).

An abort ends the frame early: the header bytes received so far, then an end of frame with crc_ok 0 and
`aborted` set (`aborted_type` too for the type rule). Consumers see an ordinary end of frame with a bad CRC, so none
of them waits for an end that never comes. The receiver is back in sync search at once (BleRx `abort`).

`GuardedBleRx` is BleRx behind these rules (one channel), the reference for `BleRxBank(guard=True)`. `guard_rx`
puts the same rules around a BleRx inside a component with a port set of its own (a channel kind fixed when building,
its own source for "on the advertising access address"). The tables and the Python references are in header.py,
which needs no Amaranth (re-exported here).
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from .rx import BleRx, AA_ADV
from .header import (ADV_INDICES, DATA_MAX_DEFAULT, AUX_TYPES, EXT_TYPES, EXT_FIELD_SIZES, ADV_LEN,  # noqa: F401
                     adv_len_ok, aux_type_ok, ext_hdr_need, aux_ext_ok, header_cut)


def ext_hdr_need_expr(f):
    """Amaranth: ext_hdr_need of the flags byte `f`, as an expression (at most 38: fits 6 bits)."""
    return (1 + Mux(f[0], 6, 0) + Mux(f[1], 6, 0) + f[2] + Mux(f[3], 2, 0) + Mux(f[4], 3, 0)
            + Mux(f[5], 18, 0) + f[6])


def aux_ext_bad_expr(m, stb, idx, data, is_ext):
    """Amaranth, for a receiver that counts the PDU octets it emits (`idx` = octets before this one, saturating at 4
    or more): 1 in the clock of the octet after which the extended-header rule aborts. `is_ext`: the rule applies to
    this frame (an AUX channel on the advertising access address, header type 7 or 8; only read from octet 1 on).
    Keeps the length and the Extended Header Length in two registers of its own."""
    plen = Signal(8); ehl = Signal(6); need = Signal(6)
    with m.If(stb & (idx == 1)):
        m.d.sync += plen.eq(data)
    with m.If(stb & (idx == 2)):
        m.d.sync += ehl.eq(data[0:6])
    m.d.comb += need.eq(ext_hdr_need_expr(data))
    return stb & is_ext & (((idx == 1) & (data == 0))
                           | ((idx == 2) & (data[0:6] > plen - 1))
                           | ((idx == 3) & (ehl != 0) & (need > ehl)))


def adv_len_expr(m, hdr0, length, name="ok"):
    """Amaranth: 1 when `length` is legal for advertising PDU type hdr0[3:0]."""
    ok = Signal(name=name)
    with m.Switch(hdr0[0:4]):
        for t, (lo, hi) in ADV_LEN.items():
            with m.Case(t):
                m.d.comb += ok.eq((length >= lo) & (length <= hi) if lo != hi else (length == lo))
    return ok


def aux_type_expr(m, byte0, name="ok"):
    """Amaranth: 1 when byte0[3:0] is one of the AUX PDU types."""
    ok = Signal(name=name)
    with m.Switch(byte0[0:4]):
        with m.Case(*AUX_TYPES):
            m.d.comb += ok.eq(1)
    return ok


def guard_rx(m, rx, io, *, adv, on_adv_aa=None, aux_only=False, aux_ext=False):
    """Amaranth: BleRx `rx` behind the header rules, elaborated into `m` for a component `io` that carries BleRx's
    ports under the same names (i_in, q_in, stb_in, access_address, channel_index, crc_init in; data, stb, sof, eof,
    crc_ok, rssi out) plus max_len in and aborted out, and aborted_type out with aux_only. Connects rx to them
    with the rules in between. GuardedBleRx is one such component; a design with its own port set (a channel kind
    fixed when building, its own notion of the advertising access address) is another.

    adv:       True / False = the channel's rule fixed when building (advertising / data: only that rule is built),
               or a 1-bit value read every clock (1 = advertising rule)
    on_adv_aa: with aux_only, a 1-bit value taken at sync: the channel is on the advertising access address
    aux_only, aux_ext: the type rule, the extended-header rule (needs aux_only); for data channels, so not with
               adv=True"""
    assert not (aux_ext and not aux_only), "the extended-header rule rides on the type rule (aux_only)"
    assert not (aux_only and adv is True), "the type rule is for data channels"
    fixed = adv is True or adv is False
    abort = Signal()                     # registered: one clock after the header octet
    m.d.comb += [rx.abort.eq(abort), rx.i_in.eq(io.i_in), rx.q_in.eq(io.q_in), rx.stb_in.eq(io.stb_in),
                 rx.access_address.eq(io.access_address), rx.channel_index.eq(io.channel_index),
                 rx.crc_init.eq(io.crc_init)]
    top = 4 if aux_ext else 2            # the extended-header rule looks at octets 2 and 3 too
    idx = Signal(range(top + 1))         # PDU octets seen in this frame, saturating at top
    hdr0 = Signal(8)
    maxl = Signal(8, init=DATA_MAX_DEFAULT)
    m.d.sync += maxl.eq(io.max_len)      # may come from a register far away
    with m.If(rx.sof):
        m.d.sync += idx.eq(0)
    with m.Elif(rx.stb & (idx != top)):
        m.d.sync += idx.eq(idx + 1)
        with m.If(idx == 0):
            m.d.sync += hdr0.eq(rx.data)
    L = rx.data
    ok = Signal()
    if not fixed:
        ok_adv = Signal()
        _adv_len_switch(m, ok_adv, hdr0, L)
        m.d.comb += ok.eq(Mux(adv, ok_adv, L <= maxl))
    elif adv:
        _adv_len_switch(m, ok, hdr0, L)
    else:
        m.d.comb += ok.eq(L <= maxl)
    t_abort = None
    if aux_only:
        # type rule at the first header octet: on the advertising access address at sync, data rule in force,
        # and the type is not one of the secondary channel's
        on_adv = Signal(init=1)
        with m.If(rx.sof):
            m.d.sync += on_adv.eq(on_adv_aa)
        t_ok = aux_type_expr(m, rx.data, name="t_ok")
        t_bad = rx.stb & (idx == 0) & on_adv & ~t_ok
        if not fixed:
            t_bad = t_bad & ~adv
        if aux_ext:
            # extended-header rule on types 7 / 8 (hdr0 holds octet 0 from idx 1 on)
            is_ext = Signal()
            sel = on_adv if fixed else on_adv & ~adv
            m.d.comb += is_ext.eq(sel & ((hdr0[0:4] == 7) | (hdr0[0:4] == 8)))
            t_bad = t_bad | aux_ext_bad_expr(m, rx.stb, idx, rx.data, is_ext)
        t_abort = Signal()
        m.d.sync += [abort.eq((rx.stb & (idx == 1) & ~ok) | t_bad), t_abort.eq(t_bad)]
        m.d.comb += io.aborted_type.eq(t_abort)
    else:
        m.d.sync += abort.eq(rx.stb & (idx == 1) & ~ok)
    m.d.comb += [io.sof.eq(rx.sof), io.stb.eq(rx.stb), io.data.eq(rx.data), io.rssi.eq(rx.rssi),
                 io.eof.eq(rx.eof | abort), io.crc_ok.eq(rx.crc_ok & ~abort), io.aborted.eq(abort)]


def _adv_len_switch(m, ok, hdr0, length):
    with m.Switch(hdr0[0:4]):
        for t, (lo, hi) in ADV_LEN.items():
            with m.Case(t):
                m.d.comb += ok.eq((length >= lo) & (length <= hi) if lo != hi else (length == lo))
        with m.Default():
            m.d.comb += ok.eq(0)


class GuardedBleRx(wiring.Component):
    """BleRx plus the header rules. Extra ports: `adv` in (1 = advertising-channel rule, else the data rule),
    `max_len` in, `aborted` / `aborted_type` out (one-clock pulses with eof, one clock after the header byte).

    aux_only: the type rule on data channels on the advertising access address. aux_ext: the extended-header rule
    on the same channels (needs aux_only); None = follow aux_only. Without aux_only `aborted_type` stays 0.
    The rules are elaborated by guard_rx."""

    def __init__(self, aux_only=True, aux_ext=None, **rx_kw):
        aux_ext = bool(aux_only) if aux_ext is None else bool(aux_ext)
        assert not (aux_ext and not aux_only), "the extended-header rule rides on the type rule (aux_only)"
        self.aux_only, self.aux_ext = aux_only, aux_ext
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
        m.submodules.rx = self.rx
        adv = Signal(init=1)
        m.d.sync += adv.eq(self.adv)
        guard_rx(m, self.rx, self, adv=adv, on_adv_aa=self.access_address == AA_ADV,
                 aux_only=self.aux_only, aux_ext=self.aux_ext)
        return m
