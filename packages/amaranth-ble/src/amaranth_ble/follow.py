"""Following a BLE connection from its CONNECT_IND: the PDU parsers, a per-connection event predictor and a planner
for a bank of per-channel receivers. A Python model: no gateware here, and nothing transmits.

A receiver that hears the advertising channels sees every CONNECT_IND (or AUX_CONNECT_REQ) sent on them. The PDU
carries the connection's access address, CRC init, timing, channel map and hop parameters, so the whole hop sequence
is known in advance (`csa1` / `csa2` in amaranth_ble.csa). `ConnectionFollower` turns that into "event k is on channel
c at time t", keeps the prediction honest with the packets actually heard (the first packet of an event re-anchors
it, so drift does not accumulate) and follows the two control procedures that change it, LL_CONNECTION_UPDATE_IND and
LL_CHANNEL_MAP_IND, at their instants. A wideband receiver with a `BleRx` per RF channel uses `plan_receivers` to give
each receiver the access address of the connection that comes by next; a single tunable receiver uses `events`.

Limits:
  * Encrypted links: after LL_START_ENC_REQ the payloads (and so later parameter and channel map updates) cannot be
    read without the key. The follower stops parsing control PDUs then; it keeps its prediction until the link's
    parameters change and ends by supervision timeout.
  * Slave latency and the peripheral's own timing are not modelled: the anchor is the central's first packet.
  * Channel selection, parsers and timing are LE 1M on the primary advertising channels and AUX_CONNECT_REQ on LE 1M
    (transmit window delay 1.25 ms and 2.5 ms, Core Specification v5.4 Vol 6 Part B 4.5.3).

Time: every time here is in microseconds on one continuous axis, and means "when the receiver synchronised on the
packet" (after preamble and access address, plus the receiver's fixed latency). The CONNECT_IND and the connection's
packets are measured the same way, so the latency cancels: the first anchor's sync time lies in
[t_ci + 352 + delay + 1250 * WinOffset, that + 1250 * WinSize], where 352 us is the CONNECT_IND on air (44 octets with
preamble, access address and CRC).

Prior art: Ubertooth, btlejack and Sniffle follow a connection by retuning one narrowband radio for every event.
The model here does the same arithmetic but tunes nothing: it answers "who is on this channel next" for receivers
that are already there.
"""
import struct
from dataclasses import dataclass

from .csa import csa1, csa2, csa2_chan_id, used_channels

SCA_PPM = [500, 250, 150, 100, 75, 50, 30, 20]       # the central's sleep clock accuracy field -> ppm

# ---------------------------------------------------------------------------------------------- channels


def rf_of(idx):
    """BLE channel index -> RF channel number (2402 + 2 * rf MHz)."""
    if idx == 37: return 0
    if idx == 38: return 12
    if idx == 39: return 39
    return idx + 1 if idx <= 10 else idx + 2


def idx_of(rf):
    """RF channel number -> BLE channel index."""
    if rf == 0: return 37
    if rf == 12: return 38
    if rf == 39: return 39
    return rf - 1 if rf < 12 else rf - 2


# ---------------------------------------------------------------------------------------------- PDUs


def fmt_addr(b):
    return ":".join("%02x" % x for x in reversed(b))


@dataclass
class ConnectInd:
    init_a: str; adv_a: str; tx_add: int; rx_add: int; chsel: int
    aa: int; crc_init: int
    win_size: int; win_offset: int; interval: int; latency: int; timeout: int      # spec units
    chm: int; hop: int; sca: int
    aux: bool = False                       # AUX_CONNECT_REQ (secondary channel; always CSA #2)

    @property
    def interval_us(self): return self.interval * 1250
    @property
    def timeout_us(self): return self.timeout * 10000
    @property
    def used(self): return used_channels(self.chm)


def parse_connect_ind(pdu, aux=False):
    """Advertising-channel PDU (header, length, payload) -> ConnectInd, or None if it is not a CONNECT_IND.

    Header byte 0: PDU type [3:0] (5 = CONNECT_IND; 3 = AUX_CONNECT_REQ on a secondary channel), ChSel [5],
    TxAdd [6], RxAdd [7]. Payload 34 bytes: InitA 6, AdvA 6, then LLData: AA 4, CRCInit 3, WinSize 1, WinOffset 2,
    Interval 2, Latency 2, Timeout 2, ChM 5, Hop [4:0] / SCA [7:5] 1; all little endian."""
    if len(pdu) < 36 or pdu[1] != 34: return None
    ptype = pdu[0] & 0x0F
    if ptype != (3 if aux else 5): return None
    p = pdu[2:36]
    aa, = struct.unpack_from("<I", p, 12)
    crc_init = p[16] | (p[17] << 8) | (p[18] << 16)
    win_size = p[19]
    win_offset, interval, latency, timeout = struct.unpack_from("<HHHH", p, 20)
    chm = int.from_bytes(p[28:33], "little") & ((1 << 37) - 1)
    return ConnectInd(init_a=fmt_addr(p[0:6]), adv_a=fmt_addr(p[6:12]), tx_add=(pdu[0] >> 6) & 1,
                      rx_add=(pdu[0] >> 7) & 1, chsel=1 if aux else (pdu[0] >> 5) & 1,
                      aa=aa, crc_init=crc_init, win_size=win_size, win_offset=win_offset, interval=interval,
                      latency=latency, timeout=timeout, chm=chm, hop=p[33] & 0x1F, sca=p[33] >> 5, aux=aux)


LL_CONNECTION_UPDATE_IND, LL_CHANNEL_MAP_IND, LL_TERMINATE_IND = 0x00, 0x01, 0x02
LL_ENC_REQ, LL_START_ENC_REQ = 0x03, 0x05


def parse_ll_control(pdu):
    """Data-channel PDU -> (opcode, fields dict) for the control PDUs the follower needs, else None."""
    if len(pdu) < 3 or pdu[0] & 3 != 3 or pdu[1] < 1: return None
    op = pdu[2]; c = pdu[3:2 + pdu[1]]
    if op == LL_CONNECTION_UPDATE_IND and len(c) >= 11:
        ws, wo, iv, lat, to, inst = struct.unpack_from("<BHHHHH", c)
        return op, dict(win_size=ws, win_offset=wo, interval=iv, latency=lat, timeout=to, instant=inst)
    if op == LL_CHANNEL_MAP_IND and len(c) >= 7:
        return op, dict(chm=int.from_bytes(c[0:5], "little") & ((1 << 37) - 1), instant=c[5] | (c[6] << 8))
    if op == LL_TERMINATE_IND and len(c) >= 1:
        return op, dict(error=c[0])
    if op in (LL_ENC_REQ, LL_START_ENC_REQ):
        return op, {}
    return None

# ---------------------------------------------------------------------------------------------- follower


@dataclass
class Event:
    counter: int; anchor_us: float; channel: int; rf: int
    covered: bool                            # the receiver hears this RF channel


@dataclass
class _Segment:                              # parameters in force from event k0 on
    k0: int; t0: float; interval_us: float; used: list; synced: bool; win_us: float


class ConnectionFollower:
    """Predicts a connection's events from its CONNECT_IND and keeps the prediction honest with what is heard.

    t_us: sync time of the CONNECT_IND (see the module docstring). The anchor of event k is t0 + (k - k0) * interval
    of the segment in force; before the first packet of a segment is heard, t0 is the middle of the transmit
    window (an uncertainty of +- WinSize * 625 us, always under half an interval).

    covered: the RF channel numbers the receiver hears (None: all of them); own_ppm: the receiver's clock error,
    added to the central's sleep clock accuracy for the re-anchoring tolerance."""
    def __init__(self, ci, t_us, covered=None, own_ppm=50):
        self.ci = ci
        self.covered = frozenset(range(40) if covered is None else covered)
        self.aa, self.crc_init, self.hop = ci.aa, ci.crc_init, ci.hop
        self.csa = 2 if ci.chsel else 1
        self.chan_id = csa2_chan_id(ci.aa)
        self.timeout_us = ci.timeout_us
        delay = 2500 if ci.aux else 1250
        ws = t_us + 352 + delay + 1250 * ci.win_offset
        self.window = (ws, ws + 1250 * ci.win_size)
        self.segs = [_Segment(0, ws + 625 * ci.win_size, ci.interval_us, ci.used, False, 625 * ci.win_size)]
        self.t_start = t_us
        self.established = False
        self.last_heard = t_us
        self.pending = []                   # (instant, opcode, fields)
        self.encrypted = False
        self.terminated = None              # error code from LL_TERMINATE_IND
        self.seen_events = set()
        self.ok = self.bad = 0
        self.ppm = SCA_PPM[ci.sca] + own_ppm

    def seg(self, k):
        s = self.segs[0]
        for x in self.segs:
            if x.k0 <= k: s = x
        return s

    def anchor(self, k):
        s = self.seg(k)
        return s.t0 + (k - s.k0) * s.interval_us

    def channel(self, k):
        used = self.seg(k).used
        return csa2(k & 0xFFFF, self.chan_id, used) if self.csa == 2 else csa1(k, self.hop, used)

    def event(self, k):
        ch = self.channel(k); rf = rf_of(ch)
        return Event(k, self.anchor(k), ch, rf, rf in self.covered)

    def counter_at(self, t_us):
        """The event whose anchor is nearest t_us (>= 0)."""
        k = 0
        for s in self.segs:
            if s.k0 == 0 or t_us >= s.t0 - s.interval_us / 2:
                k = max(s.k0, s.k0 + round((t_us - s.t0) / s.interval_us))
        return max(0, k)

    def events(self, t_from, t_to):
        """Events with anchors in [t_from, t_to)."""
        k = self.counter_at(t_from)
        while self.anchor(k) < t_from: k += 1
        while k > 0 and self.anchor(k - 1) >= t_from: k -= 1
        out = []
        while self.anchor(k) < t_to:
            out.append(self.event(k)); k += 1
        return out

    def _apply_pending(self):
        for inst, op, f in sorted(self.pending, key=lambda x: x[0]):
            cur = self.seg(inst)
            if op == LL_CHANNEL_MAP_IND:
                self.segs.append(_Segment(inst, self.anchor(inst), cur.interval_us, used_channels(f["chm"]),
                                          cur.synced, cur.win_us))
            else:                            # LL_CONNECTION_UPDATE_IND: new window after the old anchor at the instant
                ws = self.anchor(inst) + 1250 * f["win_offset"]
                self.segs.append(_Segment(inst, ws + 625 * f["win_size"], f["interval"] * 1250, cur.used, False,
                                          625 * f["win_size"]))
                self.timeout_us = f["timeout"] * 10000
            self.segs.sort(key=lambda s: s.k0)
        self.pending = []

    def observe(self, t_us, pdu, crc_ok):
        """A packet heard on this connection's access address (any RF channel), at sync time t_us."""
        if not crc_ok:
            self.bad += 1; return
        self.ok += 1
        self.last_heard = t_us; self.established = True
        k = self.counter_at(t_us)
        s = self.seg(k)
        err = t_us - self.anchor(k)
        tol = s.win_us + 150 + self.ppm * 1e-6 * abs(t_us - s.t0) if not s.synced else 150 + self.ppm * 1e-6 * abs(t_us - s.t0)
        # the central speaks first at the anchor: the earliest packet of an event, if near the prediction, is the anchor
        if k not in self.seen_events and -tol - 100 <= err <= tol:
            s.k0, s.t0, s.synced, s.win_us = k, t_us, True, 0
        self.seen_events.add(k)
        if len(self.seen_events) > 64: self.seen_events = set(sorted(self.seen_events)[-32:])
        c = None if self.encrypted else parse_ll_control(pdu)
        if c:
            op, f = c
            if op in (LL_CONNECTION_UPDATE_IND, LL_CHANNEL_MAP_IND):
                inst = f["instant"]
                # the instant is a 16-bit event counter: take the first k >= now that matches
                inst = k + ((inst - k) & 0xFFFF)
                if not any(p[0] == inst and p[1] == op for p in self.pending):
                    self.pending.append((inst, op, f)); self._apply_pending()
            elif op == LL_TERMINATE_IND:
                self.terminated = f["error"]
            elif op == LL_START_ENC_REQ:
                self.encrypted = True

    def ended(self, now_us):
        """None while alive, else the reason."""
        if self.terminated is not None: return "LL_TERMINATE_IND (error 0x%02x)" % self.terminated
        if not self.established:
            if now_us > self.window[1] + 6 * self.segs[0].interval_us: return "never heard (6 intervals)"
            return None
        if now_us - self.last_heard > self.timeout_us: return "supervision timeout (%.0f ms silent)" % (self.timeout_us / 1000)
        return None


# ---------------------------------------------------------------------------------------------- planning


def plan_receivers(followers, now_us, horizon_events=80, guard_us=3000):
    """{RF channel: follower key}: which connection each per-channel receiver should listen for right now, for a
    bank with one receiver per RF channel where a receiver holds one access address at a time.

    Each channel goes to the follower whose next event on it (from now - guard, so an event in progress keeps its
    receiver) comes first. A lone follower gets every covered channel it uses, for as long as it lives, so nothing
    has to be reprogrammed between its events."""
    best = {}
    for key, f in followers.items():
        k = f.counter_at(now_us - guard_us)
        while f.anchor(k) < now_us - guard_us: k += 1
        first = {}
        for j in range(k, k + horizon_events):
            e = f.event(j)
            if e.covered and e.rf not in first: first[e.rf] = e.anchor_us
        if len(followers) == 1:
            for ch in f.seg(k).used + f.seg(k + horizon_events).used:
                if rf_of(ch) in f.covered: first.setdefault(rf_of(ch), now_us + 1e12)
        for rf, t in first.items():
            if rf not in best or t < best[rf][0]: best[rf] = (t, key)
    return {rf: key for rf, (t, key) in best.items()}
