"""802.11 MAC frames for the host side of the access point: header parsing, the management
frames a minimal open AP sends (beacon, probe response), information elements, and a pcap writer (DLT 105, plain
802.11 without FCS). Standard library only, so the hwsim relay can run where numpy is not installed.

Clause references are IEEE 802.11-2024: 9.2.4 frame control, 9.3.3.2 beacon, 9.3.3.10 probe
response, 9.4.1.4 capability information, 9.4.2 elements (SSID 0, Supported Rates 1, DSSS Parameter Set 3, TIM 5,
ERP 42, Extended Supported Rates 50).

The beacon and probe-response Timestamp field (octets 24-31) is left zero: the gateware writes its own TSF there at
transmit time (WIFI_TX flag TSF; amaranth_wifi.ap), with the FCS computed after it.
"""
import struct, time, zlib

BROADCAST = b"\xff" * 6
TYPE_MGMT, TYPE_CTRL, TYPE_DATA = 0, 1, 2
ST_ASSOC_REQ, ST_ASSOC_RESP, ST_REASSOC_REQ, ST_REASSOC_RESP = 0, 1, 2, 3
ST_PROBE_REQ, ST_PROBE_RESP, ST_BEACON, ST_DISASSOC, ST_AUTH, ST_DEAUTH, ST_ACTION = 4, 5, 8, 10, 11, 12, 13
ST_PSPOLL, ST_RTS, ST_CTS, ST_ACK = 10, 11, 12, 13
TU_US = 1024

# OFDM-only rate set (a phone joins an OFDM-only BSS), Mbit/s; basic rates are flagged 0x80
OFDM_RATES = (6, 9, 12, 18, 24, 36, 48, 54)
BASIC_RATES = (6, 12, 24)
# DSSS 1/2 and CCK 5.5/11 (clause 16), offered only when the AP's DSSS receiver decodes CCK
# (DsssRx(cck=True)): never basic, so the BSS stays an OFDM BSS for its control responses and beacons
DSSS_RATES = (1, 2, 5.5, 11)


def rate_set(max_rate=54, cck=False):
    """(rates, basic rates) of a BSS whose AP receiver decodes up to max_rate (WifiApRx(max_rate=)): clients pick their rates from Supported Rates, so a rate the receiver cannot decode is never
    offered. Basic rates are the default basic set's below the cap (6 Mbit/s always). cck: the receiver decodes CCK
    (DsssRx(cck=True)): DSSS_RATES go first, non-basic. Without it the DSSS rates stay off although the receiver decodes
    1 and 2 Mbit/s: a client at 1/2 Mbit/s would fall back to CCK when it moves up."""
    if max_rate not in OFDM_RATES:
        raise ValueError("max_rate %r is not an OFDM rate %s" % (max_rate, OFDM_RATES))
    ofdm = tuple(r for r in OFDM_RATES if r <= max_rate)
    return (DSSS_RATES if cck else ()) + ofdm, tuple(r for r in BASIC_RATES if r <= max_rate)


def hostapd_rates(max_rate=54, cck=False):
    """hostapd's supported_rates / basic_rates values (100 kbit/s units) for rate_set(max_rate, cck)."""
    r, b = rate_set(max_rate, cck)
    return " ".join(str(round(10 * x)) for x in r), " ".join(str(round(10 * x)) for x in b)


def check_hostapd_conf(text, max_rate=54):
    """Problems (list of str; empty = fine) of a hostapd.conf against an AP receiver that decodes up to max_rate:
    supported_rates / basic_rates above the cap (or absent while there is a cap: hostapd's
    default set offers 54 Mbit/s), and 802.11n (the receiver detects HT frames only)."""
    kv = {}
    for ln in text.splitlines():
        ln = ln.split("#", 1)[0].strip()
        if "=" in ln:
            k, v = ln.split("=", 1); kv[k.strip()] = v.strip()
    want_r, want_b = hostapd_rates(max_rate)
    out = []
    for key, want in (("supported_rates", want_r), ("basic_rates", want_b)):
        if key not in kv:
            if max_rate < 54: out.append("%s missing (hostapd's default offers rates above %d Mbit/s): use %s=%s"
                                         % (key, max_rate, key, want))
            continue
        try: rates = [int(x) for x in kv[key].split()]
        except ValueError: out.append("%s=%s is not a list of 100 kbit/s numbers" % (key, kv[key])); continue
        high = [r for r in rates if r > 10 * max_rate]
        if high: out.append("%s offers %s above the receiver's %d Mbit/s: use %s=%s" % (
            key, " ".join(map(str, high)), max_rate, key, want))
    if kv.get("ieee80211n", "0") not in ("0", ""):
        out.append("ieee80211n=%s: the AP receiver does not decode HT frames" % kv["ieee80211n"])
    return out


CAP_ESS, CAP_PRIVACY, CAP_SHORT_PREAMBLE, CAP_SHORT_SLOT = 0x0001, 0x0010, 0x0020, 0x0400


def mac_bytes(a):
    if isinstance(a, (bytes, bytearray)):
        if len(a) != 6: raise ValueError("MAC address of %d octets" % len(a))
        return bytes(a)
    b = bytes(int(x, 16) for x in a.replace("-", ":").split(":"))
    if len(b) != 6: raise ValueError("MAC address %r" % a)
    return b


def mac_str(b):
    return ":".join("%02x" % x for x in b) if b is not None else None


def is_group(addr):
    return bool(mac_bytes(addr)[0] & 1)


def chan_mhz(ch):
    return 2484 if ch == 14 else 2407 + 5 * ch


def fcs(data):
    return struct.pack("<I", zlib.crc32(data) & 0xFFFFFFFF)


class Hdr:
    """Frame control and addresses of an MPDU (no FCS expected; one is ignored)."""
    __slots__ = ("fc", "ftype", "sub", "to_ds", "from_ds", "retry", "pwrmgt", "more_data", "protected", "dur",
                 "addr1", "addr2", "addr3", "seq", "frag", "hdr_len")

    def __init__(self, p):
        if len(p) < 10: raise ValueError("frame too short (%d)" % len(p))
        fc = p[0] | p[1] << 8
        self.fc = fc; self.ftype = (fc >> 2) & 3; self.sub = (fc >> 4) & 15
        self.to_ds, self.from_ds = (fc >> 8) & 1, (fc >> 9) & 1
        self.retry, self.pwrmgt, self.more_data, self.protected = (fc >> 11) & 1, (fc >> 12) & 1, (fc >> 13) & 1, (fc >> 14) & 1
        self.dur = p[2] | p[3] << 8
        self.addr1 = bytes(p[4:10])
        self.addr2 = bytes(p[10:16]) if len(p) >= 16 and not (self.ftype == TYPE_CTRL and self.sub in (ST_CTS, ST_ACK)) else None
        self.addr3 = bytes(p[16:22]) if len(p) >= 24 and self.ftype != TYPE_CTRL else None
        if self.addr3 is not None:
            sc = p[22] | p[23] << 8
            self.seq, self.frag = sc >> 4, sc & 15
        else:
            self.seq = self.frag = None
        self.hdr_len = 24 if self.ftype != TYPE_CTRL else (10 if self.addr2 is None else 16)

    @property
    def kind(self):
        return {(0, 0): "assoc-req", (0, 1): "assoc-resp", (0, 2): "reassoc-req", (0, 3): "reassoc-resp",
                (0, 4): "probe-req", (0, 5): "probe-resp", (0, 8): "beacon", (0, 10): "disassoc", (0, 11): "auth",
                (0, 12): "deauth", (0, 13): "action", (1, 10): "ps-poll", (1, 11): "rts", (1, 12): "cts",
                (1, 13): "ack", (1, 8): "bar", (1, 9): "ba", (2, 0): "data", (2, 4): "null", (2, 8): "qos-data",
                (2, 12): "qos-null"}.get((self.ftype, self.sub), "%d/%d" % (self.ftype, self.sub))


def parse(p):
    """Hdr of an MPDU, or None when it is too short."""
    try:
        return Hdr(p)
    except ValueError:
        return None


def elements(body):
    """[(id, bytes)] of an element list (stops at a truncated element)."""
    out = []; i = 0
    while i + 2 <= len(body):
        eid, ln = body[i], body[i + 1]
        if i + 2 + ln > len(body): break
        out.append((eid, bytes(body[i + 2:i + 2 + ln]))); i += 2 + ln
    return out


def mgmt_body_offset(h):
    """Where the elements start in a management frame (after the fixed fields)."""
    fixed = {ST_BEACON: 12, ST_PROBE_RESP: 12, ST_PROBE_REQ: 0, ST_ASSOC_REQ: 4, ST_REASSOC_REQ: 10,
             ST_ASSOC_RESP: 6, ST_REASSOC_RESP: 6, ST_AUTH: 6}
    return 24 + fixed.get(h.sub, 0)


def ssid_of(p, h=None):
    """The SSID element of a management frame (bytes; b"" = wildcard), or None if absent."""
    h = h or parse(p)
    if h is None or h.ftype != TYPE_MGMT: return None
    for eid, v in elements(p[mgmt_body_offset(h):]):
        if eid == 0: return v
    return None


def ie(eid, data):
    data = bytes(data)
    if len(data) > 255: raise ValueError("element %d: %d octets" % (eid, len(data)))
    return bytes([eid, len(data)]) + data


def rates_ies(rates=OFDM_RATES, basic=BASIC_RATES):
    """Supported Rates (first 8) and Extended Supported Rates (rest) elements; units of 500 kbit/s."""
    codes = [int(r * 2) | (0x80 if r in basic else 0) for r in rates]
    out = ie(1, codes[:8])
    if len(codes) > 8: out += ie(50, codes[8:])
    return out


def tim_ie(dtim_count=0, dtim_period=1, bitmap=b"\x00", bitmap_ctl=0):
    """TIM (9.4.2.5): DTIM count, DTIM period, bitmap control, partial virtual bitmap (one octet: nobody buffered)."""
    return ie(5, bytes([dtim_count, dtim_period, bitmap_ctl]) + bytes(bitmap))


def mgmt_header(sub, da, sa, bssid, seq=0, retry=False, dur=0):
    fc0 = (TYPE_MGMT << 2) | (sub << 4)
    return struct.pack("<BBH", fc0, 0x08 if retry else 0, dur) + mac_bytes(da) + mac_bytes(sa) + mac_bytes(bssid) + \
        struct.pack("<H", (seq & 0xFFF) << 4)


def ap_ies(ssid, channel, rates=OFDM_RATES, basic=BASIC_RATES, tim=None, erp=True):
    out = ie(0, ssid.encode() if isinstance(ssid, str) else ssid) + rates_ies(rates, basic) + ie(3, [channel])
    if tim is not None: out += tim
    if erp: out += ie(42, [0])                     # ERP: no non-ERP stations, no protection, long preamble allowed
    return out


def beacon(bssid, ssid, channel, seq=0, interval_tu=100, cap=CAP_ESS | CAP_SHORT_SLOT, dtim_count=0, dtim_period=1,
           rates=OFDM_RATES, basic=BASIC_RATES, extra=b""):
    """A beacon MPDU without FCS; the 8-octet timestamp is zero (the gateware inserts its TSF)."""
    body = bytes(8) + struct.pack("<HH", interval_tu, cap)
    return mgmt_header(ST_BEACON, BROADCAST, bssid, bssid, seq) + body + \
        ap_ies(ssid, channel, rates, basic, tim_ie(dtim_count, dtim_period)) + bytes(extra)


def probe_response(bssid, da, ssid, channel, seq=0, interval_tu=100, cap=CAP_ESS | CAP_SHORT_SLOT, rates=OFDM_RATES,
                   basic=BASIC_RATES, extra=b""):
    """A probe response MPDU without FCS (no TIM, 9.3.3.10); timestamp zero for the gateware."""
    body = bytes(8) + struct.pack("<HH", interval_tu, cap)
    return mgmt_header(ST_PROBE_RESP, da, bssid, bssid, seq) + body + ap_ies(ssid, channel, rates, basic) + bytes(extra)


def probe_request(sa, ssid=b"", seq=0, rates=OFDM_RATES, da=BROADCAST, bssid=BROADCAST):
    return mgmt_header(ST_PROBE_REQ, da, sa, bssid, seq) + ie(0, ssid if isinstance(ssid, bytes) else ssid.encode()) + \
        rates_ies(rates, ())


def beacon_fields(p):
    """(timestamp us, interval TU, capability) of a beacon or probe response, or None."""
    h = parse(p)
    if h is None or h.ftype != TYPE_MGMT or h.sub not in (ST_BEACON, ST_PROBE_RESP) or len(p) < 36: return None
    ts, iv, cap = struct.unpack_from("<QHH", p, 24)
    return ts, iv, cap


def with_seq(p, seq):
    """A copy of a management/data MPDU with its sequence number replaced (fragment number kept)."""
    b = bytearray(p)
    if len(b) >= 24:
        sc = (b[22] | b[23] << 8) & 15
        b[22:24] = struct.pack("<H", ((seq & 0xFFF) << 4) | sc)
    return bytes(b)


def with_retry(p, retry=True):
    b = bytearray(p)
    b[1] = (b[1] | 0x08) if retry else (b[1] & ~0x08)
    return bytes(b)


class Pcap:
    """Append-mode pcap of 802.11 frames (DLT 105, no FCS unless fcs=True is passed per frame: then DLT 105 still
    applies and Wireshark is told nothing; keep FCS off for consistency with hwsim frames)."""
    LINKTYPE_IEEE802_11 = 105

    def __init__(self, path):
        import os
        new = not os.path.exists(path) or os.path.getsize(path) == 0
        self.f = open(path, "ab")
        if new:
            self.f.write(struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, self.LINKTYPE_IEEE802_11))
            self.f.flush()

    def write(self, frame, t=None):
        t = time.time() if t is None else t
        s = int(t); us = int((t - s) * 1e6)
        self.f.write(struct.pack("<IIII", s, us, len(frame), len(frame)) + bytes(frame))
        self.f.flush()

    def close(self):
        self.f.close()


def read_pcap(path):
    """[(t, frame)] of a pcap written by Pcap (tests)."""
    with open(path, "rb") as f:
        d = f.read()
    out = []; i = 24
    while i + 16 <= len(d):
        s, us, n, _ = struct.unpack_from("<IIII", d, i); i += 16
        out.append((s + us / 1e6, d[i:i + n])); i += n
    return out
