"""Ethernet frames as bytes, for test benches and host tools: builders for UDP over IPv4 and IPv6, ARP, Neighbour
Discovery and ICMP echo, the Internet checksum, and a model of what a host's IP / UDP input does with a frame.

Pure Python (struct only). Written from the RFCs named at each builder (768, 791, 792, 826, 1071, 2464, 4291, 4443,
4861, 6936, 8200). It shares no code with the gateware, so a byte-exact comparison against a block's output means
something.

  csum16, fold, inet_csum          the Internet checksum (RFC 1071)
  eui64_ll, solicited_node         IPv6 addresses derived from a MAC / an address (RFC 4291)
  build_udp6, build_udp4           UDP datagrams as Ethernet frames
  arp_request, arp_reply           ARP (RFC 826); a reply is built from the request it answers, as the others below
  ns_request, na_reply             Neighbour Solicitation / Advertisement (RFC 4861), duplicate address detection too
  echo4_request, echo4_reply       ICMP echo (RFC 792)
  echo6_request, echo6_reply       ICMPv6 echo (RFC 4443)
  HostStack.deliver()              enough of a host's IP / UDP input to say whether a socket bound to the port would
                                   get the datagram, and what it would read
  words_to_le, words_to_be         32-bit bus words to bytes, first byte in bits [7:0] / [31:24]
"""
import struct
from dataclasses import dataclass

ETH_HLEN = 14                    # destination, source, EtherType



# ---- Internet checksum (RFC 1071) ---------------------------------------------------------------------------------

def csum16(data, s=0):
    """One's-complement sum of `data` as big-endian 16-bit words (an odd last byte is padded with zero), added to the
    running sum `s`; returned folded to 16 bits (RFC 1071 4.1)."""
    data = bytes(data)
    if len(data) & 1:
        data += b"\0"
    total = s + sum(struct.unpack(">%dH" % (len(data) // 2), data))
    return fold(total)


def fold(s):
    """End-around carry: fold a sum to 16 bits (RFC 1071 2(B))."""
    while s >> 16:
        s = (s & 0xFFFF) + (s >> 16)
    return s


def inet_csum(data, s=0):
    """The Internet checksum of `data` (plus a pseudo-header sum `s`): the complement of the folded sum. Over a block
    that already holds its checksum the result is 0."""
    return ~csum16(data, s) & 0xFFFF


def eui64_ll(mac):
    """fe80::/64 + modified EUI-64 of a MAC: RFC 4291 appendix A, the universal/local bit (0x02 of the
    first byte) inverted and ff:fe in the middle."""
    mac = bytes(mac)
    return bytes.fromhex("fe80000000000000") + bytes([mac[0] ^ 0x02]) + mac[1:3] + b"\xff\xfe" + mac[3:6]


# ---- host IP / UDP input ------------------------------------------------------------------------------------------

@dataclass
class Datagram:
    ipv: int
    src_ip: bytes
    dst_ip: bytes
    sport: int
    dport: int
    payload: bytes
    csum: int


ALL_NODES6 = bytes.fromhex("ff020000000000000000000000000001")
_ACCEPT_MCAST_MACS = (b"\xff" * 6, bytes.fromhex("333300000001"), bytes.fromhex("01005e000001"))


class HostStack:
    """The host's IP and UDP input for received frames, reduced to accept/drop and the payload a socket
    reads. host_mac: the netdev's address; accepted destinations: host_mac, broadcast, 33:33:00:00:00:01 (all-nodes,
    always joined) and IPv4 multicast 01:00:5e:00:00:01. no_check6_rx: the socket set UDP_NO_CHECK6_RX (a zero UDP
    checksum over IPv6 is then accepted; RFC 6936).
    """

    def __init__(self, host_mac, host_ip4=None, host_ip6=None, no_check6_rx=False):
        self.host_mac = bytes(host_mac)
        self.host_ip4 = bytes(host_ip4) if host_ip4 is not None else None
        self.host_ip6 = bytes(host_ip6) if host_ip6 is not None else None
        self.no_check6_rx = no_check6_rx
        self.drops = {}

    def _drop(self, why):
        self.drops[why] = self.drops.get(why, 0) + 1
        return None

    def _udp(self, ipv, src, dst, udp, pseudo):
        """UDP input (RFC 768; over IPv6 RFC 8200 8.1 and RFC 6936). `udp` = the IP payload; `pseudo` = the
        pseudo-header sum without the length."""
        if len(udp) < 8:
            return self._drop("udp truncated")
        sport, dport, ulen, ck = struct.unpack_from(">HHHH", udp, 0)
        if ulen < 8 or ulen > len(udp):
            return self._drop("udp length")
        udp = udp[:ulen]
        if ck == 0:
            # RFC 768: 0 = no checksum (IPv4). RFC 8200 8.1: a zero checksum over IPv6 is discarded, unless the
            # socket opted in (RFC 6936).
            if ipv == 6 and not self.no_check6_rx:
                return self._drop("udp6 zero checksum")
        elif fold(csum16(udp, pseudo + ulen + 17)) != 0xFFFF:
            return self._drop("udp checksum")
        return Datagram(ipv, src, dst, sport, dport, bytes(udp[8:]), ck)

    def deliver(self, frame):
        frame = bytes(frame)
        if len(frame) < ETH_HLEN:
            return self._drop("runt")
        dmac = frame[0:6]
        if dmac != self.host_mac and dmac not in _ACCEPT_MCAST_MACS:
            return self._drop("otherhost")
        et = struct.unpack_from(">H", frame, 12)[0]
        ip = frame[ETH_HLEN:]
        if et == 0x86DD:                                    # RFC 8200 section 3
            if len(ip) < 40:
                return self._drop("ip6 truncated")
            if ip[0] >> 4 != 6:
                return self._drop("ip6 version")
            plen = struct.unpack_from(">H", ip, 4)[0]
            if 40 + plen > len(ip):
                return self._drop("ip6 truncated")
            ip = ip[:40 + plen]                             # trailing bytes past the payload length are trimmed
            src, dst = ip[8:24], ip[24:40]
            if dst[0] == 0xFF:
                ok = dst == ALL_NODES6 or (self.host_ip6 is not None and dst == solicited_node(self.host_ip6))
            else:
                ok = self.host_ip6 is None or dst == self.host_ip6
            if not ok:
                return self._drop("ip6 dst")
            if ip[6] != 17:
                return self._drop("not udp")
            return self._udp(6, src, dst, ip[40:], csum16(src + dst))
        if et == 0x0800:                                    # RFC 791 section 3.1
            if len(ip) < 20:
                return self._drop("ip4 truncated")
            ihl = (ip[0] & 0x0F) * 4
            if ip[0] >> 4 != 4 or ihl < 20 or len(ip) < ihl:
                return self._drop("ip4 header")
            if inet_csum(ip[:ihl]) != 0:
                return self._drop("ip4 checksum")
            tot = struct.unpack_from(">H", ip, 2)[0]
            if tot < ihl or tot > len(ip):
                return self._drop("ip4 length")
            ip = ip[:tot]
            if struct.unpack_from(">H", ip, 6)[0] & 0x3FFF:     # MF or a fragment offset
                return self._drop("ip4 fragment")
            src, dst = ip[12:16], ip[16:20]
            if self.host_ip4 is not None and dst not in (self.host_ip4, b"\xff" * 4, bytes([224, 0, 0, 1])):
                return self._drop("ip4 dst")
            if ip[9] != 17:
                return self._drop("not udp")
            return self._udp(4, src, dst, ip[ihl:], csum16(src + dst))
        return self._drop("not ip")


def solicited_node(addr):
    """ff02::1:ffXX:XXXX for an IPv6 address (RFC 4291 2.7.1)."""
    return bytes.fromhex("ff0200000000000000000001ff") + bytes(addr)[13:16]



# ---- frame builders -----------------------------------------------------------------------------------------------

def _eth(dst_mac, src_mac, ethertype):
    return bytes(dst_mac) + bytes(src_mac) + struct.pack(">H", ethertype)


def _ip6(src_ip, dst_ip, nh, plen, hop):
    """RFC 8200 section 3: version 6, traffic class 0, flow label 0."""
    return struct.pack(">IHBB", 6 << 28, plen, nh, hop) + bytes(src_ip) + bytes(dst_ip)


def _ip4(src_ip, dst_ip, proto, plen, ttl, ident=0, df=True, flags_frag=None):
    """RFC 791 section 3.1: version 4, IHL 5, TOS 0, header checksum filled in."""
    ff = (0x4000 if df else 0) if flags_frag is None else flags_frag
    h = bytearray(struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + plen, ident, ff, ttl, proto, 0,
                              bytes(src_ip), bytes(dst_ip)))
    struct.pack_into(">H", h, 10, inet_csum(h))
    return bytes(h)


def _udp_csum(src_ip, dst_ip, udp):
    """RFC 768 / RFC 8200 8.1 pseudo-header checksum over `udp` (checksum field zero); 0 is sent as 0xffff."""
    c = inet_csum(udp, csum16(bytes(src_ip) + bytes(dst_ip)) + len(udp) + 17)
    return c or 0xFFFF


def build_udp6(dst_mac, src_mac, src_ip, dst_ip, sport, dport, payload, hop_limit=1, checksum=False):
    """Ethernet + IPv6 + UDP (RFC 768, RFC 8200). checksum False: UDP checksum 0 (RFC 6936 zero-checksum mode);
    True: the real checksum."""
    payload = bytes(payload)
    ulen = 8 + len(payload)
    udp = bytearray(struct.pack(">HHHH", sport, dport, ulen, 0) + payload)
    if checksum:
        struct.pack_into(">H", udp, 6, _udp_csum(src_ip, dst_ip, udp))
    return _eth(dst_mac, src_mac, 0x86DD) + _ip6(src_ip, dst_ip, 17, ulen, hop_limit) + bytes(udp)


def build_udp4(dst_mac, src_mac, src_ip, dst_ip, sport, dport, payload, ttl=1, ident=0, df=True):
    """Ethernet + IPv4 + UDP (RFC 791, RFC 768); UDP checksum 0 (RFC 768: none)."""
    payload = bytes(payload)
    ulen = 8 + len(payload)
    udp = struct.pack(">HHHH", sport, dport, ulen, 0) + payload
    return _eth(dst_mac, src_mac, 0x0800) + _ip4(src_ip, dst_ip, 17, ulen, ttl, ident, df) + udp


def words_to_le(words):
    return b"".join(struct.pack("<I", int(w) & 0xFFFFFFFF) for w in words)


def words_to_be(words):
    return b"".join(struct.pack(">I", int(w) & 0xFFFFFFFF) for w in words)



# ---- ARP (RFC 826) ------------------------------------------------------------------------------------------------

def arp_request(sender_mac, sender_ip, target_ip, dst_mac=b"\xff" * 6, oper=1):
    """An ARP packet (RFC 826): Ethernet, htype 1, ptype 0x0800, hlen 6, plen 4, `oper`, the sender's addresses, an
    unknown (zero) target hardware address and the target protocol address."""
    arp = struct.pack(">HHBBH6s4s6s4s", 1, 0x0800, 6, 4, oper, bytes(sender_mac), bytes(sender_ip), bytes(6),
                      bytes(target_ip))
    return _eth(dst_mac, sender_mac, 0x0806) + arp


def arp_reply(own_mac, own_ip, req):
    """The reply to ARP request `req` (RFC 826 "Packet Reception"): oper 2, sender = us, target = the requester,
    sent to the requester's hardware address."""
    req = bytes(req)
    sha, spa = req[22:28], req[28:32]
    arp = struct.pack(">HHBBH6s4s6s4s", 1, 0x0800, 6, 4, 2, bytes(own_mac), bytes(own_ip), sha, spa)
    return _eth(sha, own_mac, 0x0806) + arp



# ---- ICMPv6 (RFC 4443) and Neighbour Discovery (RFC 4861) ----------------------------------------------------------

def _icmp6(src_mac, dst_mac, src_ip, dst_ip, msg, hop=255):
    """Ethernet + IPv6 (next header 58) + ICMPv6 message `msg` with its checksum (bytes 2-3, RFC 4443 2.3) filled in
    over the RFC 8200 8.1 pseudo-header."""
    m = bytearray(msg)
    m[2:4] = b"\0\0"
    c = inet_csum(m, csum16(bytes(src_ip) + bytes(dst_ip)) + len(m) + 58)
    struct.pack_into(">H", m, 2, c)
    return _eth(dst_mac, src_mac, 0x86DD) + _ip6(src_ip, dst_ip, 58, len(m), hop) + bytes(m)


def _mcast_mac6(addr):
    """33:33 + the low 32 bits of an IPv6 multicast address (RFC 2464 section 7)."""
    return b"\x33\x33" + bytes(addr)[12:16]


def ns_request(src_mac, src_ip, target, dad=False, with_slla=True):
    """Neighbour Solicitation for `target` (RFC 4861 4.3), to its solicited-node multicast address."""
    dst = solicited_node(target)
    msg = struct.pack(">BBHI", 135, 0, 0, 0) + bytes(target)
    if with_slla and not dad:           # RFC 4861 4.3: no source link-layer option when the source is unspecified
        msg += bytes([1, 1]) + bytes(src_mac)
    src = bytes(16) if dad else bytes(src_ip)
    return _icmp6(src_mac, _mcast_mac6(dst), src, dst, msg, 255)


def na_reply(own_mac, own_ip, req, router=False):
    """Neighbour Advertisement answering NS `req`: to the solicitor (S = 1) or, for DAD (source ::), to ff02::1
    (S = 0); O = 1; R = `router` (RFC 4861 4.4: set when the sender is a router, i.e. it sends Router
    Advertisements); target own_ip; Target Link-Layer Address option with own_mac (RFC 4861 4.4, 7.2.4).
    """
    req = bytes(req)
    ip = req[ETH_HLEN:]
    src = ip[8:24]
    if src == bytes(16):
        dst_ip, dst_mac, flags = ALL_NODES6, _mcast_mac6(ALL_NODES6), 0x20       # O
    else:
        dst_ip, dst_mac, flags = src, req[6:12], 0x60                           # S | O
    if router:
        flags |= 0x80                                                           # R
    msg = struct.pack(">BBHB3s", 136, 0, 0, flags, bytes(3)) + bytes(own_ip) + bytes([2, 1]) + bytes(own_mac)
    return _icmp6(own_mac, dst_mac, own_ip, dst_ip, msg, 255)



# ---- ICMP echo (RFC 792, RFC 4443 4.1-4.2) ------------------------------------------------------------------------

def echo4_request(src_mac, dst_mac, src_ip, dst_ip, ident, seq, data, ttl=64):
    """Ethernet + IPv4 (id 0, DF) + ICMP echo request (RFC 792 type 8)."""
    icmp = bytearray(struct.pack(">BBHHH", 8, 0, 0, ident, seq) + bytes(data))
    struct.pack_into(">H", icmp, 2, inet_csum(icmp))
    return _eth(dst_mac, src_mac, 0x0800) + _ip4(src_ip, dst_ip, 1, len(icmp), ttl) + bytes(icmp)


def echo4_reply(own_mac, own_ip, req, ttl=64):
    """The reply to ICMP echo request `req`: same IP id/flags, TTL `ttl`, addresses and MACs swapped, type 0, checksums
    recomputed (equal to RFC 1624 incremental updates of the request's).
    """
    req = bytes(req)
    ip = req[ETH_HLEN:]
    ihl = (ip[0] & 0x0F) * 4
    tot = struct.unpack_from(">H", ip, 2)[0]
    ident, ff = struct.unpack_from(">HH", ip, 4)
    icmp = bytearray(ip[ihl:tot])
    icmp[0] = 0
    icmp[2:4] = b"\0\0"
    struct.pack_into(">H", icmp, 2, inet_csum(icmp))
    return (_eth(req[6:12], own_mac, 0x0800) + _ip4(own_ip, ip[12:16], 1, len(icmp), ttl, flags_frag=ff,
                                                     ident=ident) + bytes(icmp))


def echo6_request(src_mac, dst_mac, src_ip, dst_ip, ident, seq, data, hop=64):
    """ICMPv6 Echo Request (RFC 4443 4.1, type 128)."""
    return _icmp6(src_mac, dst_mac, src_ip, dst_ip, struct.pack(">BBHHH", 128, 0, 0, ident, seq) + bytes(data), hop)


def echo6_reply(own_mac, own_ip, req, hop=64):
    """ICMPv6 Echo Reply (RFC 4443 4.2, type 129) to `req`: identifier, sequence and data copied; from own_ip to the
    requester's address and MAC."""
    req = bytes(req)
    ip = req[ETH_HLEN:]
    plen = struct.unpack_from(">H", ip, 4)[0]
    m = bytearray(ip[40:40 + plen])
    m[0] = 129
    return _icmp6(own_mac, req[6:12], own_ip, ip[8:24], bytes(m), hop)
