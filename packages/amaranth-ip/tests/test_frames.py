"""The frame builders against the RFCs' rules and published examples, and the host input model (amaranth_ip.frames)."""
import struct

from amaranth_ip import frames as G

HOST_MAC = bytes.fromhex("020000000002")
DEV_MAC = bytes.fromhex("020000000001")
HOST_IP4, DEV_IP4 = bytes([169, 254, 7, 9]), bytes([169, 254, 1, 1])
HOST_IP6, DEV_IP6 = G.eui64_ll(HOST_MAC), G.eui64_ll(DEV_MAC)


def frame(n=100, tag=0):
    return G.build_udp6(b"\x33\x33\0\0\0\1", DEV_MAC, DEV_IP6, G.ALL_NODES6, 5005, 5005, bytes([tag]) * n)


def icmp6_ok(f):
    """The ICMPv6 checksum over the pseudo-header verifies."""
    ph = f[22:54] + struct.pack(">IxxxB", len(f) - 54, 58)
    return G.fold(G.csum16(f[54:], G.csum16(ph))) == 0xFFFF


# ---- checksum and addresses ---------------------------------------------------------------------------------------

def test_checksum_rfc1071_example():
    data = bytes.fromhex("0001f203f4f5f6f7")             # RFC 1071 section 3
    assert G.csum16(data) == 0xDDF2 and G.inet_csum(data) == 0x220D
    assert G.inet_csum(data + b"\x22\x0d") == 0
    assert G.csum16(b"\x12") == 0x1200                    # an odd last byte is padded with zero


def test_addresses():
    assert G.eui64_ll(bytes.fromhex("3456789abcde")) == bytes.fromhex("fe80000000000000365678fffe9abcde")
    a = bytes.fromhex("403700000000000000010800200e8c6c")           # RFC 4291 2.7.1's example
    assert G.solicited_node(a) == bytes.fromhex("ff0200000000000000000001ff0e8c6c")


# ---- ARP, Neighbour Discovery, echo --------------------------------------------------------------------------------

def test_arp():
    q = G.arp_request(HOST_MAC, HOST_IP4, DEV_IP4)
    assert q.hex() == ("ffffffffffff" + HOST_MAC.hex() + "0806" + "0001080006040001" + HOST_MAC.hex() + HOST_IP4.hex()
                       + "000000000000" + DEV_IP4.hex())
    r = G.arp_reply(DEV_MAC, DEV_IP4, q)
    assert r.hex() == (HOST_MAC.hex() + DEV_MAC.hex() + "0806" + "0001080006040002" + DEV_MAC.hex() + DEV_IP4.hex()
                       + HOST_MAC.hex() + HOST_IP4.hex())


def test_neighbour_discovery():
    q = G.ns_request(HOST_MAC, HOST_IP6, DEV_IP6)
    assert icmp6_ok(q) and q[:6] == b"\x33\x33\xff" + DEV_IP6[13:] and q[38:54] == G.solicited_node(DEV_IP6)
    r = G.na_reply(DEV_MAC, DEV_IP6, q)
    assert icmp6_ok(r) and r[:6] == HOST_MAC and r[38:54] == HOST_IP6 and r[21] == 255
    assert r[54] == 136 and r[58] == 0x60 and r[62:78] == DEV_IP6 and r[78:] == b"\x02\x01" + DEV_MAC
    assert G.na_reply(DEV_MAC, DEV_IP6, q, router=True)[58] == 0xE0


def test_duplicate_address_detection():
    """A solicitation from :: carries no link-layer option and is answered to ff02::1 with S = 0 (RFC 4861 7.2.4)."""
    q = G.ns_request(HOST_MAC, HOST_IP6, DEV_IP6, dad=True)
    assert icmp6_ok(q) and q[22:38] == bytes(16) and len(q) == 78
    r = G.na_reply(DEV_MAC, DEV_IP6, q)
    assert icmp6_ok(r) and r[:6] == bytes.fromhex("333300000001") and r[38:54] == G.ALL_NODES6 and r[58] == 0x20


def test_echo4():
    q = G.echo4_request(HOST_MAC, DEV_MAC, HOST_IP4, DEV_IP4, 0x77, 1, b"abcde")
    r = G.echo4_reply(DEV_MAC, DEV_IP4, q)
    for f in (q, r):
        assert G.inet_csum(f[14:34]) == 0 and G.inet_csum(f[34:]) == 0
    assert q[34] == 8 and r[34] == 0 and r[38:] == q[38:] and r[26:34] == DEV_IP4 + HOST_IP4


def test_echo6():
    q = G.echo6_request(HOST_MAC, DEV_MAC, HOST_IP6, DEV_IP6, 0x99, 2, b"abcde")
    r = G.echo6_reply(DEV_MAC, DEV_IP6, q)
    assert icmp6_ok(q) and icmp6_ok(r)
    assert q[54] == 128 and r[54] == 129 and r[58:] == q[58:] and r[22:54] == DEV_IP6 + HOST_IP6


# ---- host IP / UDP model -------------------------------------------------------------------------------------------

def test_host_stack_udp6_zero_checksum_needs_opt_in():
    f = frame(50)
    assert G.HostStack(HOST_MAC).deliver(f) is None
    d = G.HostStack(HOST_MAC, no_check6_rx=True).deliver(f)
    assert d.payload == bytes(50) and d.dport == 5005


def test_host_stack_udp6_real_checksum():
    f = G.build_udp6(HOST_MAC, DEV_MAC, G.eui64_ll(DEV_MAC), G.eui64_ll(HOST_MAC), 1, 2, b"hello", checksum=True)
    hs = G.HostStack(HOST_MAC, host_ip6=G.eui64_ll(HOST_MAC))
    assert hs.deliver(f).payload == b"hello"
    bad = bytearray(f); bad[-1] ^= 1
    assert hs.deliver(bytes(bad)) is None and hs.drops == {"udp checksum": 1}


def test_host_stack_udp4():
    f = G.build_udp4(b"\xff" * 6, DEV_MAC, bytes([169, 254, 1, 2]), b"\xff" * 4, 7, 8, b"abc")
    hs = G.HostStack(HOST_MAC)
    assert hs.deliver(f).payload == b"abc"
    bad = bytearray(f); bad[24] ^= 1                  # IPv4 header checksum byte
    assert hs.deliver(bytes(bad)) is None and "ip4 checksum" in hs.drops
    other = b"\x02" * 6 + f[6:]
    assert hs.deliver(other) is None and "otherhost" in hs.drops


def test_host_stack_ip6_trailing_bytes_trimmed():
    f = frame(20) + b"\xAA" * 6                        # frame longer than IPv6 length: trimmed, still delivered
    assert G.HostStack(HOST_MAC, no_check6_rx=True).deliver(f).payload == bytes(20)
