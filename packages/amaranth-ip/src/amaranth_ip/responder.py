"""NetResponder: a tiny ARP / IPv6 neighbour discovery / ICMP echo responder. Frames in, reply frames out.

Answers, from fixed own addresses (registers own_mac, own_ip4, own_ip6):
  ARP request for own_ip4 -> ARP reply (RFC 826);
  ICMPv4 echo to own_ip4 -> echo reply (RFC 792; header and ICMP checksums verified, the reply's by RFC 1624);
  Neighbour Solicitation for own_ip6 (hop limit 255, checksum verified; to own_ip6 or its solicited-node group;
    duplicate address detection from :: answered to ff02::1 with S = 0) -> Neighbour Advertisement with the Target
    Link-Layer Address option (RFC 4861);
  ICMPv6 echo to own_ip6, or to the all-nodes group ff02::1 from a unicast source -> echo reply from own_ip6
    (RFC 4443 4.2).
A frame must be exactly as long as its IP length says (no trailing bytes). Everything else is counted and dropped.
One frame at a time (the input stalls while a reply goes out); frames up to 2048 bytes.

Frame format, the same in and out: 32-bit words, little endian (bits [7:0] are the first byte), TWO ZERO BYTES FIRST
and then the Ethernet frame, so that the IP header starts on a word. `len` is the frame's length in bytes without the
two, and holds for the whole frame; `last` marks its final word; bytes past the frame's end in that word are zero on
the output. The handshake is valid / ready.

Ports: i_data, i_last, i_valid, i_ready, i_len; o_data, o_last, o_valid, o_ready, o_len; own_mac (48), own_ip4 (32),
own_ip6 (128), most significant byte first; counters arp_replies, na_replies, echo4_replies, echo6_replies, dropped,
csum_errors (32 bits each).

The "match on a captured header, answer from a template" shape is the usual one (LiteEth's ARP / ICMP, verilog-ethernet's
arp and ip_complete); no code is taken from either.
"""
from amaranth import *
from amaranth.lib.memory import Memory

FRAME_WORDS = 520               # a frame of up to 2048 bytes + the 2 pad bytes


def pairs(w):
    """The two big-endian 16-bit words of a little-endian 32-bit bus word (bytes b0 b1 b2 b3 -> b0b1, b2b3)."""
    return Cat(w[8:16], w[0:8]), Cat(w[24:32], w[16:24])


def fold16(m, s, name):
    """~fold is done by the caller; this gives the 16-bit ones-complement fold of a wide sum (two rounds)."""
    a = Signal(18, name=name + "_a")
    m.d.comb += a.eq(s[0:16] + s[16:])
    b = Signal(16, name=name + "_f")
    m.d.comb += b.eq(a[0:16] + a[16:])
    return b


class NetResponder(Elaboratable):
    """See the module docstring. router=True sets the R flag in every Neighbour Advertisement (RFC 4861 4.4), for a
    device whose link-local address also sends Router Advertisements: a host that has seen one marks the neighbour as
    a router and clears that mark on an NA with R = 0 (RFC 4861 7.2.5; Linux does), so without the flag the mark flaps
    with every reachability probe between advertisements."""
    HW = 24                                    # header words captured (stream bytes 0..95)

    def __init__(self, router=False):
        self.router = router
        self.i_data = Signal(32); self.i_last = Signal(); self.i_valid = Signal(); self.i_ready = Signal()
        self.i_len = Signal(16)
        self.o_data = Signal(32); self.o_last = Signal(); self.o_valid = Signal(); self.o_ready = Signal()
        self.o_len = Signal(16)
        self.own_mac = Signal(48, init=0x020000000001)
        self.own_ip4 = Signal(32, init=0xA9FE0001)               # 169.254.0.1
        self.own_ip6 = Signal(128, init=int.from_bytes(bytes.fromhex("fe80000000000000000000fffe000001"), "big"))
        self.arp_replies = Signal(32); self.na_replies = Signal(32); self.echo4_replies = Signal(32)
        self.echo6_replies = Signal(32); self.dropped = Signal(32); self.csum_errors = Signal(32)

    def elaborate(self, platform):
        m = Module()
        m.submodules.mem = mem = Memory(shape=32, depth=FRAME_WORDS, init=[])
        wp = mem.write_port(); rp = mem.read_port(transparent_for=())
        hw = [Signal(32, name=f"hw{i}") for i in range(self.HW)]
        widx = Signal(range(FRAME_WORDS + 1)); flen = Signal(16)
        sum6 = Signal(28); sum4ip = Signal(20); sum4ic = Signal(28)

        def byte(sq):
            return hw[sq // 4][8 * (sq % 4):8 * (sq % 4) + 8]

        def be(sq, n):              # n bytes from stream position sq, network order -> value
            return Cat(*[byte(sq + n - 1 - i) for i in range(n)])

        own_mac_b = [self.own_mac[8 * (5 - i):8 * (6 - i)] for i in range(6)]
        own_ip4_b = [self.own_ip4[8 * (3 - i):8 * (4 - i)] for i in range(4)]
        own_ip6_b = [self.own_ip6[8 * (15 - i):8 * (16 - i)] for i in range(16)]

        def bytes_at(sq, n):
            return [byte(sq + i) for i in range(n)]

        # stream positions = frame offset + 2
        et = be(14, 2)
        ip6_ver = byte(16)[4:8]; ip6_plen = be(20, 2); ip6_nh = byte(22); ip6_hop = byte(23)
        ip6_src = bytes_at(24, 16); ip6_dst = bytes_at(40, 16)
        icmp6_type = byte(56); icmp6_code = byte(57); icmp6_csum = be(58, 2)
        ns_target = bytes_at(64, 16)
        ip4_vihl = byte(16); ip4_tot = be(18, 2); ip4_frag = be(22, 2); ip4_ttl = byte(24); ip4_proto = byte(25)
        ip4_csum = be(26, 2); ip4_src = bytes_at(28, 4); ip4_dst = bytes_at(32, 4)
        icmp4_type = byte(36); icmp4_code = byte(37); icmp4_csum = be(38, 2)
        arp_fixed = be(16, 8)                    # htype 1, ptype 0800, hlen 6, plen 4, oper
        arp_sha = bytes_at(24, 6); arp_spa = bytes_at(30, 4); arp_tpa = bytes_at(40, 4)

        def eq_bytes(a, b):
            return Cat(*[x == y for x, y in zip(a, b)]).all()

        sol_node = [C(x, 8) for x in bytes.fromhex("ff0200000000000000000001ff")] + own_ip6_b[13:16]

        f6 = fold16(m, sum6 + ip6_plen + 58, "c6")
        f4i = fold16(m, sum4ip, "c4i")
        f4c = fold16(m, sum4ic, "c4c")
        is_arp = (et == 0x0806) & (arp_fixed == 0x0001080006040001) & eq_bytes(arp_tpa, own_ip4_b) & (flen >= 42)
        is_ip6 = (et == 0x86DD) & (ip6_ver == 6) & (ip6_nh == 58) & (flen == 54 + ip6_plen)
        ok6 = f6 == 0xFFFF
        is_ns = is_ip6 & (icmp6_type == 135) & (icmp6_code == 0) & (ip6_hop == 255) & (ip6_plen >= 24) & \
            eq_bytes(ns_target, own_ip6_b) & (eq_bytes(ip6_dst, own_ip6_b) | eq_bytes(ip6_dst, sol_node))
        # echo to own_ip6, or to ff02::1 from a unicast source (RFC 4443 4.2: an Echo Reply SHOULD answer a multicast
        # Echo Request, from a unicast address of the receiving interface; RFC 4291 2.8: all-nodes is a required
        # address)
        all_nodes = [C(x, 8) for x in bytes.fromhex("ff020000000000000000000000000001")]
        unspec = Cat(*[b == 0 for b in ip6_src]).all()
        e6_mc = eq_bytes(ip6_dst, all_nodes) & ~unspec
        is_e6 = is_ip6 & (icmp6_type == 128) & (icmp6_code == 0) & (eq_bytes(ip6_dst, own_ip6_b) | e6_mc)
        is_ip4 = (et == 0x0800) & (ip4_vihl == 0x45) & (flen == 14 + ip4_tot) & ((ip4_frag & 0x3FFF) == 0) & \
            (ip4_proto == 1) & eq_bytes(ip4_dst, own_ip4_b)
        is_e4 = is_ip4 & (icmp4_type == 8) & (icmp4_code == 0)
        ok4 = (f4i == 0xFFFF) & (f4c == 0xFFFF)

        # ---- reply fields
        dad = unspec
        na_dst_ip = [Mux(dad, C(v, 8), x) for v, x in zip(bytes.fromhex("ff020000000000000000000000000001"), ip6_src)]
        na_dst_mac = [Mux(dad, C(v, 8), x) for v, x in zip(bytes.fromhex("333300000001"), bytes_at(8, 6))]
        rflag = 0x80 if self.router else 0
        na_flags = Mux(dad, C(0x20 | rflag, 8), C(0x60 | rflag, 8))
        req_mac = bytes_at(8, 6)                 # requester's MAC (frame 6..11)
        # NA checksum, summed sequentially (31 terms)
        na_terms = []
        for i in range(8):
            na_terms.append(Cat(own_ip6_b[2 * i + 1], own_ip6_b[2 * i]))
        for i in range(8):
            na_terms.append(Cat(na_dst_ip[2 * i + 1], na_dst_ip[2 * i]))
        na_terms += [C(32, 16), C(58, 16), C(0x8800, 16), Cat(C(0, 8), na_flags)]
        for i in range(8):
            na_terms.append(Cat(own_ip6_b[2 * i + 1], own_ip6_b[2 * i]))
        na_terms.append(C(0x0201, 16))
        for i in range(3):
            na_terms.append(Cat(own_mac_b[2 * i + 1], own_mac_b[2 * i]))
        na_acc = Signal(22); na_i = Signal(range(len(na_terms) + 1))
        na_sum = Signal(16)
        na_term = Signal(16)
        with m.Switch(na_i):
            for i, t in enumerate(na_terms):
                with m.Case(i):
                    m.d.comb += na_term.eq(t)
        fna = fold16(m, na_acc, "cna")
        m.d.comb += na_sum.eq(~fna)
        # RFC 1624: HC' = ~(~HC + ~m + m')
        e4_ipc = Signal(16); e4_icc = Signal(16); e6_icc = Signal(16)
        f_a = fold16(m, (~ip4_csum & 0xFFFF) + (~Cat(ip4_proto, ip4_ttl) & 0xFFFF) + 0x4001, "ia")
        f_b = fold16(m, (~icmp4_csum & 0xFFFF) + 0xF7FF, "ib")
        # echo reply: type 128 -> 129, and for an ff02::1 request the pseudo header's destination ff02::1 becomes the
        # source own_ip6: + sum(own_ip6) - sum(ff02::1) (= + ~0xff03 = 0x00fc), own_ip6 being a constant register
        own6_sum = sum(Cat(own_ip6_b[2 * i + 1], own_ip6_b[2 * i]) for i in range(8))
        f_c = fold16(m, (~icmp6_csum & 0xFFFF) + 0x7FFF + 0x8100 + Mux(e6_mc, own6_sum + 0x00FC, 0), "ic")
        m.d.comb += [e4_ipc.eq(~f_a), e4_icc.eq(~f_b), e6_icc.eq(~f_c)]

        Z = C(0, 8)

        def be16b(v):
            return [v[8:16], v[0:8]]
        arp_b = [Z, Z] + arp_sha + own_mac_b + [C(8, 8), C(6, 8), Z, C(1, 8), C(8, 8), Z, C(6, 8), C(4, 8), Z,
                                                C(2, 8)] + own_mac_b + own_ip4_b + arp_sha + arp_spa
        na_b = [Z, Z] + na_dst_mac + own_mac_b + [C(0x86, 8), C(0xDD, 8), C(0x60, 8), Z, Z, Z, Z, C(32, 8),
                                                  C(58, 8), C(255, 8)] + own_ip6_b + na_dst_ip + \
            [C(136, 8), Z] + be16b(na_sum) + [na_flags, Z, Z, Z] + own_ip6_b + [C(2, 8), C(1, 8)] + own_mac_b
        e4_b = [Z, Z] + req_mac + own_mac_b + bytes_at(14, 10) + [C(64, 8), ip4_proto] + be16b(e4_ipc) + \
            own_ip4_b + ip4_src + [Z, icmp4_code] + be16b(e4_icc)
        e6_b = [Z, Z] + req_mac + own_mac_b + bytes_at(14, 9) + [C(64, 8)] + own_ip6_b + ip6_src + \
            [C(129, 8), icmp6_code] + be16b(e6_icc)
        assert len(arp_b) == 44 and len(na_b) == 88 and len(e4_b) == 40 and len(e6_b) == 60
        kinds = {1: (arp_b, 42), 2: (na_b, 86), 3: (e4_b, None), 4: (e6_b, None)}
        kind = Signal(3); rlen = Signal(16)

        # ---- output: the reply frame, in the input's format (2 zero bytes, then the frame)
        fw = Signal(range(FRAME_WORDS + 1))      # frame word index
        nfw = Signal(range(FRAME_WORDS + 1))     # words in the reply: ceil((rlen + 2) / 4)
        m.d.comb += nfw.eq((rlen + 2 + 3) >> 2)
        patched = Signal(32)
        with m.Switch(kind):
            for kv, (bl, _) in kinds.items():
                with m.Case(kv):
                    with m.Switch(fw):
                        for i in range(len(bl) // 4):
                            with m.Case(i):
                                m.d.comb += patched.eq(Cat(*bl[4 * i:4 * i + 4]))
                        with m.Default():
                            m.d.comb += patched.eq(rp.data if kv in (3, 4) else 0)
        # bytes past the frame's end are zero
        fend = rlen + 2
        outw = Signal(32)
        m.d.comb += outw.eq(Cat(*[Mux((fw << 2) + j < fend, patched[8 * j:8 * j + 8], 0) for j in range(4)]))

        m.d.comb += [wp.addr.eq(widx), wp.data.eq(self.i_data)]
        stream_pairs = pairs(self.i_data)
        with m.FSM():
            with m.State("RECV"):
                m.d.comb += self.i_ready.eq(1)
                with m.If(self.i_valid):
                    m.d.comb += wp.en.eq(widx < FRAME_WORDS)
                    m.d.sync += [widx.eq(widx + 1), flen.eq(self.i_len)]
                    for i in range(self.HW):
                        with m.If(widx == i):
                            m.d.sync += hw[i].eq(self.i_data)
                    ps = stream_pairs[0] + stream_pairs[1]
                    m.d.sync += [sum6.eq(Mux(widx == 0, 0, sum6) + Mux(widx >= 6, ps, 0)),
                                 sum4ip.eq(Mux(widx == 0, 0, sum4ip) + Mux((widx >= 4) & (widx <= 8), ps, 0)),
                                 sum4ic.eq(Mux(widx == 0, 0, sum4ic) + Mux(widx >= 9, ps, 0))]
                    with m.If(self.i_last):
                        m.next = "DECIDE"
            with m.State("DECIDE"):
                m.d.sync += [widx.eq(0), na_acc.eq(0), na_i.eq(0), fw.eq(0)]
                with m.If(is_arp):
                    m.d.sync += [kind.eq(1), rlen.eq(42), self.arp_replies.eq(self.arp_replies + 1)]
                    m.next = "SEND"
                with m.Elif(is_ns & ok6):
                    m.d.sync += [kind.eq(2), rlen.eq(86), self.na_replies.eq(self.na_replies + 1)]
                    m.next = "NASUM"
                with m.Elif(is_e6 & ok6):
                    m.d.sync += [kind.eq(4), rlen.eq(flen), self.echo6_replies.eq(self.echo6_replies + 1)]
                    m.next = "SEND"
                with m.Elif(is_e4 & ok4):
                    m.d.sync += [kind.eq(3), rlen.eq(flen), self.echo4_replies.eq(self.echo4_replies + 1)]
                    m.next = "SEND"
                with m.Else():
                    with m.If((is_ns | is_e6) & ~ok6 | is_e4 & ~ok4):
                        m.d.sync += self.csum_errors.eq(self.csum_errors + 1)
                    m.d.sync += self.dropped.eq(self.dropped + 1)
                    m.next = "RECV"
            with m.State("NASUM"):
                m.d.sync += [na_acc.eq(na_acc + na_term), na_i.eq(na_i + 1)]
                with m.If(na_i == len(na_terms) - 1):
                    m.next = "SEND"
            with m.State("SEND"):
                m.d.comb += [self.o_data.eq(outw), self.o_valid.eq(1), self.o_last.eq(fw == nfw - 1), self.o_len.eq(rlen)]
                # read port: keep the next frame word addressed
                m.d.comb += rp.addr.eq(Mux(self.o_ready, fw + 1, fw))
                with m.If(self.o_ready):
                    m.d.sync += fw.eq(fw + 1)
                    with m.If(fw == nfw - 1):
                        m.next = "RECV"
        return m
