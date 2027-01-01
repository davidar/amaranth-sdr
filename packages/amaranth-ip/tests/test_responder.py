"""NetResponder in Amaranth simulation: every reply byte for byte what frames.* builds for the request, what must be
dropped is dropped and counted, under random back-pressure."""
import random

import pytest
from amaranth.sim import Simulator

from amaranth_ip import frames as F
from amaranth_ip.responder import NetResponder

DEV = bytes.fromhex("020000000001"); DEV4 = bytes([169, 254, 0, 1]); DEV6 = bytes.fromhex("fe80000000000000000000fffe000001")
HOST = bytes.fromhex("0a0000000002"); HOST4 = bytes([169, 254, 7, 9]); HOST6 = F.eui64_ll(HOST)
ALL = bytes.fromhex("ff020000000000000000000000000001")


def to_words(f):
    b = b"\0\0" + f
    b += bytes(-len(b) % 4)
    return [int.from_bytes(b[i:i + 4], "little") for i in range(0, len(b), 4)]


def run(reqs, seed=1, router=False, ready_p=0.7):
    """Frames through the responder -> (reply frames as bytes, counters)."""
    dut = NetResponder(router=router)
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    out = []; cnt = {}; done = []

    async def feed(ctx):
        r = random.Random(seed)
        for f in reqs:
            ws = to_words(f)
            for i, w in enumerate(ws):
                ctx.set(dut.i_data, w); ctx.set(dut.i_last, int(i == len(ws) - 1)); ctx.set(dut.i_len, len(f))
                ctx.set(dut.i_valid, 1)
                while True:
                    rdy = ctx.get(dut.i_ready)
                    await ctx.tick()
                    if rdy:
                        break
                if r.random() < 0.1:
                    ctx.set(dut.i_valid, 0)
                    await ctx.tick().repeat(r.randrange(1, 4))
            ctx.set(dut.i_valid, 0)
        await ctx.tick().repeat(3000)
        for k in ("arp_replies", "na_replies", "echo4_replies", "echo6_replies", "dropped", "csum_errors"):
            cnt[k] = ctx.get(getattr(dut, k))
        done.append(1)

    async def sink(ctx):
        r = random.Random(seed + 99); cur = []
        while not done:
            rdy = int(r.random() < ready_p); ctx.set(dut.o_ready, rdy)
            v, d, l, n = ctx.get(dut.o_valid), ctx.get(dut.o_data), ctx.get(dut.o_last), ctx.get(dut.o_len)
            await ctx.tick()
            if v and rdy:
                cur.append(d)
                if l:
                    b = b"".join(w.to_bytes(4, "little") for w in cur)
                    assert b[:2] == b"\0\0" and len(cur) == (n + 2 + 3) // 4 and not any(b[2 + n:])
                    out.append(b[2:2 + n]); cur = []

    sim.add_testbench(feed); sim.add_testbench(sink, background=True)
    sim.run()
    return out, cnt


def payload(n, seed=0):
    r = random.Random(seed)
    return bytes(r.randrange(256) for _ in range(n))


def test_arp_neighbour_discovery_and_both_echoes():
    reqs = [F.arp_request(HOST, HOST4, DEV4), F.ns_request(HOST, HOST6, DEV6), F.ns_request(HOST, HOST6, DEV6, dad=True),
            F.echo4_request(HOST, DEV, HOST4, DEV4, 5, 1, payload(56)),
            F.echo6_request(HOST, DEV, HOST6, DEV6, 5, 2, payload(56))]
    want = [F.arp_reply(DEV, DEV4, reqs[0]), F.na_reply(DEV, DEV6, reqs[1]), F.na_reply(DEV, DEV6, reqs[2]),
            F.echo4_reply(DEV, DEV4, reqs[3]), F.echo6_reply(DEV, DEV6, reqs[4])]
    got, cnt = run(reqs)
    assert got == want
    assert cnt == dict(arp_replies=1, na_replies=2, echo4_replies=1, echo6_replies=1, dropped=0, csum_errors=0)


def test_router_flag_in_the_advertisement():
    req = F.ns_request(HOST, HOST6, DEV6)
    got, _ = run([req], router=True)
    assert got == [F.na_reply(DEV, DEV6, req, router=True)]


@pytest.mark.parametrize("n", [0, 1, 2, 3, 4, 5, 63, 64, 65, 700, 1400])
def test_echo_of_every_length_class(n):
    r4 = F.echo4_request(HOST, DEV, HOST4, DEV4, 9, n, payload(n, n))
    r6 = F.echo6_request(HOST, DEV, HOST6, DEV6, 9, n, payload(n, n + 1))
    got, _ = run([r4, r6], seed=n)
    assert got == [F.echo4_reply(DEV, DEV4, r4), F.echo6_reply(DEV, DEV6, r6)]


def test_echo_to_all_nodes_is_answered_from_the_own_address():
    req = F.echo6_request(HOST, b"\x33\x33\x00\x00\x00\x01", HOST6, ALL, 3, 4, payload(20))
    got, cnt = run([req])
    assert cnt["echo6_replies"] == 1 and len(got) == 1
    assert F.HostStack is not None and got[0][6:12] == DEV and got[0][22:38] == DEV6 and got[0][38:54] == HOST6
    icmp = got[0][54:]
    assert icmp[0] == 129 and F.inet_csum(got[0][22:54] + (len(icmp)).to_bytes(4, "big") + bytes([0, 0, 0, 58]) + icmp) == 0


def test_what_is_not_for_it_is_dropped_and_a_bad_checksum_counted():
    bad6 = bytearray(F.echo6_request(HOST, DEV, HOST6, DEV6, 1, 1, payload(8))); bad6[-1] ^= 1
    bad4 = bytearray(F.echo4_request(HOST, DEV, HOST4, DEV4, 1, 1, payload(8))); bad4[-1] ^= 1
    reqs = [F.arp_request(HOST, HOST4, bytes([10, 0, 0, 1])),                   # another address
            F.ns_request(HOST, HOST6, F.eui64_ll(HOST)),                        # another target
            F.build_udp6(DEV, HOST, HOST6, DEV6, 1000, 2000, b"udp", checksum=True),
            bytes(bad6), bytes(bad4),
            F.echo6_request(HOST, DEV, HOST6, DEV6, 1, 1, payload(8)) + b"\0",  # a trailing byte
            F.arp_request(HOST, HOST4, DEV4)]                                   # and it still answers afterwards
    got, cnt = run(reqs)
    assert got == [F.arp_reply(DEV, DEV4, reqs[-1])]
    assert cnt["dropped"] == 6 and cnt["csum_errors"] == 2 and cnt["arp_replies"] == 1
