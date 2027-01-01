"""NcmOutParser in Amaranth simulation: NTBs as a Linux host lays them out (model.LinuxNcmTx) give back the host's
frames, at any alignment, concatenated in one buffer, truncated, bad, and bundled up to 16 KiB."""
import random
import struct

import pytest
from amaranth.sim import Simulator

from amaranth_ip.frames import words_to_le
from amaranth_ncm import model as G
from amaranth_ncm.parser import NcmOutParser

def to_words(b):
    b = bytes(b) + bytes(-len(b) % 4)
    return list(struct.unpack("<%dI" % (len(b) // 4), b))


def run(p, buffers, ready_p=1.0, limit=200000, idle_max=3000):
    """Feed buffers (list of word lists; tlast on each list's last word); collect the datagrams. Returns
    ([(words, o_len)], counters). Stops idle_max clocks after the last output once all input is in (more than the
    longest NTB's store time)."""
    rng = random.Random(1)
    got, counters = [], {}
    done = {"in": False}

    async def src(ctx):
        for buf in buffers:
            for i, w in enumerate(buf):
                ctx.set(p.i_data, w); ctx.set(p.i_last, i == len(buf) - 1); ctx.set(p.i_valid, 1)
                await ctx.tick().until(p.i_ready)
        ctx.set(p.i_valid, 0)
        done["in"] = True

    async def sink(ctx):
        cur = []
        idle = 0
        for _ in range(limit):
            r = int(rng.random() < ready_p)
            ctx.set(p.o_ready, r)
            v, d, l, ln = ctx.get(p.o_valid), ctx.get(p.o_data), ctx.get(p.o_last), ctx.get(p.o_len)
            await ctx.tick()
            if r and v:
                cur.append(d)
                idle = 0
                if l:
                    got.append((cur, ln)); cur = []
            else:
                idle += 1
            if done["in"] and idle > idle_max:
                break
        for n in ("ntbs", "dgrams", "ntb_errors", "ndp_errors", "dgram_errors"):
            counters[n] = ctx.get(getattr(p, n))
    sim = Simulator(p)
    sim.add_clock(1e-8)
    sim.add_testbench(src); sim.add_testbench(sink)
    sim.run()
    return got, counters


def frames_of(got):
    """Datagrams (words with 2 leading pad bytes, o_len) -> frames."""
    out = []
    for words, ln in got:
        b = words_to_le(words)
        assert b[:2] == b"\0\0"
        assert len(words) == (ln + 2 + 3) // 4
        assert b[2 + ln:] == bytes(len(b) - 2 - ln)
        out.append(b[2:2 + ln])
    return out


def rand_frames(rng, n):
    fs = []
    for _ in range(n):
        ln = rng.choice([14, 15, 42, 60, 99, 333, rng.randint(14, 700)])
        fs.append(bytes(rng.randrange(256) for _ in range(ln)))
    return fs


@pytest.mark.parametrize("remainder", [0, 1, 2, 3])
def test_parser_linux_ntbs(remainder):
    """Linux-built NTBs with every datagram alignment (wNdpOutPayloadRemainder 0..3 -> datagram offsets of any byte
    phase), random frame lengths, 1-byte short-packet padding; random output backpressure."""
    rng = random.Random(remainder)
    tx = G.LinuxNcmTx(ndp_out_remainder=remainder, max_datagrams=8)
    frames = rand_frames(rng, 30)
    ntbs = tx.build_all(frames)
    got, c = run(NcmOutParser(), [to_words(t) for t in ntbs], ready_p=0.7)
    assert frames_of(got) == frames
    want = sum((G.parse_out_ntb(t) for t in ntbs), [])
    assert want == frames


def test_parser_concatenated_and_bad():
    """Several NTBs in one buffer (2048-byte NTBs end without a short packet, so they share a buffer), a bad
    signature (dropped to the buffer's end, counted), an NTB truncated by the buffer end, a bad NDP, a datagram past
    the end (stops that NDP)."""
    rng = random.Random(9)
    tx = G.LinuxNcmTx()
    fa = rand_frames(rng, 3)
    a1, _ = tx.build(fa)
    # a full 2048-byte NTB (the second frame fills it exactly)
    small = bytes(rng.randrange(256) for _ in range(100))
    for ln in range(2048, 1500, -1):
        big = bytes(rng.randrange(256) for _ in range(ln))
        t = G.LinuxNcmTx(max_datagrams=2)
        t.seq = tx.seq
        a2, n = t.build([small, big])
        if n == 2 and len(a2) == 2048 and a2[-1:] == big[-1:]:
            break
    assert len(a2) == 2048 and n == 2
    tx.seq += 1
    a3, _ = tx.build(fa[:1])
    bad_sig = bytearray(a3); bad_sig[0] ^= 1
    trunc = tx.build(fa)[0]
    bad_ndp = bytearray(tx.build(fa)[0]); bad_ndp[12] ^= 0xFF
    oob = bytearray(tx.build(fa)[0])
    struct.pack_into("<HH", oob, 12 + 8 + 4, 2000, 100)          # entry 1 runs past wBlockLength
    bufs = [to_words(a2) + to_words(a1),                          # 2048 + short in one buffer
            to_words(bad_sig),
            to_words(trunc)[:30],                                 # truncated by tlast
            to_words(bad_ndp),
            to_words(oob)]
    got, c = run(NcmOutParser(), bufs)
    fr = frames_of(got)
    assert fr[:2 + len(fa)] == [small, big] + fa
    rest = fr[2 + len(fa):]
    tr = G.parse_out_ntb(bytes(trunc[:120])) or []
    assert rest == tr + fa[:1]
    # NTBs: a2, a1, trunc, bad_ndp, oob parsed (bad_sig refused); bad_ndp's NDP refused; trunc's first datagram
    # (offset 184, past the 120 bytes that came) and oob's entry 1 refused
    assert tr == []
    assert c == dict(ntbs=5, dgrams=len(fr), ntb_errors=1, ndp_errors=1, dgram_errors=2)


def test_parser_one_byte_rule():
    """An NTB that would be exactly 1024 bytes gets Linux's extra zero byte (1025, wBlockLength 1025); a length that is
    not a multiple of 4 and the trailing byte must not upset the parser."""
    for ln in range(1024, 700, -1):
        f = bytes(range(256)) * 4
        t = G.LinuxNcmTx()
        ntb, _ = t.build([f[:ln]])
        if len(ntb) == 1025:
            break
    assert len(ntb) == 1025 and struct.unpack_from("<H", ntb, 8)[0] == 1025
    got, c = run(NcmOutParser(), [to_words(ntb)])
    assert frames_of(got) == [f[:ln]]
    assert c["ntb_errors"] == 0 and c["dgram_errors"] == 0


def _frames(rng, n, full_every=1):
    out = []
    for i in range(n):
        ln = 1514 if i % full_every == 0 else rng.randint(14, 1514)
        out.append(bytes(rng.randrange(256) for _ in range(ln)))
    return out


def test_parser_16k_bundled_ntbs():
    rng = random.Random(16)
    tx = G.LinuxNcmTx(tx_max=16384, ndp_out_remainder=2, max_datagrams=0)
    frames = _frames(rng, 23, full_every=1) + _frames(rng, 9, full_every=3)
    ntbs = tx.build_all(frames)
    assert [G.parse_out_ntb(t) is not None for t in ntbs] == [True] * len(ntbs)
    assert len(ntbs[0]) == 16384 and len(G.parse_out_ntb(ntbs[0])) == 10      # ten 1514-byte frames, padded to tx_max
    got, c = run(NcmOutParser(max_ntb_bytes=16384), [to_words(t) for t in ntbs], ready_p=0.8,
                 limit=400000, idle_max=12000)
    assert frames_of(got) == frames
    assert c["ntbs"] == len(ntbs) and c["dgrams"] == len(frames)
    assert c["ntb_errors"] == c["ndp_errors"] == c["dgram_errors"] == 0


def test_default_parser_drops_a_bundled_ntb():
    """A 16 KiB NTB at the 2048-byte parser: refused at wBlockLength (ntb_errors), nothing emitted, and the next
    (small) NTB in its own buffer still parses."""
    rng = random.Random(2)
    big = G.LinuxNcmTx(tx_max=16384, ndp_out_remainder=2).build_all(_frames(rng, 10))
    small = G.LinuxNcmTx(tx_max=2048, ndp_out_remainder=2, max_datagrams=1).build_all([b"\x11" * 60])
    got, c = run(NcmOutParser(), [to_words(t) for t in big + small], limit=100000, idle_max=12000)
    assert frames_of(got) == [b"\x11" * 60]
    assert c["ntb_errors"] == 1 and c["ntbs"] == 1
