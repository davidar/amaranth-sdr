"""NcmOutParser against a Python model of docs/PARSER_RULES.md: valid NTBs (model.LinuxNcmTx, model.build_ntb, NDP16
chains) and mutated ones (every NTH16 / NDP16 / entry field, truncation by i_last, several NTBs per buffer, trailing
words), compared on every datagram (pad bytes, frame bytes, o_len) and on the five counters.

NCM_RULES_N (default 400) NTBs per run, NCM_RULES_N16 (default 100) for the 16 KiB build. NTBs share one simulation in
chunks; a chunk that differs is run again buffer by buffer to name the first that does."""
import os
import random
import struct

from amaranth.sim import Simulator

from amaranth_ip.frames import words_to_le
from amaranth_ncm import model as G
from amaranth_ncm.parser import NcmOutParser

COUNTERS = ("ntbs", "dgrams", "ntb_errors", "ndp_errors", "dgram_errors")


def to_words(b):
    b = bytes(b) + bytes(-len(b) % 4)
    return list(struct.unpack("<%dI" % (len(b) // 4), b))


def simulate(buffers, max_ntb_bytes=2048, ready_seed=None, idle_max=4000, limit=5_000_000):
    """Feed `buffers` (lists of words, i_last on each list's last word). Returns (datagrams, counters); a datagram is
    the raw output bytes (pads included) and o_len."""
    p = NcmOutParser(max_ntb_bytes=max_ntb_bytes)
    got, res, done = [], {}, {"in": False}
    rng = random.Random(ready_seed)

    async def src(ctx):
        for buf in buffers:
            for i, w in enumerate(buf):
                ctx.set(p.i_data, w); ctx.set(p.i_last, i == len(buf) - 1); ctx.set(p.i_valid, 1)
                await ctx.tick().until(p.i_ready)
        ctx.set(p.i_valid, 0)
        done["in"] = True

    async def sink(ctx):
        cur, idle = [], 0
        for _ in range(limit):
            r = 1 if ready_seed is None else int(rng.random() < 0.6)
            ctx.set(p.o_ready, r)
            v, d, l, ln = ctx.get(p.o_valid), ctx.get(p.o_data), ctx.get(p.o_last), ctx.get(p.o_len)
            await ctx.tick()
            if v and r:
                cur.append(d); idle = 0
                if l:
                    got.append((words_to_le(cur), ln)); cur = []
            else:
                idle += 1
            if done["in"] and idle > idle_max:
                break
        res["c"] = tuple(ctx.get(getattr(p, n)) for n in COUNTERS)
        res["partial"] = len(cur)

    sim = Simulator(p)
    sim.add_clock(1e-8)
    sim.add_testbench(src); sim.add_testbench(sink)
    sim.run()
    assert res["partial"] == 0, "a datagram was left half out"
    return got, res["c"]


# ---- the rules as a Python model -------------------------------------------------------------------------------------

def spec_model(buffers, max_ntb_bytes=2048):
    """docs/PARSER_RULES.md applied to word buffers. Returns (datagrams as the parser emits them, counters)."""
    c = dict.fromkeys(COUNTERS, 0)
    out = []
    for buf in buffers:
        pos = 0
        while pos < len(buf):                                           # F1
            rest = buf[pos:]
            if len(rest) < 3:                                           # H1
                c["ntb_errors"] += 1
                break
            sig = rest[0]
            hlen = rest[1] & 0xFFFF
            blen, ndp = rest[2] & 0xFFFF, rest[2] >> 16
            if sig != G.NTH16_SIGN or hlen != 12 or blen < 12 or blen > max_ntb_bytes:     # H2-H5
                c["ntb_errors"] += 1
                break                                                   # discard to i_last
            c["ntbs"] += 1                                              # H7
            nwords = min(len(rest), (blen + 3) // 4)                    # F2
            b = words_to_le(rest[:nwords])
            bound = min(blen, 4 * nwords)
            pos += nwords
            taken = 0
            while ndp != 0:                                             # D1
                if (taken == 8 or ndp % 4 or ndp < 12 or ndp + 16 > bound):          # D2-D4
                    c["ndp_errors"] += 1
                    break
                nsig, wlen, nxt = struct.unpack_from("<IHH", b, ndp)
                if nsig != G.NDP16_NOCRC_SIGN or wlen < 16 or wlen % 4 or ndp + wlen > bound:   # D5-D7
                    c["ndp_errors"] += 1
                    break
                taken += 1
                for k in range((wlen - 8) // 4):                        # E2
                    idx, ln = struct.unpack_from("<HH", b, ndp + 8 + 4 * k)
                    if idx == 0 or ln == 0:                             # E1
                        break
                    if ln < 14 or idx + ln > bound:                     # E3, E4
                        c["dgram_errors"] += 1
                        break
                    c["dgrams"] += 1                                    # E5-E7
                    raw = b"\0\0" + b[idx:idx + ln]
                    out.append((raw + bytes(-len(raw) % 4), ln))        # O1, O2
                ndp = nxt
    return out, tuple(c[n] for n in COUNTERS)


# ---- NTB generator -------------------------------------------------------------------------------------------------

def _frame(rng):
    ln = rng.choice([14, 15, 16, 17, 42, 60, 61, 62, 63, rng.randint(14, 120), rng.randint(14, 400)])
    return bytes(rng.randrange(256) for _ in range(ln))


def _valid_ntb(rng, max_ntb_bytes):
    kind = rng.random()
    if kind < 0.45:
        tx = G.LinuxNcmTx(tx_max=2048, ndp_out_remainder=rng.randrange(4), max_datagrams=rng.choice([1, 2, 4, 8]))
        tx.seq = rng.randrange(65536)
        ntb, _ = tx.build([_frame(rng) for _ in range(rng.randint(1, 4))])
        if len(ntb) > 900 and rng.random() < 0.7:                       # keep most NTBs short (simulation time)
            ntb, _ = tx.build([_frame(rng)])
        return bytearray(ntb)
    if kind < 0.8:
        frames = [_frame(rng) for _ in range(rng.randint(1, 3))]
        return bytearray(G.build_ntb(rng.randrange(65536), frames))
    # an NDP16 chain: n NDP16s, each 1-2 entries
    n = rng.randint(1, 10)
    frames = [_frame(rng) for _ in range(rng.randint(1, 3))]
    ndps, off = [], 12
    for _ in range(n):
        ndps.append(off); off += 8 + 4 * 3
    fo, offs = off, []
    for f in frames:
        fo = (fo + 3) // 4 * 4 + 2
        offs.append(fo); fo += len(f)
    blen = (fo + 3) // 4 * 4
    b = bytearray(blen)
    struct.pack_into("<IHHHH", b, 0, G.NTH16_SIGN, 12, rng.randrange(65536), blen, 12)
    for i, o in enumerate(ndps):
        struct.pack_into("<IHH", b, o, G.NDP16_NOCRC_SIGN, 20, ndps[i + 1] if i + 1 < n else 0)
        for k in range(rng.randint(1, 2)):
            j = rng.randrange(len(frames))
            struct.pack_into("<HH", b, o + 8 + 4 * k, offs[j], len(frames[j]))
    for o, f in zip(offs, frames):
        b[o:o + len(f)] = f
    return b


def _u16(b, o, v):
    if o + 2 <= len(b):
        struct.pack_into("<H", b, o, v & 0xFFFF)


def _mutate(rng, b, max_ntb_bytes):
    """One or two random field mutations of an NTB (bytearray), keyed on the CDC-NCM structure."""
    blen = struct.unpack_from("<H", b, 8)[0]
    ndp = struct.unpack_from("<H", b, 10)[0]
    for _ in range(rng.choice([1, 1, 2])):
        m = rng.randrange(17)
        small = rng.choice([0, 1, 2, 3, 4, 8, 11, 12, 13, 14, 15, 16, 17, 20, 24, 28])
        if m == 0:
            struct.pack_into("<I", b, 0, rng.choice([0, G.NDP16_NOCRC_SIGN, G.NTH16_SIGN ^ (1 << rng.randrange(32))]))
        elif m == 1:
            _u16(b, 4, rng.choice([0, 8, 11, 13, 16, 0xFFFF]))
        elif m == 2:
            _u16(b, 8, rng.choice([small, blen - 1, blen - 4, blen + 1, blen + 100, max_ntb_bytes,
                                   max_ntb_bytes + 1, 0xFFFF, rng.randrange(65536)]))
        elif m == 3:
            _u16(b, 10, rng.choice([small, blen - 16, blen - 8, blen, ndp + 1, ndp + 2, ndp + 4, rng.randrange(256)]))
        elif m == 4 and ndp + 4 <= len(b):
            struct.pack_into("<I", b, ndp, rng.choice([0, G.NDP16_CRC_SIGN, G.NTH16_SIGN,
                                                       G.NDP16_NOCRC_SIGN ^ (1 << rng.randrange(32))]))
        elif m == 5:
            _u16(b, ndp + 4, rng.choice([small, 18, 22, 32, 64, blen, blen - ndp, blen - ndp + 4, 0xFFFC]))
        elif m == 6:
            _u16(b, ndp + 6, rng.choice([small, ndp, ndp + 20, blen - 16, rng.randrange(256)]))
        elif m in (7, 8, 9):                                            # an entry slot
            k = rng.randrange(4)
            o = ndp + 8 + 4 * k
            idx = rng.choice([0, 1, 2, 3, 4, 11, 12, 13, rng.randrange(blen + 8), blen, 0xFFF0])
            ln = rng.choice([0, 1, 13, 14, 15, rng.randrange(1, 200), blen, max(0, blen - idx), max(0, blen - idx + 1),
                             0xFFF0])
            _u16(b, o, idx); _u16(b, o + 2, ln)
        elif m == 10:                                                   # a random byte of the header area
            o = rng.randrange(min(len(b), 64))
            b[o] = rng.randrange(256)
        elif m == 11:                                                   # wBlockLength not a multiple of 4
            _u16(b, 8, blen - rng.randint(1, 3))
        # m 12-16: no field change (truncation / sharing / trailing words below)
    return b


def gen_buffers(seed, n, max_ntb_bytes=2048):
    """n NTBs in buffers: one per buffer mostly; sometimes several per buffer (each but the last rounded up to whole
    words, as F1 frames them), truncated by i_last, or followed by stray words."""
    rng = random.Random(seed)
    bufs, cur = [], []
    for _ in range(n):
        b = _valid_ntb(rng, max_ntb_bytes)
        if rng.random() < 0.6:
            b = _mutate(rng, b, max_ntb_bytes)
        w = to_words(b)
        r = rng.random()
        if r < 0.08:
            w = w[:rng.randint(1, len(w))]                              # truncated by i_last
            bufs.append(cur + w); cur = []
        elif r < 0.25:
            cur += w                                                    # shares the buffer with the next NTB
        elif r < 0.30:
            bufs.append(cur + w + [rng.choice([0, 0x484D434E, rng.getrandbits(32)])] * rng.randint(1, 3)); cur = []
        else:
            bufs.append(cur + w); cur = []
    if cur:
        bufs.append(cur)
    return bufs


# ---- the comparison -------------------------------------------------------------------------------------------------

def compare(total, base_seed, max_ntb_bytes=2048, chunk=200):
    """Returns the summed counters; asserts that the gateware and the model agree."""
    tot = [0] * len(COUNTERS)
    for i in range((total + chunk - 1) // chunk):
        seed = base_seed + i
        bufs = gen_buffers(seed, min(chunk, total - i * chunk), max_ntb_bytes)
        new, want = simulate(bufs, max_ntb_bytes, ready_seed=seed ^ 0x5A5A), spec_model(bufs, max_ntb_bytes)
        if new != want:
            for k, buf in enumerate(bufs):
                a, b = simulate([buf], max_ntb_bytes), spec_model([buf], max_ntb_bytes)
                assert a == b, (seed, k, ["%08x" % x for x in buf])
        assert new == want, seed
        tot = [x + y for x, y in zip(tot, new[1])]
    return dict(zip(COUNTERS, tot))


def test_parser_matches_the_rules():
    s = compare(int(os.environ.get("NCM_RULES_N", "400")), 0x0C7)
    assert all(v > 0 for v in s.values()), s                    # the mutations reach every counter


def test_parser_16k_matches_the_rules():
    compare(int(os.environ.get("NCM_RULES_N16", "100")), 0x16C, max_ntb_bytes=16384)
