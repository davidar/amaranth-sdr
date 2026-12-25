"""EtherboneSlave (amaranth_etherbone.slave) in Amaranth simulation against the reference slave (codec.Slave): the
same messages through both, replies compared byte for byte, bus operations compared one by one, the error register
carried across messages. The request sits in a Memory as a receiver would leave it; the bus stalls at random.
"""
import random
import struct

import pytest

amaranth = pytest.importorskip("amaranth")
from amaranth import *
from amaranth.lib.memory import Memory
from amaranth.sim import Simulator

from amaranth_etherbone import codec as EB
from amaranth_etherbone.slave import EtherboneSlave

SDB = 0xF000_0000
DEPTH = 160


class Harness(Elaboratable):
    """The engine with a request buffer (a Memory the testbench fills through a write port, as a receiver would)."""

    def __init__(self, base, depth):
        self.eng = EtherboneSlave(depth, base=base, sdb_address=SDB)
        self.depth = depth
        self.w_addr = Signal(range(depth)); self.w_data = Signal(32); self.w_en = Signal()

    def elaborate(self, platform):
        m = Module()
        m.submodules.eng = eng = self.eng
        m.submodules.mem = mem = Memory(shape=32, depth=self.depth, init=[])
        wp = mem.write_port(); rp = mem.read_port()
        m.d.comb += [wp.addr.eq(self.w_addr), wp.data.eq(self.w_data), wp.en.eq(self.w_en),
                     rp.addr.eq(eng.rq_addr), eng.rq_data.eq(rp.data)]
        return m


def words_of(msg, base):
    b = bytes(4 * base) + bytes(msg)
    b += bytes(-len(b) % 4)
    return list(struct.unpack("<%dI" % (len(b) // 4), b))


class Bus:
    """The user's side: a word memory, error addresses, up to `stall` wait clocks per operation; logs every operation."""

    def __init__(self, err_addrs=(), stall=3):
        self.mem, self.err_addrs, self.log, self.stall = {}, set(err_addrs), [], stall

    def read(self, a):
        e = a in self.err_addrs
        self.log.append(("r", a, None, None, e))
        return (0 if e else self.mem.get(a, a ^ 0x5A5A0000)), e

    def write(self, a, v, be):
        e = a in self.err_addrs
        self.log.append(("w", a, v, be, e))
        if not e:
            self.mem[a] = v
        return e


def run(messages, base=3, err_addrs=(), seed=0, stall=3, o_busy_p=0.2, depth=DEPTH):
    """The messages through one engine, one after another (the error register carries over); returns (dict(replies,
    verdicts, st = strobe counts), bus)."""
    out = dict(replies=[], verdicts=[], st={k: 0 for k in ("record", "write", "read", "error", "cfg", "bad_format")})
    bus = Bus(err_addrs, stall)
    rng = random.Random(seed + 1)
    h = Harness(base, depth)
    eng = h.eng

    async def tb(ctx):
        for msg in messages:
            ws = words_of(msg, base)
            assert len(ws) <= depth
            for k, w in enumerate(ws):
                ctx.set(h.w_addr, k); ctx.set(h.w_data, w); ctx.set(h.w_en, 1)
                await ctx.tick()
            ctx.set(h.w_en, 0)
            ctx.set(eng.length, len(msg))
            ctx.set(eng.header, ws[base])
            ctx.set(eng.start, 1)
            v = (ctx.get(eng.start_ok), ctx.get(eng.start_probe), ctx.get(eng.start_bad))
            assert sum(v) == 1
            out["verdicts"].append(["ok", "probe", "bad"][v.index(1)])
            await ctx.tick()
            ctx.set(eng.start, 0)
            cur, sent, stall_left = [], None, None
            for _ in range(50000):
                if not ctx.get(eng.busy):
                    break
                busy = int(not cur and rng.random() < o_busy_p)     # free from the first reply word on
                ctx.set(eng.o_busy, busy)
                ack = err = rdata = 0
                if ctx.get(eng.bus_stb):
                    if stall_left is None:
                        stall_left = rng.randrange(bus.stall + 1)
                    if stall_left == 0:
                        a, we, sel = ctx.get(eng.bus_addr), ctx.get(eng.bus_we), ctx.get(eng.bus_sel)
                        if we:
                            err = int(bool(bus.write(a, ctx.get(eng.bus_dat_w), sel)))
                        else:
                            rdata, e = bus.read(a)
                            err = int(e)
                        ack, stall_left = 1 - err, None
                    else:
                        stall_left -= 1
                ctx.set(eng.bus_ack, ack); ctx.set(eng.bus_err, err); ctx.set(eng.bus_dat_r, rdata)
                if ctx.get(eng.o_we):
                    assert not busy
                    cur.append(ctx.get(eng.o_data))
                for k in out["st"]:
                    out["st"][k] += ctx.get(getattr(eng, "st_" + k))
                if ctx.get(eng.o_send):
                    sent = b"".join(struct.pack("<I", w) for w in cur)
                await ctx.tick()
            else:
                raise AssertionError("engine never went idle")
            ctx.set(eng.bus_ack, 0); ctx.set(eng.bus_err, 0)
            out["replies"].append(sent)

    sim = Simulator(h)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
    return out, bus


def reference(messages, err_addrs=()):
    bus = Bus(err_addrs)
    sl = EB.Slave(read=bus.read, write=bus.write, sdb_addr=SDB)
    replies = []
    for msg in messages:
        replies.append(sl.handle(msg))
    return replies, bus


def check(messages, **kw):
    out, bus = run(messages, **kw)
    ref, rbus = reference(messages, kw.get("err_addrs", ()))
    assert out["replies"] == ref
    assert bus.log == rbus.log
    return out


def wr(addr, vals, flags=0, be=0xF):
    return EB.Record(writes=vals, base_write=addr, flags=flags, be=be)


def rd(addrs, ret=0x80, flags=0, be=0xF):
    return EB.Record(reads=addrs, base_ret=ret, flags=flags, be=be)


def test_record_shapes_both_paddings():
    """Writes only, reads only, both in one record, several records, WFF, the reply flags, byte enables on the bus."""
    msgs = []
    for pad in (True, False):
        msgs += [EB.encode([wr(0x100, [1, 2, 3])], pad=pad),
                 EB.encode([rd([0x100, 0x104, 0x108], ret=0x55)], pad=pad),
                 EB.encode([EB.Record(writes=[9, 8], base_write=0x20, reads=[0x20, 0x24], base_ret=0x40)], pad=pad),
                 EB.encode([wr(0x200, [7, 6], flags=EB.F_WFF), rd([0x200], flags=EB.F_BCA | EB.F_RFF | EB.F_CYC),
                            wr(0x300, [5], be=0x3), rd([0x300, 0x204], ret=0x99, be=0x1)], pad=pad)]
    out = check(msgs)
    assert out["verdicts"] == ["ok"] * len(msgs)
    rep = EB.decode(out["replies"][7])
    assert rep.nr and rep.records[0].flags == EB.F_WCA | EB.F_WFF | EB.F_CYC and rep.records[1].be == 0x1


def test_probes_and_bad_headers():
    good_probe = EB.probe(0x12345678)
    msgs = [good_probe, EB.probe(0xCAFEF00D, litex=True),
            b"\x4e\x6f\x11",                                   # runt
            b"\x4e\x6f\x11\x44",                               # probe shorter than 8 bytes
            b"\x4e\x70\x10\x44" + bytes(8),                    # magic
            b"\x4e\x6f\x20\x44" + bytes(8),                    # version 2
            b"\x4e\x6f\x10\x22" + bytes(8)]                    # 16-bit widths only
    out, _ = run(msgs)
    assert out["verdicts"] == ["probe", "probe", "bad", "bad", "bad", "bad", "bad"]
    assert out["replies"][0] == EB.probe_reply(0x12345678)
    assert out["replies"][1] == EB.probe_reply(0xCAFEF00D)
    assert out["replies"][2:] == [None] * 5


def test_record_past_the_end_drops_the_whole_message():
    good = EB.encode([wr(0x10, [1]), rd([0x10, 0x14, 0x18])])
    out, bus = run([good[:-4], good[:-9]])
    assert out["replies"] == [None, None] and bus.log == []
    assert out["st"]["bad_format"] == 2


def test_config_space_and_error_register():
    """Errors shift in across messages, config reads (RCA) see them, the SDB pointer and MSI words, WCA writes are
    ignored and leave the register alone."""
    msgs = [EB.encode([wr(0xBAD0, [1]), rd([0x10, 0xBAD4])]),
            EB.cfg_read([0, 4, 8, 12, 0x28, 0x2C, 0x30], cookie=0x77),
            EB.encode([wr(0x0, [0xFFFF], flags=EB.F_WCA), rd([4], flags=EB.F_RCA)]),
            EB.encode([rd([0xBAD0, 0x10]), rd([0, 4], flags=EB.F_RCA)])]
    out = check(msgs, err_addrs={0xBAD0, 0xBAD4})
    vals = [v for r in EB.decode(out["replies"][1]).records for v in r.writes]
    assert vals == [0, 0b101, 0, SDB, 0, 2, 0]
    assert out["st"]["error"] == 3 and out["st"]["cfg"] == 7 + 2 + 2


def test_maximum_counts():
    """255 writes and 255 reads in one record (the largest the 8-bit counts allow), with stalls on every operation."""
    msg = EB.encode([EB.Record(writes=list(range(255)), base_write=0x1000, flags=EB.F_WFF,
                               reads=[0x1000 + 4 * k for k in range(255)], base_ret=0x2000)])
    out = check([msg], stall=2, depth=600)
    assert out["st"]["write"] == 255 and out["st"]["read"] == 255 and out["st"]["record"] == 2   # + the pad record


@pytest.mark.parametrize("name", ["libeb_read", "libeb_write", "libeb_padded", "litex_write", "litex_read",
                                  "litex_flags", "wbtool_write", "wbtool_read"])
def test_stock_client_packets(name):
    """The exact messages libetherbone, LiteX and wishbone-tool send (codec builders), against the reference."""
    msg = {"libeb_read": lambda: EB.libeb_read([0x10, 0x14, 0x18], ret_addr=0x8000),
           "libeb_write": lambda: EB.libeb_write(0x40, [1, 2, 3], fifo=True),
           "libeb_padded": lambda: EB.libeb_read([0x20], pad=True),
           "litex_write": lambda: EB.litex_write(0x80, [0xDEAD, 0xBEEF]),
           "litex_read": lambda: EB.litex_read([0x80, 0x84], cookie=0x1234),
           "litex_flags": lambda: EB.litex_record(EB.LITEX["rff"] | EB.LITEX["cyc"], 0xF, [5], 0x90, [0x90], 0x44),
           "wbtool_write": lambda: EB.wbtool_write(0xC0, 0x01020304),
           "wbtool_read": lambda: EB.wbtool_read(0xC0)}[name]()
    check([msg], seed=len(name))


def test_random_messages_against_the_reference():
    rng = random.Random(7)
    msgs = []
    addrs = [0x0, 0x4, 0x8, 0xC, 0x28, 0x2C, 0x100, 0x104, 0xBAD0]
    for _ in range(30):
        recs = []
        for _r in range(rng.randrange(1, 4)):
            recs.append(EB.Record(writes=[rng.getrandbits(32) for _ in range(rng.choice([0, 1, 3]))],
                                  base_write=rng.choice(addrs), reads=[rng.choice(addrs) for _ in
                                                                       range(rng.choice([0, 1, 2]))],
                                  base_ret=rng.getrandbits(32), be=rng.choice([0xF, 0x3, 0x0]),
                                  flags=rng.choice([0, EB.F_WFF, EB.F_WCA, EB.F_RCA, EB.F_BCA | EB.F_RFF | EB.F_CYC])))
        msgs.append(EB.encode(recs, pad=rng.random() < 0.5))
    check(msgs, err_addrs={0xBAD0}, seed=3)
