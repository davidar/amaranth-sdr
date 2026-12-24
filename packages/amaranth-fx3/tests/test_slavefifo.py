# SPDX-License-Identifier: MIT
"""Tests of the slave-FIFO bus master's parts (amaranth_fx3.slavefifo), the stream component, generation, and the
Icarus acceptance bench (bench/sim-slavefifo.sh, skipped without Icarus).

    python -m pytest -q
"""
import os, random, shutil, subprocess

import pytest
from amaranth import *
from amaranth.sim import Simulator

from amaranth_fx3 import slavefifo as G

PKG = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def run(dut, benches, clocks=("sync",), timeout=200000):
    sim = Simulator(dut)
    for c in clocks:
        sim.add_clock(1e-8, domain=c)
    for b in benches:
        sim.add_testbench(b)
    sim.run_until(timeout * 1e-8)


def hdr(nbytes, seq=0):
    return (seq & 0xFFF) << 16 | nbytes


# ---- arbitration order -------------------------------------------------------------------------------------------

def test_next_addr_py():
    seq, a = [], 0
    for _ in range(8):
        seq.append(a); a = G.next_addr_py(a)
    assert seq == [0, 2, 1, 3, 0, 2, 1, 3]


def test_arbitration_order():
    """All four threads locally ready, the FX3 never READY: the bus master visits 0, 2, 1, 3, ... holding each
    address for the settle time, and never strobes."""
    bm = G.BusMaster()
    seen, strobes = [], []

    async def tb(ctx):
        for j in range(2):
            ctx.set(bm.rd[j]["local_empty"], 1); ctx.set(bm.rd[j]["guard_ok"], 1); ctx.set(bm.wr[j]["avail"], 1)
        ctx.set(bm.enb, 1); ctx.set(bm.ctl, 0)
        last, run_len = None, 0
        for _ in range(200):
            await ctx.tick()
            a = ctx.get(bm.fifoadr)
            if ctx.get(bm.slrd) == 0 or ctx.get(bm.slwr) == 0:
                strobes.append(a)
            if a != last:
                if last is not None:
                    seen.append((last, run_len))
                last, run_len = a, 0
            run_len += 1
    run(bm, [tb])
    order = [a for a, _ in seen]
    assert order[:8] == [0, 2, 1, 3, 0, 2, 1, 3]
    assert all(n >= G.SETTLE_CLKS for _, n in seen)
    assert not strobes


def test_arbitration_skips_unready():
    """Only threads 1 and 3 locally ready: 0 and 2 are skipped without taking the bus."""
    bm = G.BusMaster()
    seen = []

    async def tb(ctx):
        ctx.set(bm.wr[0]["avail"], 1); ctx.set(bm.wr[1]["avail"], 1)
        ctx.set(bm.enb, 1); ctx.set(bm.ctl, 0)
        last = None
        for _ in range(120):
            await ctx.tick()
            a = ctx.get(bm.fifoadr)
            if a != last:
                seen.append(a); last = a
    run(bm, [tb])
    assert seen[:5] == [0, 1, 3, 1, 3]       # starts at reset value 0, then only 1 and 3


def test_enb_holds():
    """With gpif_enb low the state machine does not move."""
    bm = G.BusMaster()
    res = {}

    async def tb(ctx):
        for j in range(2):
            ctx.set(bm.wr[j]["avail"], 1)
        ctx.set(bm.enb, 0)
        for _ in range(100):
            await ctx.tick()
        res["held"] = (ctx.get(bm.fifoadr), ctx.get(bm.state))
    run(bm, [tb])
    assert res["held"] == (0, 0)


# ---- framing checker ---------------------------------------------------------------------------------------------

def stream_in(ctx, valid, data, last, ready, words, gap=0.0, rng=None):
    async def go():
        for w, l in words:
            while rng and rng.random() < gap:
                ctx.set(valid, 0); await ctx.tick()
            ctx.set(data, w); ctx.set(last, l); ctx.set(valid, 1)
            await ctx.tick().until(ready)
        ctx.set(valid, 0)
    return go()


def check_framer(words, rng_seed=1):
    chk = G.FrameChecker()
    out, errs = [], [0]
    rng = random.Random(rng_seed)

    async def src(ctx):
        await stream_in(ctx, chk.i_valid, chk.i_data, chk.i_last, chk.i_ready, words, gap=0.3, rng=rng)

    async def sink(ctx):
        r2 = random.Random(rng_seed + 1)
        for _ in range(16000):
            ctx.set(chk.o_ready, r2.random() < 0.7)
            await ctx.tick()
        ctx.set(chk.o_ready, 1)

    async def mon(ctx):
        async for _, _, v, r, d, l, e in ctx.tick().sample(chk.o_valid, chk.o_ready, chk.o_data,
                                                                    chk.o_last, chk.error):
            if v and r:
                out.append((d, l))
            if e:
                errs[0] += 1
    sim = Simulator(chk)
    sim.add_clock(1e-8)
    sim.add_testbench(src); sim.add_testbench(sink); sim.add_process(mon)
    sim.run_until(20000e-8)
    return out, errs[0]


def test_framer_concatenated_and_bad():
    A = [(hdr(12, 1), 0), (0xA1, 0), (0xA2, 0)]                 # 3 words
    B = [(hdr(4, 2), 0)]                                        # 1 word
    C = [(hdr(5, 3), 0), (0xC1, 1)]                             # 5 bytes -> 2 words; bus tlast here
    bad = [(hdr(0, 4), 0), (0xBAD, 0), (0xBAD, 1)]              # 0 words: error, drop to tlast
    D = [(hdr(8, 5), 0), (0xD1, 0)]                             # 2 words, no bus tlast at its end
    E = [(hdr(16, 6), 0), (0xE1, 1), (0xE2, 0), (0xE3, 1)]      # bus tlast inside the packet: ignored
    big = [(hdr(4 * 4097, 7), 0), (1, 0), (2, 1)]               # 4097 words: error
    F = [(hdr(4 * 4096, 8), 0)] + [(i, 0) for i in range(1, 4095)] + [(4095, 1)]   # largest legal packet
    words = A + B + C + bad + D + E + big + F
    out, errs = check_framer(words)
    assert errs == 2
    want = [w for w, _ in A + B + C + D + E + F]
    assert [d for d, _ in out] == want
    lasts = [i for i, (_, l) in enumerate(out) if l]
    ends, k = [], 0
    for pkt in (A, B, C, D, E, F):
        k += len(pkt); ends.append(k - 1)
    assert lasts == ends


def test_framer_bad_header_alone_with_tlast():
    out, errs = check_framer([(hdr(0), 1), (hdr(4), 1)])
    assert errs == 1 and out == [(hdr(4), 1)]


# ---- packing -----------------------------------------------------------------------------------------------------

def test_packer():
    pk = G.Packer()
    pkts = [[1], [2, 3], [4, 5, 6], [7, 8, 9, 10, 11]]
    words = [(w, i == len(p) - 1) for p in pkts for i, w in enumerate(p)]
    out = []
    rng = random.Random(3)

    async def src(ctx):
        await stream_in(ctx, pk.i_valid, pk.i_data, pk.i_last, pk.i_ready, words, gap=0.3, rng=rng)

    async def sink(ctx):
        r2 = random.Random(4)
        for _ in range(300):
            ctx.set(pk.o_ready, r2.random() < 0.6)
            await ctx.tick()

    async def mon(ctx):
        async for _, _, v, r, d, l in ctx.tick().sample(pk.o_valid, pk.o_ready, pk.o_data, pk.o_last):
            if v and r:
                out.append((d >> 32, d & 0xFFFFFFFF, l))
    sim = Simulator(pk); sim.add_clock(1e-8)
    sim.add_testbench(src); sim.add_testbench(sink); sim.add_process(mon)
    sim.run_until(300e-8)
    assert out == [(1, 0, 1), (2, 3, 1), (4, 5, 0), (6, 0, 1), (7, 8, 0), (9, 10, 0), (11, 0, 1)]


def test_unpacker():
    up = G.Unpacker()
    # packets as 64-bit beats; odd counts end in a don't-care low half; byte lengths not multiples of 4
    p1 = [hdr(4)]                         # 1 word
    p2 = [hdr(7), 0x22]                   # 7 bytes -> 2 words
    p3 = [hdr(9), 0x32, 0x33]             # 9 bytes -> 3 words
    p4 = [hdr(16), 0x42, 0x43, 0x44]
    beats = []
    for p in (p1, p2, p3, p4):
        q = p + ([0xDEADBEEF] if len(p) % 2 else [])
        for b in range(len(q) // 2):
            beats.append(((q[2 * b] << 32) | q[2 * b + 1], b == len(q) // 2 - 1))
    out = []
    rng = random.Random(5)

    async def src(ctx):
        await stream_in(ctx, up.i_valid, up.i_data, up.i_last, up.i_ready, beats, gap=0.3, rng=rng)

    async def sink(ctx):
        r2 = random.Random(6)
        for _ in range(300):
            ctx.set(up.o_ready, r2.random() < 0.6)
            await ctx.tick()

    async def mon(ctx):
        async for _, _, v, r, d, l in ctx.tick().sample(up.o_valid, up.o_ready, up.o_data, up.o_last):
            if v and r:
                out.append((d, l))
    sim = Simulator(up); sim.add_clock(1e-8)
    sim.add_testbench(src); sim.add_testbench(sink); sim.add_process(mon)
    sim.run_until(300e-8)
    want = [(w, i == len(p) - 1) for p in (p1, p2, p3, p4) for i, w in enumerate(p)]
    assert out == [(w, int(l)) for w, l in want]


# ---- packet gate -------------------------------------------------------------------------------------------------

def test_packet_gate():
    st = G.PacketStore(32, 16)
    res = {}

    async def tb(ctx):
        ctx.set(st.r_en, 0)
        for i in range(5):                          # a packet of 5, last word withheld
            ctx.set(st.w_data, i); ctx.set(st.w_last, 0); ctx.set(st.w_en, 1)
            await ctx.tick()
        ctx.set(st.w_en, 0)
        for _ in range(5):
            await ctx.tick()
        res["before"] = ctx.get(st.r_valid)
        ctx.set(st.w_data, 5); ctx.set(st.w_last, 1); ctx.set(st.w_en, 1)
        await ctx.tick()
        ctx.set(st.w_en, 0)
        await ctx.tick()
        await ctx.tick()
        res["after"] = ctx.get(st.r_valid)
        got = []
        ctx.set(st.r_en, 1)
        for _ in range(10):
            if ctx.get(st.r_valid):
                got.append((ctx.get(st.r_data), ctx.get(st.r_last)))
            await ctx.tick()
        res["got"] = got
        res["packets"] = ctx.get(st.packets)
    run(st, [tb], timeout=200)
    assert res["before"] == 0 and res["after"] == 1
    assert res["got"] == [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0), (5, 1)]
    assert res["packets"] == 0


def test_packet_gate_release_when_full():
    st = G.PacketStore(32, 8, release_when_full=True)
    res = {}

    async def tb(ctx):
        for i in range(8):
            ctx.set(st.w_data, i); ctx.set(st.w_last, 0); ctx.set(st.w_en, 1)
            await ctx.tick()
        ctx.set(st.w_en, 0)
        await ctx.tick(); await ctx.tick()
        res["full_open"] = ctx.get(st.r_valid)
    run(st, [tb], timeout=100)
    assert res["full_open"] == 1


# ---- parameters, framing options, the stream component --------------------------------------------------------

def test_params_validate():
    with pytest.raises(ValueError):
        G.BusMaster(buffer_words=3000)
    with pytest.raises(ValueError):
        G.BusMaster(buffer_words=256, usb_packet_words=512)
    with pytest.raises(ValueError):
        G.OutPath(5, width=64, framing="buffer")
    with pytest.raises(ValueError):
        G.SlaveFifo(width=64, framing="buffer")
    with pytest.raises(ValueError):
        G.FlatSlaveFifo32(rename={"nope": "x"})


def test_length_field_moved():
    """A length field in bits [31:16] (bytes) frames the same packets as the default field in [15:0]."""
    chk = G.FrameChecker(length_field=(16, 16))
    words = [((12 << 16) | 7, 0), (0xA1, 0), (0xA2, 0), ((4 << 16) | 9, 1)]
    out = []

    async def src(ctx):
        await stream_in(ctx, chk.i_valid, chk.i_data, chk.i_last, chk.i_ready, words)

    async def mon(ctx):
        ctx.set(chk.o_ready, 1)
        async for _, _, v, d, l in ctx.tick().sample(chk.o_valid, chk.o_data, chk.o_last):
            if v:
                out.append((d, l))
    sim = Simulator(chk); sim.add_clock(1e-8)
    sim.add_testbench(src); sim.add_process(mon)
    sim.run_until(100e-8)
    assert out == [((12 << 16) | 7, 0), (0xA1, 0), (0xA2, 1), ((4 << 16) | 9, 1)]


class _Paths(Elaboratable):
    """OutPath + InPath with the four domains they use: gpif (bus), gx (bus clock, CDC reset), fifo / fx (stream)."""

    def __init__(self, **kw):
        self.op = G.OutPath(5, **kw)
        self.ip = G.InPath(5, **{k: v for k, v in kw.items() if k != "framing"})

    def elaborate(self, platform):
        m = Module()
        for n in ("gpif", "gx", "fifo", "fx"):
            m.domains += ClockDomain(n)
        m.d.comb += [ClockSignal("gx").eq(ClockSignal("gpif")), ResetSignal("gx").eq(ResetSignal("gpif")),
                     ClockSignal("fx").eq(ClockSignal("fifo")), ResetSignal("fx").eq(ResetSignal("fifo"))]
        m.submodules.op = self.op
        m.submodules.ip = self.ip
        return m


def test_out_path_buffer_framing_32():
    """framing="buffer", width 32: each FX3 buffer (push_last on its last word) comes out as one packet, whole."""
    dut = _Paths(width=32, framing="buffer", buffer_words=64)
    op = dut.op
    bufs = [[0x100 + i for i in range(n)] for n in (1, 5, 64, 3)]
    out = []

    async def bus(ctx):
        await ctx.tick("gpif").repeat(4)
        for b in bufs:
            for i, w in enumerate(b):
                ctx.set(op.push_data, w); ctx.set(op.push_last, i == len(b) - 1); ctx.set(op.push_en, 1)
                await ctx.tick("gpif")
            ctx.set(op.push_en, 0)
            await ctx.tick("gpif").until(op.local_empty)

    async def sink(ctx):
        rng = random.Random(9)
        pkt = []
        for _ in range(3000):
            ctx.set(op.tready, rng.random() < 0.7)
            await ctx.tick("fifo")
        ctx.set(op.tready, 1)

    async def mon(ctx):
        pkt = []
        async for _, _, v, r, d, l in ctx.tick("fifo").sample(op.tvalid, op.tready, op.tdata, op.tlast):
            if v and r:
                pkt.append(d)
                if l:
                    out.append(pkt); pkt = []
    sim = Simulator(dut)
    sim.add_clock(1e-8, domain="gpif"); sim.add_clock(1.37e-8, domain="fifo")
    sim.add_testbench(bus); sim.add_testbench(sink); sim.add_process(mon)
    sim.run_until(4000e-8)
    assert out == bufs


def test_in_path_32_tlast_only():
    """width 32 IN path: no header needed, tlast ends a packet; the store offers a packet only when it is whole."""
    dut = _Paths(width=32, framing="buffer", buffer_words=64)
    ip = dut.ip
    pkts = [[7], [1, 2, 3], [9] * 10]
    got = []

    async def src(ctx):
        await ctx.tick("fifo").repeat(4)
        for p in pkts:
            for i, w in enumerate(p):
                ctx.set(ip.tdata, w); ctx.set(ip.tlast, i == len(p) - 1); ctx.set(ip.tvalid, 1)
                await ctx.tick("fifo").until(ip.tready)
            ctx.set(ip.tvalid, 0)

    async def bus(ctx):
        pkt = []
        for _ in range(600):
            if ctx.get(ip.avail):
                ctx.set(ip.r_en, 1)
                pkt.append(ctx.get(ip.data))
                if ctx.get(ip.last):
                    got.append(pkt); pkt = []
            else:
                ctx.set(ip.r_en, 0)
            await ctx.tick("gpif")
    sim = Simulator(dut)
    sim.add_clock(1e-8, domain="gpif"); sim.add_clock(0.9e-8, domain="fifo")
    sim.add_testbench(src); sim.add_testbench(bus)
    sim.run_until(700e-8)
    assert got == pkts


@pytest.mark.parametrize("kw", [dict(), dict(width=32), dict(width=32, framing="buffer"),
                                dict(width=32, framing="buffer", buffer_words=1024, usb_packet_words=128,
                                     stream_domain="gpif")])
def test_component_elaborates(kw):
    from amaranth.back import rtlil
    from amaranth.lib import wiring
    c = G.SlaveFifo(**kw)
    assert isinstance(c, wiring.Component)
    assert len(c.out_data.payload.as_value()) == c.width + 1
    rtlil.convert(c, name="t", ports=[c.bus.d_o, c.debug])


def test_component_signature_flip():
    """A stream producer for in_data connects to the component with wiring.connect."""
    from amaranth.lib import stream, wiring

    class Producer(wiring.Component):
        def __init__(self):
            super().__init__({"o": wiring.Out(stream.Signature(G.packet_layout(32)))})

        def elaborate(self, platform):
            return Module()

    class Top(Elaboratable):
        def elaborate(self, platform):
            m = Module()
            m.submodules.f = f = G.SlaveFifo(width=32)
            m.submodules.p = p = Producer()
            wiring.connect(m, p.o, f.in_data)
            return m
    from amaranth.back import rtlil
    rtlil.convert(Top(), name="t", ports=[])


# ---- whole block: generation and the Icarus bench ----------------------------------------------------------------

def test_generate(tmp_path):
    p = tmp_path / "g.v"
    G.generate(str(p), variants=[(12, 12, 5, 5)])
    text = p.read_text()
    assert "module fx3_slave_fifo32 #(parameter DATA_RX_FIFO_SIZE = 12" in text
    assert "inout [31:0] gpif_d" in text
    for n, d, w in G.FLAT_PORTS:
        assert n in text
    G.generate(str(p), name="other", variants=[(12, 12, 5, 5)], rename={"bus_error": "my_error"})
    text = p.read_text()
    assert "module other #(" in text and "output [1:0] my_error" in text and "bus_error" not in text


@pytest.mark.skipif(not (shutil.which("iverilog") and shutil.which("vvp")), reason="Icarus not installed")
def test_icarus_bench(tmp_path):
    import sys
    env = dict(os.environ, SIM_DIR=str(tmp_path / "sim"), PYTHON=sys.executable)
    r = subprocess.run(["sh", os.path.join(PKG, "bench", "sim-slavefifo.sh")], env=env,
                       capture_output=True, text=True, timeout=3600)
    print(r.stdout[-4000:])
    assert r.returncode == 0 and "sim-slavefifo: PASS" in r.stdout


def test_generate_pin_regs(tmp_path):
    """pin_regs adds the pad copies (attributes for synthesis) and one buffer per pad; the default text is unchanged."""
    a, b, c = tmp_path / "a.v", tmp_path / "b.v", tmp_path / "c.v"
    G.generate(str(a), variants=[(12, 12, 5, 5)])
    G.generate(str(b), variants=[(12, 12, 5, 5)], pin_regs=False)
    G.generate(str(c), variants=[(12, 12, 5, 5)], pin_regs=True)
    assert a.read_text() == b.read_text() and "pin_" not in a.read_text()
    text = c.read_text()
    for n in ("pin_sloe", "pin_slrd", "pin_slwr", "pin_pktend", "pin_fifoadr", "pin_d_o", "pin_t"):
        assert f"reg {n} " in text or f"] {n} " in text, n
    assert text.count('(* IOB = "TRUE" *)') >= 7 and text.count("dont_touch") >= 7
    assert all(f"buf{k} " in text for k in range(32))


@pytest.mark.skipif(not (shutil.which("iverilog") and shutil.which("vvp")), reason="Icarus not installed")
def test_icarus_bench_pin_regs(tmp_path):
    import sys
    env = dict(os.environ, SIM_DIR=str(tmp_path / "sim"), PYTHON=sys.executable, PIN_REGS="1")
    r = subprocess.run(["sh", os.path.join(PKG, "bench", "sim-slavefifo.sh")], env=env,
                       capture_output=True, text=True, timeout=3600)
    print(r.stdout[-4000:])
    assert r.returncode == 0 and "sim-slavefifo: PASS" in r.stdout
    assert "pin_t" in (tmp_path / "sim" / "fx3_slave_fifo32.v").read_text()
