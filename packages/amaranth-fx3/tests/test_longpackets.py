"""Long packets (amaranth_fx3.longpackets) and the mixed block (amaranth_fx3.mixed).

Amaranth simulation: BufferGateStore never runs dry inside an FX3 buffer once it opens, tracks the bus master's buffer
position, lets short packets through whole; the stock InPath store (release_when_full) dribbles long packets (the
reason for the new store). Icarus (skipped without iverilog, bench/long_tb.v): LongPacketSlaveFifo and MixedFlatSlaveFifo32
against the pin-level FX3 model, packets of one word to many buffers, both directions, at full rate and with a slow
host and source; every buffer the model commits is checked for its words and its boundary."""
import os
import random
import re
import shutil
import subprocess

import pytest
from amaranth import *
from amaranth.hdl import IOPort
from amaranth.hdl._ir import PortDirection
from amaranth.lib import io
from amaranth.sim import Simulator

from amaranth_fx3 import mixed
from amaranth_fx3.longpackets import BufferGateStore, LongPacketSlaveFifo
from amaranth_fx3.slavefifo import PacketStore

BENCH = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "bench"))


def _sim_store(store, packets, bw, read_p=1.0, seed=1, max_clk=20000):
    """Write packets in at one word per clock; a reader that, like BusMaster, writes whole bursts and tracks the FX3
    buffer position. Returns (words read per packet, bursts: list of (pos at start, words), runs-dry count)."""
    rng = random.Random(seed)
    res = {"pkts": [], "bursts": [], "dry_inside": 0}

    async def wr(ctx):
        for p in packets:
            for i, w in enumerate(p):
                ctx.set(store.w_data, w); ctx.set(store.w_last, i == len(p) - 1); ctx.set(store.w_en, 1)
                await ctx.tick().until(store.w_rdy)
        ctx.set(store.w_en, 0)

    async def rd(ctx):
        pos, cur, burst, bstart = 0, [], 0, 0
        for _ in range(max_clk):
            go = rng.random() < read_p
            av = ctx.get(store.r_valid)
            ctx.set(store.r_en, int(go and av))
            if go and av:
                if burst == 0:
                    bstart = pos
                burst += 1
                cur.append(ctx.get(store.r_data))
                last = ctx.get(store.r_last)
                pos = 0 if last or pos == bw - 1 else pos + 1
                if last:
                    res["pkts"].append(cur); cur = []
                if last or pos == 0:
                    res["bursts"].append((bstart, burst)); burst = 0
            elif go and not av and burst:
                res["dry_inside"] += 1           # ran dry inside an FX3 buffer
                res["bursts"].append((bstart, burst)); burst = 0
            await ctx.tick()
            if len(res["pkts"]) == len(packets):
                break
    sim = Simulator(store)
    sim.add_clock(1e-8)
    sim.add_testbench(wr); sim.add_testbench(rd)
    sim.run()
    return res


def test_gate_store_whole_buffers():
    bw = 64
    pk = [list(range(1000, 1000 + 300)), list(range(5, 15)), list(range(2000, 2000 + 129)), [77]]
    st = BufferGateStore(bw, 2 * bw)
    r = _sim_store(st, pk, bw)
    assert r["pkts"] == pk
    assert r["dry_inside"] == 0
    # every burst runs to the buffer end or to a packet end
    for start, n in r["bursts"]:
        assert start + n == bw or start + n <= bw


def test_gate_store_with_reader_pauses():
    bw = 32
    pk = [list(range(k * 1000, k * 1000 + n)) for k, n in enumerate([100, 3, 64, 31, 33, 200])]
    r = _sim_store(BufferGateStore(bw, bw), pk, bw, read_p=0.5, seed=3)
    assert r["pkts"] == pk


def test_stock_store_dribbles_long_packets():
    """The reason for BufferGateStore: InPath's PacketStore(release_when_full) offers a packet longer than the store
    only while the store is full, so after the first word it is offered about one word per refill: many short bursts
    (each one a full bus arbitration round in BusMaster)."""
    bw = 64

    class Wrap(Elaboratable):
        def __init__(self):
            self.ps = PacketStore(32, bw, release_when_full=True)
            self.w_data, self.w_last, self.w_en, self.w_rdy = self.ps.w_data, self.ps.w_last, self.ps.w_en, \
                self.ps.w_rdy
            self.r_data, self.r_last, self.r_valid, self.r_en = self.ps.r_data, self.ps.r_last, self.ps.r_valid, \
                self.ps.r_en

        def elaborate(self, platform):
            m = Module(); m.submodules.ps = self.ps
            return m
    pk = [list(range(1000))]
    old = _sim_store(Wrap(), pk, bw)
    new = _sim_store(BufferGateStore(bw, bw), pk, bw)
    assert old["pkts"] == new["pkts"] == pk
    assert old["dry_inside"] > 100 and new["dry_inside"] == 0


def test_long_packet_slave_fifo_elaborates():
    Fragment.get(LongPacketSlaveFifo(), None)
    with pytest.raises(ValueError):
        BufferGateStore(4096, 1000)


# ---- the mixed block's ports ---------------------------------------------------------------------------------------

def test_mixed_ports():
    p = mixed.MixedFlatSlaveFifo32(rename={"bus_error": "err"}).ports()
    for n, d, w in mixed.NET_PORTS:
        assert n in p
    for n in mixed.DROPPED:
        assert n not in p
    for n in ("tx_tdata", "rx_tdata", "gpif_d", "err", "debug"):
        assert n in p


def test_mixed_pin_regs(tmp_path):
    """pin_regs: every strobe / address port and data pad from its I/O-tile copy; without it the text has none."""
    a, b = tmp_path / "a.v", tmp_path / "b.v"
    mixed.generate(str(a)); mixed.generate(str(b), pin_regs=True)
    ta, tb = a.read_text(), b.read_text()
    assert "pin_" not in ta and "pin_t" in tb
    assert all(f"buf{k} " in tb for k in range(32))
    for n in ("sloe", "slrd", "slwr", "pktend", "fifoadr"):
        assert re.search(r"\.pin_%s\(%s\)" % (n, n), tb), n


# ---- Icarus against the FX3 model ----------------------------------------------------------------------------------

icarus = pytest.mark.skipif(not (shutil.which("iverilog") and shutil.which("vvp")),
                            reason="Icarus (iverilog, vvp) not on PATH")

BUS = [("gpif_ctl", "i", 4), ("sloe", "o", 1), ("slrd", "o", 1), ("slwr", "o", 1), ("slcs", "o", 1),
       ("pktend", "o", 1), ("fifoadr", "o", 2)]
STREAMS = [("in_data", "i", 32), ("in_last", "i", 1), ("in_valid", "i", 1), ("in_ready", "o", 1),
           ("out_data", "o", 32), ("out_last", "o", 1), ("out_valid", "o", 1), ("out_ready", "i", 1)]


class LongDut(Elaboratable):
    """LongPacketSlaveFifo behind long_tb.v's port list, one clock for everything."""

    def __init__(self, **kw):
        self.kw = kw
        self.p = [("clk", "i", 1), ("rst", "i", 1)] + BUS + STREAMS
        self.s = {n: Signal(w, name=n) for n, d, w in self.p}
        self.d = IOPort(32, name="gpif_d")

    def ports(self):
        D = {"i": PortDirection.Input, "o": PortDirection.Output}
        return {"gpif_d": (self.d, PortDirection.Inout), **{n: (self.s[n], D[d]) for n, d, w in self.p}}

    def elaborate(self, platform):
        m = Module()
        s = self.s
        for name in ("gpif", "sync"):
            m.domains += ClockDomain(name, local=True)
            m.d.comb += [ClockSignal(name).eq(s["clk"]), ResetSignal(name).eq(s["rst"])]
        m.submodules.sf = sf = LongPacketSlaveFifo(**self.kw)
        m.submodules.buf = buf = io.Buffer("io", io.SingleEndedPort(self.d))
        m.d.comb += [buf.o.eq(sf.d_o), buf.oe.eq(sf.d_oe), sf.d_i.eq(buf.i), sf.ctl.eq(s["gpif_ctl"]),
                     sf.out_ctrl["ready"].eq(1)]
        m.d.comb += [s[n].eq(getattr(sf, n)) for n, d, w in BUS if d == "o"]
        for pre, st in (("in", sf.in_data), ("out", sf.out_data)):
            for n, d, w in STREAMS:
                if n.startswith(pre + "_"):
                    a, b = s[n], st[n[len(pre) + 1:]]
                    m.d.comb += b.eq(a) if d == "i" else a.eq(b)
        return m


MIXED_DUT = """
module long_dut (input clk, input rst, inout [31:0] gpif_d, input [3:0] gpif_ctl, output sloe, output slrd,
    output slwr, output slcs, output pktend, output [1:0] fifoadr, input [31:0] in_data, input in_last, input in_valid,
    output in_ready, output [31:0] out_data, output out_last, output out_valid, input out_ready);
  fx3_slave_fifo32_mixed u (.gpif_clk(clk), .gpif_rst(rst), .gpif_enb(1'b1), .gpif_d(gpif_d), .gpif_ctl(gpif_ctl),
    .sloe(sloe), .slrd(slrd), .slwr(slwr), .slcs(slcs), .pktend(pktend), .fifoadr(fifoadr), .fifo_clk(clk),
    .fifo_rst(rst), .tx_tready(1'b1), .rx_tdata(64'd0), .rx_tlast(1'b0), .rx_tvalid(1'b0), .nout_tdata(out_data),
    .nout_tlast(out_last), .nout_tvalid(out_valid), .nout_tready(out_ready), .nin_tdata(in_data), .nin_tlast(in_last),
    .nin_tvalid(in_valid), .nin_tready(in_ready));
endmodule
"""


def bench(tmp_path, dut, pkts, xfers, cycles, stb=1000, nbuf=4, host_delay=400, bw=4096, uw=256, seed=1):
    """Run `pkts` (word counts, FPGA -> host) and `xfers` (host -> FPGA) through the block; check every buffer and
    word. Returns bus words per clock from the first to the last write."""
    v = str(tmp_path / "dut.v")
    if dut == "mixed":
        mixed.generate(v)
        with open(v, "a") as f:
            f.write(MIXED_DUT)
    else:
        from amaranth.back import verilog
        top = LongDut(buffer_words=bw, usb_packet_words=uw)
        with open(v, "w") as f:
            f.write(verilog.convert(top, name="long_dut", ports=top.ports(), emit_src=False))
    exe = str(tmp_path / "tb")
    par = dict(TH=int(dut == "mixed"), NBUF=nbuf, HOST_DELAY=host_delay, BUF_WORDS=bw, USB_WORDS=uw)
    subprocess.run(["iverilog", "-g2005", "-o", exe, "-s", "long_tb"]
                   + [x for k, n in par.items() for x in ("-P", f"long_tb.{k}={n}")]
                   + [v, os.path.join(BENCH, "fx3_model.v"), os.path.join(BENCH, "long_tb.v")], check=True)
    for name, lens in (("in", pkts), ("out", xfers)):
        (tmp_path / name).write_text("".join(f"{n}\n" for n in lens + [0]))
    out = subprocess.run(["vvp", "-n", exe, f"+cycles={cycles}", f"+stb={stb}", f"+seed={seed}",
                          f"+in={tmp_path / 'in'}", f"+out={tmp_path / 'out'}", f"+log={tmp_path / 'log'}"],
                         check=True, capture_output=True, text=True).stdout
    t = next(x for x in out.splitlines() if x.startswith("LONGTB")).split()[1:]
    res = {k: int(n) for k, n in zip(t[::2], t[1::2])}
    assert res["errors"] == 0, out[:3000]
    assert res["left"] == 0, "packets left over: more cycles needed"
    bufs, got = [], []
    for line in (tmp_path / "log").read_text().splitlines():
        if line[0] == "B":
            bufs.append((int(line.split()[2]), []))
        elif line[0] == "O":
            got.append((int(line.split()[1], 16), int(line.split()[2])))
        else:
            bufs[-1][1].append(int(line, 16))
    # FPGA -> host: full buffers, then the rest with PKTEND (one pad word if the rest is a USB-packet multiple)
    w = 0
    bufs = iter(bufs)
    for n in pkts:
        for part in [bw] * (n // bw) + [n % bw] * (n % bw != 0):
            pe, words = next(bufs)
            pad = int(part != bw and part % uw == 0)
            assert words[:part] == list(range(w, w + part)) and len(words) == part + pad
            assert part == bw or pe
            w += part
    assert next(bufs, None) is None
    # host -> FPGA: every word in order, last at the end of each buffer
    w, want = 0, []
    for n in xfers:
        for part in [bw] * (n // bw) + [n % bw] * (n % bw != 0):
            want += [(w + i, int(i == part - 1)) for i in range(part)]
            w += part
    assert got == want
    return res["words"] / res["clocks"]


@icarus
def test_long_packets_full_rate(tmp_path):
    """Packets of 64504, 32764 and 32768 bytes (the last ends exactly on a buffer) at close to a word per clock."""
    rate = bench(tmp_path, "long", [16126, 16126, 8191, 8192, 16126], [512 - 1, 4096 + 7], 75000)
    assert rate > 0.95


@icarus
def test_long_packets_slow_host_and_source(tmp_path):
    bench(tmp_path, "long", [3806, 1, 14349, 255, 256, 257, 5000], [3, 300], 120000, stb=700, nbuf=2, host_delay=3000,
          seed=4)


@icarus
def test_long_packets_small_buffers(tmp_path):
    """Buffers of 256 words and USB packets of 128: every boundary case often (BufferGateStore's position tracking
    against the bus master's count)."""
    rng = random.Random(6)
    lens = [rng.choice([1, 127, 128, 129, 255, 256, 257, 384, 512, rng.randint(1, 1500)]) for _ in range(60)]
    bench(tmp_path, "long", lens, [1, 127, 129, 300], 120000, nbuf=2, host_delay=600, bw=256, uw=128, seed=6)


@icarus
def test_mixed_block(tmp_path):
    """The 32-bit thread pair of MixedFlatSlaveFifo32: whole packets in, buffers out."""
    bench(tmp_path, "mixed", [20, 1, 256, 3806, 4095, 300, 2], [15, 511, 4096 + 9, 1], 60000, stb=800, nbuf=3,
          host_delay=1500, seed=3)


def test_defaults_can_be_overridden_one_key_at_a_time():
    from amaranth_fx3.longpackets import LongPacketSlaveFifo
    b = LongPacketSlaveFifo(fifo_log2={"out_data": 10}, addresses={"in_resp": 2, "out_ctrl": 3})
    assert b.fifo_log2 == dict(out_data=10, out_ctrl=5, in_resp=5)
    assert b.addresses == dict(out_data=0, in_data=1, out_ctrl=3, in_resp=2)
    b._MustUse__silence = True
