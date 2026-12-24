"""amaranth_dsp.fold / foldsim: the folding helpers on a toy receiver.

The toy: a one-channel block that accumulates i and emits an event (with the sum) whenever the sum's top bits
change. `ToyRx` is the one-channel version (it latches on its strobe), `ToyFold` the folded one (BinState holds the
per-bin accumulator, read at stage 0 and written at stage 1; TagDecoder makes per-slot strobes). foldsim runs N ToyRx
and one ToyFold on the same bus and compares the event streams per bin.
"""
import numpy as np
import pytest
from amaranth import *
from amaranth.sim import Simulator

from amaranth_dsp.fold import BinState, TagDecoder, check_schedule
from amaranth_dsp.foldsim import BankBus, run_bank, sample_index, compare_events


class ToyRx(Elaboratable):
    def __init__(self):
        self.i_in = Signal(signed(16)); self.stb_in = Signal()
        self.ev = Signal(); self.val = Signal(20)

    def elaborate(self, platform):
        m = Module()
        acc = Signal(20)
        m.d.sync += self.ev.eq(0)
        with m.If(self.stb_in):
            nxt = (acc + self.i_in)[:20]
            m.d.sync += acc.eq(nxt)
            with m.If(nxt[12:] != acc[12:]):
                m.d.sync += [self.ev.eq(1), self.val.eq(nxt)]
        return m


class ToyFold(Elaboratable):
    def __init__(self, m):
        self.m = m
        self.i_in = Signal(signed(16)); self.stb_in = Signal(); self.bin_in = Signal(range(m))
        self.tag = Signal(range(m)); self.ev = Signal(); self.val = Signal(20)

    def elaborate(self, platform):
        m = Module()
        m.submodules.st = st = BinState({"acc": 20}, self.m)
        check_schedule(0, 1, self.m)
        v1 = Signal(); b1 = Signal(range(self.m)); i1 = Signal(signed(16))
        m.d.comb += st.rd_bin.eq(self.bin_in)                # read in the input clock, state valid next clock
        m.d.sync += [v1.eq(self.stb_in), b1.eq(self.bin_in), i1.eq(self.i_in)]
        nxt = Signal(20)
        m.d.comb += [nxt.eq(st.rd.acc + i1), st.wr_bin.eq(b1), st.wr.acc.eq(nxt), st.wr_en.eq(v1)]
        m.d.sync += [self.tag.eq(b1), self.ev.eq(v1 & (nxt[12:] != st.rd.acc[12:])), self.val.eq(nxt)]
        return m


@pytest.mark.parametrize("m", [3, 12])
def test_toy_fold_equals_one_receiver_per_bin(m):
    rng = np.random.default_rng(m)
    frames = (rng.integers(-3000, 3000, (200, m)) + 0j)
    bus = BankBus(m)
    top = Module()
    fold = ToyFold(m)
    top.submodules.fold = fold
    m_dec = TagDecoder(list(range(m)), ["ev"], {"val": 20})
    top.submodules.dec = m_dec
    refs = [ToyRx() for _ in range(m)]
    for b, r in enumerate(refs):
        top.submodules[f"r{b}"] = r
        top.d.comb += [r.i_in.eq(bus.i), r.stb_in.eq(bus.sel[b])]
    top.d.comb += [fold.i_in.eq(bus.i), fold.stb_in.eq(bus.stb), fold.bin_in.eq(bus.bin),
                   m_dec.tag["main"].eq(fold.tag), m_dec.ins[("main", "ev")].eq(fold.ev),
                   m_dec.payload_in.val.eq(fold.val)]
    ref_ev = {b: [] for b in range(m)}; fold_ev = {b: [] for b in range(m)}

    async def watch(ctx, clock):
        sigs = [r.ev for r in refs] + [r.val for r in refs] + m_dec.strobe["ev"] + [m_dec.payload.val]
        async for vals in ctx.tick().sample(*sigs):
            vals = vals[2:]
            for b in range(m):
                if vals[b]:
                    ref_ev[b].append((sample_index(clock(), b, m), "ev", vals[m + b]))
                if vals[2 * m + b]:
                    fold_ev[b].append((sample_index(clock(), b, m), "ev", vals[-1]))

    run_bank(top, bus, frames, [watch], tail_frames=3)
    assert sum(map(len, ref_ev.values())) > 20
    off = compare_events(ref_ev, fold_ev)
    assert len(off) == 1


def test_schedule_rule():
    assert check_schedule(12, 14, 30) == 2
    with pytest.raises(AssertionError):
        check_schedule(0, 12, 12)


def test_tag_decoder_lanes_or_and_payload():
    dec = TagDecoder([4, 7], {"a": ["x"], "b": ["x", "y"]}, {"p": 8}, registered=False)
    out = []

    async def bench(ctx):
        for ta, xa, tb, xb, yb in [(4, 1, 7, 1, 0), (7, 1, 4, 0, 1), (5, 1, 5, 1, 1), (4, 0, 7, 0, 0)]:
            ctx.set(dec.tag["a"], ta); ctx.set(dec.ins[("a", "x")], xa)
            ctx.set(dec.tag["b"], tb); ctx.set(dec.ins[("b", "x")], xb); ctx.set(dec.ins[("b", "y")], yb)
            out.append(([ctx.get(s) for s in dec.strobe["x"]], [ctx.get(s) for s in dec.strobe["y"]],
                        [ctx.get(s) for s in dec.lane_strobe[("b", "x")]]))
            await ctx.delay(1e-8)

    sim = Simulator(dec); sim.add_testbench(bench); sim.run()
    assert out == [([1, 1], [0, 0], [0, 1]), ([0, 1], [1, 0], [0, 0]), ([0, 0], [0, 0], [0, 0]),
                   ([0, 0], [0, 0], [0, 0])]


def test_bin_state_init_and_layout():
    st = BinState({"a": 3, "b": signed(5)}, 4, init={"a": 5, "b": -2})
    got = []

    async def bench(ctx):
        for k in range(4):
            ctx.set(st.rd_bin, k); await ctx.tick()
            got.append((ctx.get(st.rd.a), ctx.get(st.rd.b)))

    sim = Simulator(st); sim.add_clock(1e-8); sim.add_testbench(bench); sim.run()
    assert got == [(5, -2)] * 4


def test_slot_state_against_registers_behind_reset_inserters():
    """SlotState(5 slots, two lanes, three read ports) against a model of one register set per slot, each behind a
    ResetInserter on its clear bit: random lane writes, random clears (with writes in the same clock), every port at a
    random slot number (out-of-range ones included) checked combinationally in every clock."""
    from amaranth_dsp.fold import SlotState
    rng = np.random.default_rng(4)
    layout = {"a": 6, "b": 4, "c": 9}
    init = {"a": 5, "b": 0, "c": 0x101}
    st = SlotState(layout, 5, {"all": None, "ab": ("a", "b"), "c": ("c",)}, init=init,
                   lanes={"x": ("a", "b"), "y": ("c",)})
    regs = [dict(init) for _ in range(5)]
    bad = []

    async def bench(ctx):
        for clk in range(3000):
            s = int(rng.integers(5)); en = int(rng.integers(4))
            vals = {k: int(rng.integers(1 << w)) for k, w in layout.items()}
            clr = sum(1 << k for k in range(5) if rng.random() < 0.03)
            ctx.set(st.wr_slot, s); ctx.set(st.wr_en, en if rng.random() < 0.6 else 0); ctx.set(st.clear, clr)
            for k, v in vals.items():
                ctx.set(getattr(st.wr, k), v)
            for p, fs in st.reads.items():
                sl = int(rng.integers(7))
                ctx.set(st.rd_slot[p], sl)
                for f in layout:
                    want = (regs[sl][f] if f in fs else 0) if sl < 5 else 0
                    got = ctx.get(getattr(st.rd[p], f))
                    if got != want and len(bad) < 5:
                        bad.append((clk, p, sl, f, got, want))
            we = ctx.get(st.wr_en)
            if we and not (clr >> s) & 1:
                if we & 1: regs[s]["a"], regs[s]["b"] = vals["a"], vals["b"]
                if we & 2: regs[s]["c"] = vals["c"]
            for k in range(5):
                if (clr >> k) & 1:
                    regs[k] = dict(init)
            await ctx.tick()

    sim = Simulator(st); sim.add_clock(1e-6); sim.add_testbench(bench); sim.run()
    assert not bad, bad
