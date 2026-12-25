"""SlotCounters (amaranth_dsp.slotcount): per-slot event counters, read through the write-back stream."""
import random

from amaranth import *
from amaranth.sim import Simulator

from amaranth_dsp.slotcount import SlotCounters


def run(dut, events, clocks, rst=()):
    """events: {clock: [(kind, ("vec", mask) | ("tag", slot))]}; rst: clocks with the domain reset asserted
    (dut wrapped in a ResetInserter). Returns the last write-back counts per slot: {slot: {kind: count}}."""
    rs = Signal()
    top = ResetInserter(rs)(dut) if rst else dut
    sim = Simulator(top)
    sim.add_clock(1e-8)
    last = {}

    async def bench(ctx):
        for t in range(clocks):
            for k in dut.kinds:
                ctx.set(dut.ev[k], 0); ctx.set(dut.t_ev[k], 0)
            for k, (form, a) in events.get(t, []):
                if form == "vec":
                    ctx.set(dut.ev[k], ctx.get(dut.ev[k]) | a)
                else:
                    ctx.set(dut.t_slot, a); ctx.set(dut.t_ev[k], 1)
            if rst:
                ctx.set(rs, t in rst)
            last[ctx.get(dut.wb_slot)] = {k: ctx.get(dut.wb_count[k]) for k in dut.kinds}
            await ctx.tick()

    sim.add_testbench(bench)
    sim.run()
    return last


def test_vector_and_tagged_events_counted_per_slot_and_kind():
    n = 7
    dut = SlotCounters(n)
    rng = random.Random(3)
    want = {s: {"acq": 0, "good": 0} for s in range(n)}
    events, busy = {}, {}
    for t in range(20, 2000):
        for s in range(n):
            for k in ("acq", "good"):
                # at most one event per slot and kind within n clocks (the block's stated rule)
                if t - busy.get((s, k), -100) > n and rng.random() < 0.02:
                    busy[(s, k)] = t
                    form = rng.choice(["vec", "tag"])
                    if form == "tag" and any(f == "tag" for _, (f, _) in events.get(t, [])):
                        form = "vec"                     # one tagged slot per clock (t_slot is shared)
                    events.setdefault(t, []).append((k, ("vec", 1 << s) if form == "vec" else ("tag", s)))
                    want[s][k] += 1
    got = run(dut, events, 2000 + 3 * n)
    assert got == want


def test_many_slots_in_one_clock():
    n = 5
    dut = SlotCounters(n)
    events = {10: [("acq", ("vec", 0b11111))], 11: [("good", ("vec", 0b10101))], 40: [("acq", ("vec", 0b00110))]}
    got = run(dut, events, 60)
    assert got == {0: {"acq": 1, "good": 1}, 1: {"acq": 2, "good": 0}, 2: {"acq": 2, "good": 1},
                   3: {"acq": 1, "good": 0}, 4: {"acq": 1, "good": 1}}


def test_tagged_and_vector_event_for_one_slot_in_one_clock_count_once():
    dut = SlotCounters(4)
    got = run(dut, {10: [("acq", ("vec", 0b0100)), ("acq", ("tag", 2))]}, 30)
    assert got[2]["acq"] == 1


def test_counts_wrap_at_width():
    n, w = 3, 4
    dut = SlotCounters(n, kinds=("hit",), width=w)
    events = {20 + 10 * j: [("hit", ("vec", 0b001))] for j in range(19)}
    got = run(dut, events, 20 + 10 * 19 + 10)
    assert got[0]["hit"] == 19 % (1 << w) and got[1]["hit"] == 0


def test_any_kind_names():
    dut = SlotCounters(3, kinds=("sync", "crc_ok", "abort"), width=8)
    assert dut.sync is dut.ev["sync"] and dut.t_abort is dut.t_ev["abort"]
    got = run(dut, {5: [("sync", ("vec", 0b010)), ("abort", ("tag", 2))], 9: [("crc_ok", ("tag", 1))]}, 20)
    assert got[1] == {"sync": 1, "crc_ok": 1, "abort": 0} and got[2] == {"sync": 0, "crc_ok": 0, "abort": 1}


def test_reset_neither_clears_nor_adds():
    """The RAM, toggles and scanner are reset-less: a domain reset (here a ResetInserter) in the middle of a run,
    long or short, with events around it, leaves exactly the counts of the events."""
    n = 6
    dut = SlotCounters(n)
    events = {10: [("acq", ("vec", 0b111111))], 30: [("good", ("vec", 0b101010))],
              52: [("acq", ("vec", 0b000011))], 70: [("acq", ("tag", 4))]}
    rst = set(range(45, 58)) | {61}
    got = run(dut, events, 100, rst=rst)
    assert got == {0: {"acq": 2, "good": 0}, 1: {"acq": 2, "good": 1}, 2: {"acq": 1, "good": 0},
                   3: {"acq": 1, "good": 1}, 4: {"acq": 2, "good": 0}, 5: {"acq": 1, "good": 1}}


def test_write_back_stream_visits_every_slot_in_turn():
    n = 5
    dut = SlotCounters(n)
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    seen = []

    async def bench(ctx):
        for _ in range(3 * n):
            seen.append(ctx.get(dut.wb_slot))
            await ctx.tick()

    sim.add_testbench(bench)
    sim.run()
    k = seen.index(0, 1)
    assert seen[k:k + 2 * n] == list(range(n)) * 2
