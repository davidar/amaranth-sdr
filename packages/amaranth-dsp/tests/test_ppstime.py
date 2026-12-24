"""PpsTime against PpsModel clock by clock (arm at the PPS edge, seconds wrap, frequency measurement with an offset,
holdover / flywheel / reacquisition, glitches, random scenarios), label_from against the gateware in holdover, and
StampAnchor beside a downstream stamp counter (stamp -> sample counter across the stamp's wrap and a re-anchor).
Small periods: the rules scale with P."""
import random

import pytest
from amaranth import Elaboratable, Module, ClockDomain, ClockSignal, ResetSignal, Signal
from amaranth.sim import Simulator

from amaranth_dsp import ppstime as PT


def run_pps(n, pps_at, stb_p=0.7, nominal=1000, win_log2=3, arms=(), time0=0, seed=1, check=True):
    """Drive PpsTime for n clocks. pps_at: clocks where pps rises (held high 5 clocks); arms: {clock: sec}. Each
    clock's sample (stb) label is compared with PpsModel's; returns (model, dut snapshot dict, labels list)."""
    dut = PT.PpsTime(nominal=nominal, sync_stages=0, win_log2=win_log2)
    sim = Simulator(dut); sim.add_clock(1e-8)
    rng = random.Random(seed)
    model = PT.PpsModel(nominal, win_log2)
    pps_set = set(pps_at); arms = dict(arms)
    out = {}; labels = []

    async def bench(ctx):
        t = time0; high_until = -1; prev = 0
        for k in range(n):
            stb = rng.random() < stb_p
            if k in pps_set: high_until = k + 5
            p = int(k < high_until)
            ctx.set(dut.pps, p); ctx.set(dut.stb, stb); ctx.set(dut.time, t)
            ctx.set(dut.arm, k in arms); ctx.set(dut.arm_sec, arms.get(k, 0))
            # the model: an edge at this clock = sample index t (the first sample at/after it)
            s = t - time0
            if p and not prev: model.edge(s)
            prev = p
            if check and stb:
                got = (ctx.get(dut.utc_sec), ctx.get(dut.utc_ticks))
                exp = model.label(s)
                assert got == exp, "clock %d sample %d: dut %r model %r" % (k, s, got, exp)
                labels.append((s, got))
            if k in arms: model.arm(arms[k])
            await ctx.tick()
            if stb: t += 1
        for nm in ("present", "holdover", "utc_set", "armed", "measured", "period", "edge_sec", "edge_time", "edges",
                   "glitches", "fly", "reacq"):
            out[nm] = ctx.get(getattr(dut, nm))
        out["time"] = t
    sim.add_testbench(bench)
    sim.run()
    return model, out, labels


def check_state(model, out, time0=0):
    assert out["present"] == model.present and out["holdover"] == model.hold and out["utc_set"] == model.set
    assert out["armed"] == (model.armed is not None) and out["measured"] == model.measured
    assert out["period"] == model.P and out["edge_sec"] == model.edge_sec and out["edges"] == model.edges & 0xFFFF
    assert out["glitches"] == model.glitches & 0xFF and out["fly"] == model.fly
    assert out["reacq"] == model.reacq & 0xFFFFFFFF
    if model.edges: assert out["edge_time"] == model.edge_s + time0


def test_arm_at_next_pps():
    # PPS every 1400 clocks (~980 samples at 70 % strobe); arm mid-second -> the next edge is labelled exactly that
    edges = [100 + 1430 * k for k in range(6)]
    model, out, labels = run_pps(8000, edges, arms={2000: 1_766_620_800})
    check_state(model, out)
    assert out["utc_set"] and not out["armed"] and out["edge_sec"] == 1_766_620_800 + 3   # armed edge 2 (clock 2900)
    # the sample at the armed edge is tick 0 of the armed second; the one before it belongs to the old count
    i = next(j for j, (_s, (sec, _t)) in enumerate(labels) if sec == 1_766_620_800)
    assert labels[i][1][1] == 0 and labels[i - 1][1][0] != 1_766_620_800


def test_arm_in_the_edge_clock_waits_for_the_next_edge():
    edges = [100 + 1430 * k for k in range(4)]
    model, out, _l = run_pps(5000, edges, arms={edges[1]: 500})
    check_state(model, out)
    assert out["edge_sec"] == 500 + 1           # took effect at edge 2, not edge 1


def test_seconds_wrap_and_counter_wrap():
    edges = [100 + 1430 * k for k in range(5)]
    model, out, labels = run_pps(7000, edges, arms={50: 0xFFFFFFFF}, time0=(1 << 32) - 1500)
    check_state(model, out, time0=(1 << 32) - 1500)
    secs = [sec for _s, (sec, _t) in labels]
    assert 0xFFFFFFFF in secs and 0 in secs and 3 in secs            # seconds wrap at 2^32 like the register
    assert out["edge_time"] > 1 << 32                               # the edge stamp crossed the low word's wrap


@pytest.mark.parametrize("delta", [0, +3, -3, +10, -10])
def test_ppm_measurement_offsets(delta):
    # every clock carries a sample, the true second is nominal + delta samples: P measures it exactly
    nominal = 1000
    edges = [50 + (nominal + delta) * k for k in range(5)]
    model, out, _l = run_pps(5 * (nominal + delta) + 300, edges, stb_p=1.0, nominal=nominal)
    check_state(model, out)
    assert out["measured"] and out["period"] == nominal + delta
    ppm = (out["period"] / nominal - 1) * 1e6
    assert ppm == pytest.approx(delta * 1000.0)


def test_holdover_flywheel_and_reacquisition():
    # 4 good seconds, PPS gone for 3, back 2 samples late against the flywheel; then one edge early by 5
    P = 1000
    edges = [50 + P * k for k in range(4)] + [50 + P * 7 + 2, 50 + P * 8 + 2, 50 + P * 9 - 3 + 2]
    model, out, labels = run_pps(P * 10 + 50, edges, stb_p=1.0, nominal=P)   # ends before the next flywheel second
    check_state(model, out)
    assert out["fly"] == 3 and out["reacq"] == 2 and out["present"] and not out["holdover"]
    secs = [sec for _s, (sec, _t) in labels]
    assert max(secs) == 9                       # seconds kept counting through the gap: none lost, none doubled
    # mid-gap the flywheel labels exactly as label_from() says
    s = 50 + P * 5 + 400
    assert labels[s][1] == PT.label_from(50 + 3 * P, 3, P, s)


def test_glitch_rejected_while_present():
    P = 1000
    edges = [50 + P * k for k in range(4)] + [50 + 2 * P + 300]          # a spurious edge mid-second
    model, out, _l = run_pps(P * 4 + 200, sorted(edges), stb_p=1.0, nominal=P)
    check_state(model, out)
    assert out["glitches"] == 1 and out["edges"] == 4 and out["period"] == P


def test_holdover_from_cold_without_pps():
    model, out, _l = run_pps(3500, [], stb_p=1.0, nominal=1000)
    check_state(model, out)
    assert out["holdover"] and not out["present"] and out["fly"] == 3 and not out["utc_set"]


def test_random_scenarios_match_the_model():
    rng = random.Random(7)
    for seed in range(3):
        P = 800; edges = []; c = 60
        for k in range(8):
            c += int(P / 0.6) + rng.randint(-20, 20)
            if rng.random() > 0.2: edges.append(c)
            if rng.random() < 0.15: edges.append(c + rng.randint(100, 700))
        model, out, _l = run_pps(c + 3000, sorted(set(edges)), stb_p=0.6, nominal=P, seed=seed,
                                 arms={rng.randint(0, c): rng.randint(0, 1 << 32)})
        check_state(model, out)


# ---- StampAnchor + a downstream stamp counter ---------------------------------------------------------------------
class AnchorTop(Elaboratable):
    """StampAnchor beside a typical downstream block's stamp counter: stb registered once, now += 1 per registered
    strobe, the block held in reset while ~run."""

    def __init__(self):
        self.a = PT.StampAnchor(); self.run = Signal(); self.stb = Signal(); self.time = Signal(64)
        self.now = Signal(24); self.sof = Signal(); self.sof_now = Signal(24)

    def elaborate(self, platform):
        m = Module()
        m.domains.sync = ClockDomain("sync"); m.domains.phy = ClockDomain("phy", async_reset=False)
        m.submodules.a = self.a
        m.d.comb += [self.a.run.eq(self.run), self.a.stb.eq(self.stb), self.a.time.eq(self.time),
                     ClockSignal("phy").eq(ClockSignal("sync")), ResetSignal("phy").eq(~self.run)]
        s_r = Signal()
        m.d.phy += s_r.eq(self.stb)
        with m.If(s_r):
            m.d.phy += self.now.eq(self.now + 1)
        return m


def test_anchor_maps_the_stamp_counter_to_the_sample_counter():
    top = AnchorTop(); sim = Simulator(top); sim.add_clock(1e-8, domain="sync")
    rng = random.Random(3); seen = []
    t0 = (1 << 24) * 5 - 700                       # the counter's low 24 bits wrap during the run

    async def bench(ctx):
        t = t0
        for k in range(4000):
            run = 1 if (100 <= k < 2500 or k >= 2600) else 0
            stb = rng.random() < 0.5
            ctx.set(top.run, run); ctx.set(top.stb, stb); ctx.set(top.time, t)
            await ctx.tick()
            if stb: t += 1
            # a stamp taken now carries the current `now`
            if run and ctx.get(top.a.seen) and rng.random() < 0.05:
                seen.append((ctx.get(top.now), ctx.get(top.a.anchor), ctx.get(top.a.count), t, stb))
    sim.add_testbench(bench)
    sim.run()
    assert len(seen) > 20
    for now, anchor, count, t_next, stb in seen:
        # sample counter of the newest sample counted by now = anchor + now - 1; the block counts a sample one clock
        # after it arrives, so that is the sample before the one just presented when stb was set
        newest = (anchor + now - 1) & 0xFFFFFF
        exp = ((t_next - 1 - (1 if stb else 0)) & 0xFFFFFF)
        assert newest == exp, (now, anchor, t_next, stb)
    assert {c for *_x, c, _t, _s in seen} == {1, 2}                   # re-anchored at the second run start


def test_label_from_matches_the_model_through_holdover():
    P = 1000
    m = PT.PpsModel(P, 3)
    for e in (50, 50 + P, 50 + 2 * P + 4):
        m.edge(e)
    assert m.P == P + 4 and m.measured
    for s in (50 + 2 * P + 4 + k for k in (0, 10, P - 1, P + 100, 3 * P + 7, 10 * P)):
        assert m.label(s) == PT.label_from(m.edge_s, m.edge_sec, m.P, s, 3)
    assert m.hold and m.fly == 9


@pytest.mark.filterwarnings("ignore::amaranth.hdl.UnusedElaboratable")
def test_nominal_is_range_checked():
    with pytest.raises(AssertionError):
        PT.PpsTime(nominal=100)
