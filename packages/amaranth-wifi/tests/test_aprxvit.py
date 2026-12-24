"""ViterbiRt (aprxvit.py) against aprx_fixed.viterbi / viterbi_golden, in pysim."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_wifi.aprxvit import ViterbiRt
from amaranth_wifi import aprx_fixed as ax


def run(soft_frames, gap=0, seed=0, acs=64):
    dut = ViterbiRt() if acs == 64 else ViterbiRt(acs=acs)
    rng = np.random.default_rng(seed)
    got = []
    stats = {}

    async def tb(ctx):
        for soft in soft_frames:
            bits = []
            ctx.set(dut.start, 1); await ctx.tick(); ctx.set(dut.start, 0)
            pairs = [(int(soft[2 * i]), int(soft[2 * i + 1])) for i in range(len(soft) // 2)]
            i = 0
            t0 = None
            for cyc in range(200000):
                if i < len(pairs) and (not gap or rng.random() > 0.3):
                    ctx.set(dut.a, pairs[i][0]); ctx.set(dut.b, pairs[i][1]); ctx.set(dut.valid, 1)
                else:
                    ctx.set(dut.valid, 0)
                fin = i == len(pairs) and t0 is None
                ctx.set(dut.finish, 1 if fin else 0)
                if fin:
                    t0 = cyc
                if ctx.get(dut.bit_stb):
                    bits.append(ctx.get(dut.bit))
                done = ctx.get(dut.done)
                if ctx.get(dut.valid) and ctx.get(dut.ready):
                    i += 1
                await ctx.tick()
                if done:
                    stats.setdefault("tail", []).append(cyc - t0)
                    stats.setdefault("cycles", []).append(cyc)
                    break
            ctx.set(dut.valid, 0); ctx.set(dut.finish, 0)
            got.append(bits)

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
    return got, stats


def test_viterbirt_matches_model():
    rng = np.random.default_rng(1)
    frames = [rng.integers(-128, 128, 2 * n) for n in (24, 127, 128, 129, 200, 700)]
    got, st = run(frames)
    for f, g in zip(frames, got):
        assert g == ax.viterbi(f), len(f)
    # sustained throughput: 700 steps in about two clocks per step
    assert st["cycles"][-1] < 2 * 700 + 300


def test_viterbirt_gappy_input():
    rng = np.random.default_rng(2)
    frames = [rng.integers(-128, 128, 2 * n) for n in (30, 333)]
    got, _ = run(frames, gap=1, seed=3)
    for f, g in zip(frames, got):
        assert g == ax.viterbi(f)


@pytest.mark.parametrize("acs", (32, 16, 8, 4))
def test_viterbirt_folded_matches_model(acs):
    # WifiApRx(max_rate=) folds the add-compare-select: same bits, 64 / acs clocks per step
    rng = np.random.default_rng(acs)
    frames = [rng.integers(-128, 128, 2 * n) for n in (24, 129, 300)]
    got, st = run(frames, acs=acs)
    for f, g in zip(frames, got):
        assert g == ax.viterbi(f), len(f)
    per = max(2, 64 // acs)
    assert st["cycles"][-1] < per * 300 + 300
    got, _ = run(frames[1:2], gap=1, seed=4, acs=acs)
    assert got[0] == ax.viterbi(frames[1])
