import numpy as np
from amaranth.sim import Simulator

from amaranth_dsp.nco import NcoMix, ncomix_golden
from amaranth_dsp.tunable_ddc import nco_mix


def run(dut, xi, xq, inc, loads=(), gaps=False):
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    oi, oq = [], []
    loads = dict(loads)

    async def bench(ctx):
        ctx.set(dut.inc, inc)
        for n in range(len(xi)):
            if n in loads:
                ctx.set(dut.stb_in, 0); ctx.set(dut.load, 1); ctx.set(dut.phase0, loads[n])
                await ctx.tick(); ctx.set(dut.load, 0)
                if ctx.get(dut.stb): oi.append(ctx.get(dut.i)); oq.append(ctx.get(dut.q))
            ctx.set(dut.i_in, int(xi[n])); ctx.set(dut.q_in, int(xq[n])); ctx.set(dut.stb_in, 1)
            await ctx.tick()
            if ctx.get(dut.stb): oi.append(ctx.get(dut.i)); oq.append(ctx.get(dut.q))
            if gaps:
                ctx.set(dut.stb_in, 0)
                await ctx.tick()
                if ctx.get(dut.stb): oi.append(ctx.get(dut.i)); oq.append(ctx.get(dut.q))
        ctx.set(dut.stb_in, 0)
        for _ in range(6):
            await ctx.tick()
            if ctx.get(dut.stb): oi.append(ctx.get(dut.i)); oq.append(ctx.get(dut.q))
    sim.add_testbench(bench)
    sim.run()
    return np.array(oi), np.array(oq)


def test_mixer_matches_tunable_ddc():
    rng = np.random.default_rng(1)
    xi = rng.integers(-2048, 2048, 300); xq = rng.integers(-2048, 2048, 300)
    inc = 0xB8E38E39
    oi, oq = run(NcoMix(), xi, xq, inc, gaps=True)
    gi, gq = nco_mix(xi, xq, inc)                     # TunableDdc keeps 3 more bits (MIX_DROP 10)
    assert np.array_equal(oi, gi >> 3) and np.array_equal(oq, gq >> 3)
    hi, hq = ncomix_golden(xi, xq, inc)
    assert np.array_equal(oi, hi) and np.array_equal(oq, hq)


def test_derotator_round_sat_and_reload():
    rng = np.random.default_rng(2)
    xi = rng.integers(-32768, 32768, 200); xq = rng.integers(-32768, 32768, 200)
    xi[:10] = -32768; xq[:10] = -32768
    inc = 0x01234567
    dut = NcoMix(in_width=16, out_width=16, drop=16, sign=+1, round=True, sat=True)
    oi, oq = run(dut, xi, xq, inc, loads=[(0, 0x89ABCDEF), (120, 0x00000123)])
    gi = np.concatenate([ncomix_golden(xi[:120], xq[:120], inc, 0x89ABCDEF, +1, 16, True, 16, True)[0],
                         ncomix_golden(xi[120:], xq[120:], inc, 0x123, +1, 16, True, 16, True)[0]])
    gq = np.concatenate([ncomix_golden(xi[:120], xq[:120], inc, 0x89ABCDEF, +1, 16, True, 16, True)[1],
                         ncomix_golden(xi[120:], xq[120:], inc, 0x123, +1, 16, True, 16, True)[1]])
    assert np.array_equal(oi, gi) and np.array_equal(oq, gq)
