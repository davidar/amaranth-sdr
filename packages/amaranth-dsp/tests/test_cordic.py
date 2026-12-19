import math

import numpy as np
from amaranth.sim import Simulator

from amaranth_dsp.cordic import Cordic, cordic_golden, CORDIC_K, TURN


def run(vecs, iters=20, in_width=31, gaps=False):
    dut = Cordic(iters, in_width, tag_width=12)
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    out = []

    async def bench(ctx):
        for n, (x, y, z, r) in enumerate(vecs):
            ctx.set(dut.x_in, x); ctx.set(dut.y_in, y); ctx.set(dut.z_in, z); ctx.set(dut.rotate, r)
            ctx.set(dut.stb_in, 1); ctx.set(dut.tag_in, n & 0xFFF)
            await ctx.tick()
            if ctx.get(dut.stb):
                out.append((ctx.get(dut.x), ctx.get(dut.y), ctx.get(dut.z), ctx.get(dut.tag)))
            if gaps and n % 3 == 0:
                ctx.set(dut.stb_in, 0)
                await ctx.tick()
                if ctx.get(dut.stb):
                    out.append((ctx.get(dut.x), ctx.get(dut.y), ctx.get(dut.z), ctx.get(dut.tag)))
        ctx.set(dut.stb_in, 0)
        for _ in range(dut.latency + 2):
            await ctx.tick()
            if ctx.get(dut.stb):
                out.append((ctx.get(dut.x), ctx.get(dut.y), ctx.get(dut.z), ctx.get(dut.tag)))
    sim.add_testbench(bench)
    sim.run()
    return out


def vectors(n, seed, lim=1 << 30):
    rng = np.random.default_rng(seed)
    v = []
    for k in range(n):
        s = int(rng.integers(0, 31))
        x = int(rng.integers(-(1 << s), 1 << s)); y = int(rng.integers(-(1 << s), 1 << s))
        x = max(-lim + 1, min(lim - 1, x)); y = max(-lim + 1, min(lim - 1, y))
        v.append((x, y, int(rng.integers(0, TURN)), int(rng.integers(0, 2))))
    # corners: axes, extremes, quarter-turn boundaries
    e = lim - 1
    for x, y in ((e, e), (-e, -e), (e, -e), (-e, e), (e, 0), (-e, 0), (0, e), (0, -e), (0, 0), (-1, 0), (1, -1)):
        for z, r in ((0, 0), (1 << 30, 1), ((1 << 30) + 1, 1), (3 << 30, 1), ((3 << 30) - 1, 1), (1 << 31, 1)):
            v.append((x, y, z, r))
    return v


def test_bit_exact():
    vecs = vectors(400, 1)
    out = run(vecs, gaps=True)
    assert len(out) == len(vecs)
    for n, ((x, y, z, r), o) in enumerate(zip(vecs, out)):
        g = cordic_golden(x, y, z, r)
        assert o[:3] == g, (n, x, y, z, r, o, g)
        assert o[3] == n & 0xFFF


def test_accuracy():
    """Against floating point: magnitude to 2^-17 relative (plus a few LSBs), angle to 2^-18 turn."""
    for x, y, z, r in vectors(3000, 2):
        gx, gy, gz = cordic_golden(x, y, z, r)
        c = complex(x, y)
        if r:
            ref = c * CORDIC_K * np.exp(2j * math.pi * z / TURN)
            assert abs(complex(gx, gy) - ref) <= 24 + abs(ref) * 2 ** -17
        else:
            assert abs(gx - CORDIC_K * abs(c)) <= 24 + abs(c) * 2 ** -17
            if abs(c) > 1 << 12:
                ang = (z / TURN + math.atan2(y, x) / (2 * math.pi)) % 1
                d = (gz / TURN - ang + 0.5) % 1 - 0.5
                assert abs(d) < 2 ** -18 + 1 / abs(c), (x, y, z, d)
