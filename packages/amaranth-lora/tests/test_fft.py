# SPDX-License-Identifier: MIT
"""Fft (run-time size R2SDF) against fixed.fft_dif, bit for bit."""

import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_lora import fixed
from amaranth_lora.gateware.fft import Fft


def run_fft(dut, frames, sf, gap=0):
    """Feed frames back to back (one strobe per sample, `gap` idle clocks between strobes), then a zero flush;
    return the output frames (bit-reversed order), split at sof_out."""
    N = 1 << sf
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    out = []
    samples = [s for f in frames for s in f] + [(0, 0)] * (N + 64)

    async def drive(ctx):
        ctx.set(dut.sf, sf)
        for n, (i, q) in enumerate(samples):
            ctx.set(dut.i_in, int(i)); ctx.set(dut.q_in, int(q)); ctx.set(dut.stb, 1)
            ctx.set(dut.sof_in, n % N == 0)
            await ctx.tick()
            ctx.set(dut.stb, 0)
            if gap:
                await ctx.tick().repeat(gap)
        await ctx.tick().repeat(4)

    async def watch(ctx):
        async for _c, _r, stb, sof, i, q in ctx.tick().sample(dut.o_stb, dut.sof_out, dut.i_out, dut.q_out):
            if stb:
                if sof:
                    out.append([])
                if out and len(out[-1]) < N:
                    out[-1].append((i, q))

    sim.add_testbench(drive)
    sim.add_testbench(watch, background=True)
    sim.run()
    return out


@pytest.mark.parametrize("sf_min,sf_max,sf,gap", [(7, 9, 7, 0), (7, 9, 8, 1), (7, 9, 9, 0), (3, 4, 3, 2), (3, 4, 4, 0)])
def test_fft_matches_model(sf_min, sf_max, sf, gap):
    rs = np.random.default_rng(sf * 7 + sf_max)
    N = 1 << sf
    frames = []
    for amp in (32767, 3000):
        x = rs.integers(-amp, amp + 1, size=(N, 2))
        frames.append([tuple(v) for v in x])
    # a full-scale tone: the largest output the width bound allows
    t = np.arange(N)
    frames.append([(int(np.round(32000 * np.cos(2 * np.pi * 3 * n / N))),
                    int(np.round(32000 * np.sin(2 * np.pi * 3 * n / N)))) for n in t])
    got = run_fft(Fft(sf_min, sf_max), frames, sf, gap)
    for f, g in zip(frames, got):
        re, im = fixed.fft_dif([v[0] for v in f], [v[1] for v in f], sf)
        assert g == list(zip(re.tolist(), im.tolist()))
    assert len(got) >= len(frames)
