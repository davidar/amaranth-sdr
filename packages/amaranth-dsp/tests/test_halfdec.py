# SPDX-License-Identifier: MIT
"""HalfDec against its model, sample for sample, and the filter's own numbers."""
import numpy as np

from amaranth.sim import Simulator
from amaranth_dsp import halfdec as H


def run(i, q, gap):
    dut = H.HalfDec(); out = []
    sim = Simulator(dut); sim.add_clock(1 / 120e6)

    async def bench(ctx):
        for t in range(len(i) * gap + 64):
            n, ph = divmod(t, gap)
            go = ph == 0 and n < len(i)
            ctx.set(dut.stb_in, go)
            if go: ctx.set(dut.i_in, int(i[n])); ctx.set(dut.q_in, int(q[n]))
            if ctx.get(dut.stb): out.append((ctx.get(dut.i), ctx.get(dut.q)))
            await ctx.tick()
    sim.add_testbench(bench); sim.run()
    return out


def test_bit_exact():
    rng = np.random.default_rng(7)
    i = rng.integers(-32768, 32768, 400); q = rng.integers(-32768, 32768, 400)
    i[100:140] = 32767; q[100:140] = -32768                      # a stretch at the rails: the sum saturates
    mi, mq = H.model(list(i), list(q))
    for gap in (24, 12):
        assert run(i, q, gap) == list(zip(mi, mq)), gap


def test_filter_numbers():
    t = np.array(H.TAPS)
    assert t.sum() == 32768 and len(H.NZ) == 21 and (t == t[::-1]).all()
    h = np.abs(np.fft.rfft(t / 32768, 8192)); f = np.arange(len(h)) / 8192
    assert np.abs(20 * np.log10(h[f <= 0.2])).max() < 0.02
    assert 20 * np.log10(h[f >= 0.3].max()) < -58


def test_a_tone_passes_and_an_alias_does_not():
    n = np.arange(600)
    for f, lo, hi in ((0.1, 0.99, 1.01), (0.4, 0.0, 0.002)):     # of the input rate; 0.4 would fold onto 0.1
        x = np.round(20000 * np.exp(2j * np.pi * f * n))
        yi, yq = H.model(list(x.real.astype(int)), list(x.imag.astype(int)))
        a = np.abs(np.array(yi[40:]) + 1j * np.array(yq[40:])).mean() / 20000
        assert lo <= a <= hi, (f, a)
