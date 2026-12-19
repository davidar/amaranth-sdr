import numpy as np
from amaranth.sim import Simulator
from scipy import signal

from amaranth_dsp.decimfir import DecimFir, decim_golden


def third_band_taps():
    """A 67-tap third-band (Nyquist-3) low-pass, the shape of the Wi-Fi front end's: every third tap from the
    centre is zero; DC gain 2^17."""
    n = np.arange(67) - 33
    h = np.sinc(n / 3) / 3 * signal.windows.kaiser(67, 8)
    h = np.round(h / h.sum() * (1 << 17)).astype(int)
    h[33] += (1 << 17) - h.sum()
    return h


def run(xi, xq, taps, decim=3, gaps=0):
    dut = DecimFir(taps, decim)
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    oi, oq, when = [], [], []

    async def bench(ctx):
        clk = 0
        for n in range(len(xi)):
            ctx.set(dut.i_in, int(xi[n])); ctx.set(dut.q_in, int(xq[n])); ctx.set(dut.stb_in, 1)
            await ctx.tick(); clk += 1
            if ctx.get(dut.stb):
                oi.append(ctx.get(dut.i)); oq.append(ctx.get(dut.q)); when.append(n)
            ctx.set(dut.stb_in, 0)
            for _ in range(1 + (gaps if n % 5 == 2 else 0)):
                await ctx.tick(); clk += 1
                if ctx.get(dut.stb):
                    oi.append(ctx.get(dut.i)); oq.append(ctx.get(dut.q)); when.append(n)
        for _ in range(dut.latency + 4):
            await ctx.tick()
            if ctx.get(dut.stb):
                oi.append(ctx.get(dut.i)); oq.append(ctx.get(dut.q)); when.append(len(xi))
    sim.add_testbench(bench)
    sim.run()
    return np.array(oi), np.array(oq), when


def test_bit_exact_random_and_rails():
    taps = third_band_taps()
    rng = np.random.default_rng(5)
    n = 400
    xi = rng.integers(-32768, 32768, n); xq = rng.integers(-32768, 32768, n)
    xi[100:160] = 32767; xq[100:160] = -32768          # saturating stretch
    oi, oq, _ = run(xi, xq, taps)
    gi = decim_golden(xi, taps, 3, 17, 16); gq = decim_golden(xq, taps, 3, 17, 16)
    assert len(oi) == len(gi) and np.array_equal(oi, gi) and np.array_equal(oq, gq)


def test_gaps_in_the_strobe():
    taps = third_band_taps()
    rng = np.random.default_rng(6)
    xi = rng.integers(-3000, 3000, 200); xq = rng.integers(-3000, 3000, 200)
    oi, oq, _ = run(xi, xq, taps, gaps=3)
    assert np.array_equal(oi, decim_golden(xi, taps, 3, 17, 16))
    assert np.array_equal(oq, decim_golden(xq, taps, 3, 17, 16))


def test_resources_shape():
    d = DecimFir(third_band_taps(), 3)
    assert d.lanes == 4 and len(d.prods) == 23


def test_latency():
    taps = third_band_taps()
    dut = DecimFir(taps, 3)
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    seen = []

    async def bench(ctx):
        clk = 0
        for n in range(40):
            ctx.set(dut.i_in, 100); ctx.set(dut.stb_in, 1)
            if n == 33:
                t0 = clk
            await ctx.tick(); clk += 1
            if ctx.get(dut.stb): seen.append(clk - t0)
            ctx.set(dut.stb_in, 0)
            await ctx.tick(); clk += 1
            if ctx.get(dut.stb): seen.append(clk - t0)
    sim.add_testbench(bench)
    sim.run()
    assert seen[0] == dut.latency, seen
