import numpy as np
from amaranth.sim import Simulator

from amaranth_dsp.premix import Premix, premix_model, premix_gain
from amaranth_dsp.ddc import FS_MHZ


def run_premix(i, q, shift=-1):
    dut = Premix(shift)
    out = []

    async def bench(ctx):
        for a, b in zip(list(i) + [0] * 3, list(q) + [0] * 3):
            ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.stb_in, 1)
            await ctx.tick()
            if ctx.get(dut.stb): out.append((ctx.get(dut.i), ctx.get(dut.q)))
            ctx.set(dut.stb_in, 0)
            await ctx.tick()
            if ctx.get(dut.stb): out.append((ctx.get(dut.i), ctx.get(dut.q)))

    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    sim.add_testbench(bench)
    sim.run()
    return np.array(out[:len(i)]).T


def test_premix_bit_exact_and_shift():
    rng = np.random.default_rng(1)
    n = 600
    # full-scale corners plus random samples
    i = np.concatenate([[2047, -2048, -2048, 2047], rng.integers(-2048, 2048, n - 4)])
    q = np.concatenate([[2047, -2048, 2047, -2048], rng.integers(-2048, 2048, n - 4)])
    for shift in (-1, 7):
        hi, hq = run_premix(i, q, shift)
        mi, mq = premix_model(i, q, shift)
        assert np.array_equal(hi, mi) and np.array_equal(hq, mq), shift
    # a tone at +3 MHz comes out at +2 MHz with the expected gain
    t = np.arange(1200)
    x = np.round(1500 * np.exp(2j * np.pi * 3 * t / FS_MHZ))
    yi, yq = premix_model(x.real, x.imag)
    y = yi + 1j * yq
    ref = x * premix_gain() * np.exp(-2j * np.pi * t / FS_MHZ)
    assert np.max(np.abs(y - ref)) < 6          # 12-bit table rounding and the final floor: < 5e-4 of 12000
