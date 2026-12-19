import numpy as np
import pytest
from scipy import signal
from amaranth.sim import Simulator

from amaranth_dsp.interp import Interp, Halfband2, model_gain, model_droop_db, halfband_taps


def run(dut, x, n_out, period=1):
    """Pull n_out output samples, one every `period` clocks, feeding x as the input stream."""
    sim = Simulator(dut)
    sim.add_clock(1 / 60e6)
    out = []
    taken = [0]

    async def bench(ctx):
        k = 0
        ctx.set(dut.i_in, int(x[0].real)); ctx.set(dut.q_in, int(x[0].imag))
        issued = 0
        for _ in range(n_out * period + 40):
            stb = 1 if (_ % period == 0 and issued < n_out) else 0
            issued += stb
            ctx.set(dut.stb, stb)
            if ctx.get(dut.take):
                k += 1; taken[0] = k
                if k < len(x):
                    ctx.set(dut.i_in, int(x[k].real)); ctx.set(dut.q_in, int(x[k].imag))
            await ctx.tick()
            if ctx.get(dut.stb_out): out.append(complex(ctx.get(dut.i), ctx.get(dut.q)))
    sim.add_testbench(bench)
    sim.run()
    return np.array(out), taken[0]


def tone(f_rel, n, amp):
    return np.round(amp * np.exp(2j * np.pi * f_rel * np.arange(n)))


def spectrum_db(y):
    Y = np.fft.fft(y * signal.windows.blackmanharris(len(y)))   # sidelobes -92 dB: leakage stays out of the spur test
    return 20 * np.log10(np.abs(Y) / len(y) * 2 + 1e-9)


def test_halfband_taps_are_halfband():
    h = halfband_taps()
    c = len(h) // 2
    assert h[c] == 1 << 13 and all(h[c + k] == 0 for k in range(2, c + 1, 2)) and h[c + 1] != 0


@pytest.mark.parametrize("ratio,halfband", [(4, True), (16, True), (15, False), (2, True)])
def test_interp_tone(ratio, halfband):
    """A tone at 0.1 fin comes out at 0.1 fin/ratio with the model gain, images below -45 dBc, exactly 1 input per ratio."""
    dut = Interp(ratio, halfband)
    n_in = 400
    x = tone(0.1, n_in, 20000)
    n_out = (n_in - 20) * ratio
    y, taken = run(dut, x, n_out)
    assert len(y) == n_out
    assert abs(taken - n_out / ratio) <= 2
    y = y[len(y) // 4:]                                        # past the transient
    g = np.sqrt(np.mean(np.abs(y) ** 2)) / 20000
    expect = model_gain(ratio, halfband) * 10 ** (model_droop_db(ratio, 0.1, halfband) / 20)
    assert abs(20 * np.log10(g / expect)) < 0.6, (g, expect)
    s = spectrum_db(y)
    f = np.fft.fftfreq(len(y))
    k0 = np.argmax(s)
    assert abs(f[k0] - 0.1 / ratio) < 1.5 / len(y)
    mask = np.abs(f - f[k0]) > 8 / len(y)
    assert s[mask].max() - s[k0] < -45, s[mask].max() - s[k0]


def test_interp_pull_with_gaps():
    """The pull interface tolerates an output request only every 3rd clock (the DAC path running slower)."""
    dut = Interp(4, True)
    x = tone(0.05, 200, 10000)
    y, taken = run(dut, x, 600, period=3)
    assert len(y) == 600 and abs(taken - 150) <= 2
    y = y[200:]
    g = np.sqrt(np.mean(np.abs(y) ** 2)) / 10000
    assert abs(20 * np.log10(g / model_gain(4))) < 0.6


def test_halfband_images():
    dut = Halfband2()
    x = tone(0.2, 400, 20000)
    y, _ = run(dut, x, 700)
    y = y[200:]
    s = spectrum_db(y); f = np.fft.fftfreq(len(y))
    k0 = np.argmax(s)
    assert abs(f[k0] - 0.1) < 0.5 / len(y)
    mask = np.abs(f - 0.1) > 8 / len(y)
    assert s[mask].max() - s[k0] < -48
