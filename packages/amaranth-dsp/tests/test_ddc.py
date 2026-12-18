import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_dsp.ddc import Ddc, design_taps, model_gain, FS_MHZ


def run_ddc(offset, decim, kind, x):
    dut = Ddc(offset, decim, design_taps(kind))
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    out = []

    async def bench(ctx):
        for v in x:
            ctx.set(dut.i_in, int(v.real)); ctx.set(dut.q_in, int(v.imag)); ctx.set(dut.stb_in, 1)
            await ctx.tick()
            if ctx.get(dut.stb): out.append(complex(ctx.get(dut.i), ctx.get(dut.q)))
            ctx.set(dut.stb_in, 0)
            await ctx.tick()
            if ctx.get(dut.stb): out.append(complex(ctx.get(dut.i), ctx.get(dut.q)))

    sim.add_testbench(bench)
    sim.run()
    return np.array(out)


def tone(f_mhz, n, amp=1000):
    t = np.arange(n)
    return np.round(amp * np.exp(2j * np.pi * f_mhz * t / FS_MHZ))


def level_db(y, skip):
    return 10 * np.log10(np.mean(np.abs(y[skip:]) ** 2))


@pytest.mark.parametrize("offset,decim,kind,inband,adjacent,image", [
    (-24, 6, "zigbee", 0.4, 5.0, 10.3),     # next 802.15.4 channel; first CIC alias
    (26, 6, "zigbee", -0.7, -3.6, -9.5),
    (-27, 15, "ble", 0.2, 2.0, 4.2),        # next BLE channel; first CIC alias
    (7, 15, "ble", -0.3, -1.5, 8.1),
])
def test_ddc_passes_channel_and_rejects_neighbours(offset, decim, kind, inband, adjacent, image):
    n = 2400
    skip = 40
    fs_out = FS_MHZ / decim
    y = run_ddc(offset, decim, kind, tone(offset + inband, n))
    # in-band: right amplitude and right frequency
    want = 1000 * model_gain(decim)
    got = np.sqrt(np.mean(np.abs(y[skip:]) ** 2))
    assert abs(20 * np.log10(got / want)) < 1.0, (got, want)
    ph = np.angle(y[skip + 1:] * np.conj(y[skip:-1]))
    assert abs(np.mean(ph) * fs_out / (2 * np.pi) - inband) < 0.01
    ref = level_db(y, skip)
    for f in (adjacent, image):
        r = level_db(run_ddc(offset, decim, kind, tone(offset + f, n)), skip)
        assert ref - r > 45, (f, ref - r)
