"""The units of WifiApRx(rotator="mult") (aprxrot.py) in pysim against their models (aprx_fixed.rot_table,
mag_approx, fixed.cordic) and the rotator's accuracy against the CORDIC it replaces."""
import math

import numpy as np
from amaranth.sim import Simulator

from amaranth_wifi import aprx_fixed as ax
from amaranth_wifi import fixed as fx
from amaranth_wifi.aprxrot import TableRotator, SerialCordic, MagApprox


def _pipe(dut, inputs, lat, outs):
    got = []

    async def tb(ctx):
        n = len(inputs)
        for k in range(n + lat + 2):
            if k < n:
                for port, v in inputs[k].items():
                    ctx.set(getattr(dut, port), v)
                ctx.set(dut.stb_in, 1)
            else:
                ctx.set(dut.stb_in, 0)
            await ctx.tick()
            if ctx.get(dut.stb):
                got.append(tuple(ctx.get(getattr(dut, o)) for o in outs))
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
    return got


def test_table_rotator_matches_model():
    rng = np.random.default_rng(1)
    n = 200
    x = rng.integers(-(1 << 28), 1 << 28, n); y = rng.integers(-(1 << 28), 1 << 28, n)
    z = rng.integers(0, 1 << 32, n)
    got = _pipe(TableRotator(29), [dict(x_in=int(a), y_in=int(b), z_in=int(c), tag_in=k & 0x7F)
                                   for k, (a, b, c) in enumerate(zip(x, y, z))], 3, ("x", "y", "tag"))
    wx, wy = ax.rot_table(x, y, z)
    assert [(g[0], g[1]) for g in got] == list(zip(wx.tolist(), wy.tolist()))
    assert [g[2] for g in got] == [k & 0x7F for k in range(n)]


def test_table_rotator_close_to_cordic():
    # same scale as the CORDIC (K), phase error <= 2 pi / 2048: error vector at least 48 dB down
    rng = np.random.default_rng(2)
    n = 2000
    x = rng.integers(-(1 << 26), 1 << 26, n); y = rng.integers(-(1 << 26), 1 << 26, n)
    z = rng.integers(0, 1 << 32, n)
    tx, ty = ax.rot_table(x, y, z)
    cx, cy, _ = ax.cordic_vec(x, y, z, True)
    err = np.sum((tx - cx) ** 2 + (ty - cy) ** 2) / np.sum(cx.astype(float) ** 2 + cy.astype(float) ** 2)
    assert 10 * math.log10(err) < -48


def test_serial_cordic_matches_pipelined_golden():
    rng = np.random.default_rng(3)
    vals = [(int(a), int(b)) for a, b in rng.integers(-(1 << 30) + 1, 1 << 30, (40, 2))]
    vals += [(0, 0), (-(1 << 30) + 1, 0), (5, -7), (1 << 29, 1 << 29)]
    got = []
    dut = SerialCordic()

    async def tb(ctx):
        for k, (a, b) in enumerate(vals):
            ctx.set(dut.x_in, a); ctx.set(dut.y_in, b); ctx.set(dut.z_in, 0); ctx.set(dut.tag_in, k & 0x7F)
            ctx.set(dut.stb_in, 1)
            await ctx.tick()
            ctx.set(dut.stb_in, 0)
            for c in range(30):
                if ctx.get(dut.stb):
                    got.append((ctx.get(dut.x), ctx.get(dut.z), ctx.get(dut.tag), c))
                    break
                await ctx.tick()
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
    for k, ((a, b), g) in enumerate(zip(vals, got)):
        x, _, z = fx.cordic(a, b, 0, False)
        assert (g[0], g[1], g[2]) == (x, z, k & 0x7F)
    assert len(got) == len(vals)
    assert max(g[3] for g in got) == 20            # stb 21 clocks after stb_in, as the pipelined CORDIC


def test_mag_approx_matches_model_and_bounds():
    rng = np.random.default_rng(4)
    n = 300
    x = rng.integers(-(1 << 23), 1 << 23, n); y = rng.integers(-(1 << 23), 1 << 23, n)
    got = _pipe(MagApprox(24), [dict(x_in=int(a), y_in=int(b), tag_in=k & 0x7F)
                                for k, (a, b) in enumerate(zip(x, y))], 2, ("x",))
    want = ax.mag_approx(x, y)
    assert [g[0] for g in got] == want.tolist()
    r = want / np.maximum(1, np.hypot(x, y))
    assert r.min() > 0.969 and r.max() < 1.009
    t = np.linspace(0, 2 * math.pi, 4097)
    m = ax.mag_approx(np.round(1e6 * np.cos(t)), np.round(1e6 * np.sin(t))) / 1e6
    assert abs(m.mean() - ax.MAG_GAIN) < 1e-3
