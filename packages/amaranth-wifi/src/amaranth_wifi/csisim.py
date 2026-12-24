"""pysim driver for WifiCsi (small tests); the Verilator driver (amaranth_wifi/vcsi) runs the air recordings."""
import numpy as np
from amaranth.sim import Simulator

from .wifirx import WifiCsi


def run_csi(i, q, block=256, nblk=2, tail_clocks=40000, cmds=(), vcd=None):
    import warnings
    with warnings.catch_warnings():               # a driver for the deprecated block (wifirx.py)
        warnings.simplefilter("ignore", DeprecationWarning)
        dut = WifiCsi(block=block, nblk=nblk, debug=True)
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    words, dbgs = [], []

    async def bench(ctx):
        ctx.set(dut.ready, 1)
        clk = 0
        for c in cmds:
            ctx.set(dut.cmd, c); ctx.set(dut.cmd_stb, 1); await ctx.tick(); ctx.set(dut.cmd_stb, 0)
        n = len(i)
        total = 2 * n + tail_clocks
        for k in range(total):
            if k < 2 * n and k % 2 == 0:
                ctx.set(dut.i_in, int(i[k // 2])); ctx.set(dut.q_in, int(q[k // 2])); ctx.set(dut.stb_in, 1)
            else:
                ctx.set(dut.stb_in, 0)
            ctx.set(dut.now, (k // 2) & 0xFFFFFF)
            if ctx.get(dut.valid):
                words.append(ctx.get(dut.word))
            if ctx.get(dut.dbg_stb):
                dbgs.append((k, ctx.get(dut.dbg_code), ctx.get(dut.dbg_val)))
            await ctx.tick()
    sim.add_testbench(bench)
    if vcd:
        with sim.write_vcd(vcd):
            sim.run()
    else:
        sim.run()
    return words, dbgs
