"""WifiFront (pysim, small noise-floor blocks) against fixed.py: y, rail words, good flags, candidates."""
import numpy as np
from amaranth.sim import Simulator

from amaranth_wifi import fixed as fx
from amaranth_wifi.synth import synth, frames_spec
from amaranth_wifi.wififront import WifiFront, IDX, C64W

BLOCK, NBLK = 256, 2


def run_front(i, q, inc):
    dut = WifiFront(block=BLOCK, nblk=NBLK)
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    ys, goods, cands, rwords = [], [], [], {}

    async def bench(ctx):
        ctx.set(dut.inc, inc); ctx.set(dut.floor_k, fx.FLOOR_K); ctx.set(dut.cand_ready, 1)
        for n in range(len(i)):
            for ph in range(2):
                ctx.set(dut.i_in, int(i[n])); ctx.set(dut.q_in, int(q[n])); ctx.set(dut.stb_in, int(ph == 0))
                if ctx.get(dut.rr_en):
                    rwords[ctx.get(dut.rr_addr)] = ctx.get(dut.rr_data)
                if ctx.get(dut.cand_valid):
                    c = ctx.get(dut.cand)
                    cands.append(c)
                await ctx.tick()
                if ctx.get(dut.y_stb):
                    ys.append((ctx.get(dut.y_i), ctx.get(dut.y_q)))
                if ctx.get(dut.good_stb):
                    goods.append(ctx.get(dut.good))
        ctx.set(dut.stb_in, 0)
        for _ in range(60):
            await ctx.tick()
            if ctx.get(dut.cand_valid):
                cands.append(ctx.get(dut.cand))
    sim.add_testbench(bench)
    sim.run()
    return np.array(ys), np.array(goods, bool), cands, rwords


def unpack(c):
    t = c & ((1 << IDX) - 1)
    def sx(v, w):
        return v - (1 << w) if v >> (w - 1) else v
    return t, sx((c >> IDX) & ((1 << C64W) - 1), C64W), sx(c >> (IDX + C64W), C64W)


def test_front_bit_exact():
    i, q = synth(frames_spec(2, rates=(6, 24), lens=(10, 14)), pre=900, gap=200, clip=False)
    i[3000:3010] = 2047                                  # a rail stretch
    inc = fx.inc_for(-17e6)
    ys, goods, cands, rwords = run_front(i, q, inc)
    mi, mq = fx.mix(i, q, inc)
    yr, yi = fx.decimate(mi), fx.decimate(mq)
    n = len(ys)                                         # the last outputs are still in the pipeline
    assert n >= len(yr) - 4
    assert np.array_equal(ys[:, 0], yr[:n]) and np.array_equal(ys[:, 1], yi[:n])
    det, fc = fx.detector(yr, yi, fx.FLOOR_K, BLOCK, NBLK)
    assert np.array_equal(goods, det["good"][:len(goods)])
    got = [unpack(c) for c in cands]
    assert len(fc) == 2 and got == [tuple(int(v) for v in c) for c in fc]
    rail = fx.rails(i, q)
    for a, w in rwords.items():
        bits = [(w >> k) & 1 for k in range(32)]
        assert bits == [int(b) for b in rail[32 * a:32 * a + 32]]
    assert any(rwords.values())
