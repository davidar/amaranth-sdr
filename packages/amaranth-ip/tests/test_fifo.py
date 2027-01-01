"""FrameFifo in Amaranth simulation: every word keeps its `last` and length, and a slow consumer does not stall the input
until the FIFO is full."""
import random

from amaranth.sim import Simulator

from amaranth_ip.fifo import FrameFifo


def run(depth, frames, ready_p, seed=1):
    """Returns (frames out as (words, length), clocks the input was held, hwm). `frames`: lists of words."""
    f = FrameFifo(depth)
    rng = random.Random(seed)
    got, st = [], {"held": 0}

    async def src(ctx):
        for fr in frames:
            for i, w in enumerate(fr):
                ctx.set(f.i_data, w); ctx.set(f.i_last, i == len(fr) - 1); ctx.set(f.i_len, 4 * len(fr) - 2)
                ctx.set(f.i_valid, 1)
                while not ctx.get(f.i_ready):
                    st["held"] += 1
                    await ctx.tick()
                await ctx.tick()
        ctx.set(f.i_valid, 0)

    async def sink(ctx):
        cur = []
        while len(got) < len(frames):
            r = int(rng.random() < ready_p)
            ctx.set(f.o_ready, r)
            v, d, l, n = (ctx.get(s) for s in (f.o_valid, f.o_data, f.o_last, f.o_len))
            await ctx.tick()
            if r and v:
                cur.append((d, n))
                if l:
                    assert len({n for _, n in cur}) == 1
                    got.append(([d for d, _ in cur], cur[0][1])); cur = []
        st["hwm"] = ctx.get(f.hwm)
    sim = Simulator(f)
    sim.add_clock(1e-8)
    sim.add_testbench(src); sim.add_testbench(sink)
    sim.run_until(1e-8 * 100000)
    return got, st["held"], st["hwm"]


FRAMES = [[(k << 16) | i for i in range(n)] for k, n in enumerate([1, 22, 30, 2, 15, 22, 30, 7])]
WANT = [(fr, 4 * len(fr) - 2) for fr in FRAMES]


def test_absorbs_a_burst():
    got, held, hwm = run(256, FRAMES, 0.25)
    assert got == WANT and held == 0 and 0 < hwm < 256


def test_full_fifo_stalls_and_loses_nothing():
    got, held, hwm = run(16, FRAMES, 0.25)
    assert got == WANT and held > 0 and 15 <= hwm <= 16
