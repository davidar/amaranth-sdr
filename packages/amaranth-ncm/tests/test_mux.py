"""NtbMux in Amaranth simulation: whole NTBs, one sequence, strict priority, start gates."""
from amaranth.sim import Simulator

from amaranth_ncm.mux import NtbMux


def test_ntb_mux_resequences():
    mux = NtbMux(2)
    a = [[0x484D434E, 0x0005000C, 3, 4], [0x484D434E, 0x0009000C, 7]]
    b = [[0x484D434E, 0x1234000C, 1, 2, 3]]
    got = []

    def mk(k, pk, gap):
        async def f(ctx):
            await src(ctx, k, pk, gap)
        return f

    async def src(ctx, k, pk, gap):
        await ctx.tick().repeat(gap + 1)
        for p in pk:
            for i, w in enumerate(p):
                ctx.set(mux.i[k]["data"], w); ctx.set(mux.i[k]["last"], i == len(p) - 1)
                ctx.set(mux.i[k]["valid"], 1)
                await ctx.tick().until(mux.i[k]["ready"])
            ctx.set(mux.i[k]["valid"], 0)

    async def sink(ctx):
        cur = []
        ctx.set(mux.o["ready"], 1)
        for _ in range(100):
            v, d, l = ctx.get(mux.o["valid"]), ctx.get(mux.o["data"]), ctx.get(mux.o["last"])
            await ctx.tick()
            if v:
                cur.append(d)
                if l:
                    got.append(cur); cur = []
    sim = Simulator(mux)
    sim.add_clock(1e-8)
    sim.add_testbench(mk(0, a, 0))
    sim.add_testbench(mk(1, b, 1))
    sim.add_testbench(sink)
    sim.run()
    assert len(got) == 3
    assert [g[1] >> 16 for g in got] == [0, 1, 2]
    assert sorted(len(g) for g in got) == [3, 4, 5]


def test_priority_and_start_gate():
    """Both inputs always have an NTB waiting: input 0 wins every boundary while its gate is open; closing the gate
    lets input 1 through and never cuts the NTB in progress."""
    mux = NtbMux(2)
    res = []

    async def tb(ctx):
        pos = [0, 0]
        cur = []
        ctx.set(mux.o["ready"], 1)
        for c in range(60):
            ctx.set(mux.start_ok[0], int(not 18 <= c < 38))       # closes in the middle of an NTB (length 4)
            for k in range(2):
                ctx.set(mux.i[k]["data"], (k << 8) | pos[k]); ctx.set(mux.i[k]["last"], pos[k] == 3)
                ctx.set(mux.i[k]["valid"], 1)
            taken = [ctx.get(mux.i[k]["ready"]) for k in range(2)]
            assert sum(taken) == 1
            cur.append(ctx.get(mux.o["data"]) & 0xFFFF)
            if ctx.get(mux.o["last"]):
                res.append(cur); cur = []
            await ctx.tick()
            for k in range(2):
                if taken[k]:
                    pos[k] = (pos[k] + 1) % 4
        res.append([ctx.get(s) for s in mux.sent])
    sim = Simulator(mux)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
    *ntbs, sent = res
    assert all(n == [(n[0] >> 8 << 8) | i for i in range(4)] for n in ntbs)
    assert [n[0] >> 8 for n in ntbs] == [0] * 5 + [1] * 5 + [0] * 5 and sent == [10, 5]
