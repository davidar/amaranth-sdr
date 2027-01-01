"""GainStepper: pulses down on a trigger and the same number up after the holdoff, a retrigger during the restore,
the configuration guard, manual pulses, ownership and the chip-reset case."""
from amaranth.sim import Simulator

from amaranth_ad9361.gainstep import GainStepper, step_clocks, restore_clocks

N, W, HOLD = 3, 4, 2


def run(body, **kw):
    d = GainStepper(n=N, step=2, base=40, w=W, hold=HOLD, **kw)
    edges = []                                    # "u" / "d" per rising edge, with the clock number

    async def watch(ctx):
        last, c = 0, 0
        async for _, _, pins in ctx.tick().sample(d.pins):
            for bit, name in ((0, "u"), (1, "d")):
                if pins >> bit & 1 and not last >> bit & 1: edges.append((name, c))
            assert pins != 3
            last = pins; c += 1

    async def tb(ctx):
        ctx.set(d.resetb, 1)
        await body(ctx, d)
    sim = Simulator(d); sim.add_clock(1e-8)
    sim.add_testbench(watch, background=True); sim.add_testbench(tb); sim.run()
    return d, edges


async def pulse(ctx, stb, *f):
    for k, v in zip(f[0::2], f[1::2]): ctx.set(k, v)
    ctx.set(stb, 1); await ctx.tick(); ctx.set(stb, 0)


async def start(ctx, d):
    ctx.set(d.ctl_run, 1); ctx.set(d.ctl_own, 1)
    await pulse(ctx, d.ctl_stb); await ctx.tick().repeat(2)


def test_down_on_the_trigger_and_back_after_the_holdoff():
    seen = {}

    async def body(ctx, d):
        await start(ctx, d)
        ctx.set(d.soon, 1); await ctx.tick().repeat(step_clocks(N, W) + 4)
        seen["down"], seen["stepped"] = ctx.get(d.down), ctx.get(d.stepped)
        ctx.set(d.act, 1); await ctx.tick().repeat(50); ctx.set(d.soon, 0); ctx.set(d.act, 0)
        await ctx.tick().repeat(restore_clocks(N, W, HOLD) + 8)
        seen["after"] = (ctx.get(d.down), ctx.get(d.stepped), ctx.get(d.steps))
    d, edges = run(body)
    assert [e[0] for e in edges] == ["d"] * N + ["u"] * N
    assert seen["down"] == N and seen["stepped"] == 1 and seen["after"] == (0, 0, 1)
    ds = [c for n, c in edges if n == "d"]
    assert [b - a for a, b in zip(ds, ds[1:])] == [2 * W + 1] * (N - 1)


def test_retrigger_during_the_restore_keeps_the_count():
    async def body(ctx, d):
        await start(ctx, d)
        ctx.set(d.act, 1); await ctx.tick().repeat(40); ctx.set(d.act, 0)
        await ctx.tick().repeat((HOLD << 6) + 2 * W + 4)          # one up pulse out, then a new transmission
        ctx.set(d.act, 1); await ctx.tick().repeat(60); ctx.set(d.act, 0)
        await ctx.tick().repeat(restore_clocks(N, W, HOLD) + 8)
        assert ctx.get(d.down) == 0
    d, edges = run(body)
    names = [e[0] for e in edges]
    assert names.count("u") == names.count("d") > N


def test_guard_manual_pulses_and_refusals():
    seen = []

    async def body(ctx, d):
        await pulse(ctx, d.cfg_stb, d.cfg_n, 5, d.cfg_step1, 7, d.cfg_base, 39, d.cfg_wf, 2, d.cfg_hold, 1)
        await ctx.tick(); seen.append((ctx.get(d.refused), ctx.get(d.n)))       # 39 < 5 x 8: refused
        await pulse(ctx, d.ctl_stb, d.ctl_clear, 1, d.ctl_own, 1); ctx.set(d.ctl_clear, 0)
        await pulse(ctx, d.cfg_stb, d.cfg_base, 40)
        await ctx.tick(); seen.append((ctx.get(d.refused), ctx.get(d.n)))
        await pulse(ctx, d.pulse_stb, d.pulse_count, 3, d.pulse_down, 0)
        await ctx.tick().repeat(3 * 9 + 6); seen.append(ctx.get(d.manual))
        await pulse(ctx, d.ctl_stb, d.ctl_run, 1, d.ctl_own, 0)                   # run without own
        await ctx.tick(); seen.append((ctx.get(d.refused), ctx.get(d.run)))
        await pulse(ctx, d.bad_stb); await ctx.tick(); seen.append(ctx.get(d.refused))
    d, edges = run(body)
    assert seen == [(1, N), (0, 5), 0, (1, 0), 1]
    assert [e[0] for e in edges] == ["u"] * 3


def test_own_waits_for_the_restore_and_a_chip_reset_clears():
    seen = []

    async def body(ctx, d):
        await start(ctx, d)
        ctx.set(d.act, 1); await ctx.tick().repeat(40); ctx.set(d.act, 0)
        await pulse(ctx, d.ctl_stb, d.ctl_run, 0, d.ctl_own, 0)                   # released while stepped down
        await ctx.tick().repeat(3); seen.append((ctx.get(d.own), ctx.get(d.down)))
        await ctx.tick().repeat((HOLD << 6) + N * (2 * W + 1) + 8); seen.append((ctx.get(d.own), ctx.get(d.down)))
        await start(ctx, d)
        ctx.set(d.act, 1); await ctx.tick().repeat(40)
        ctx.set(d.resetb, 0); await ctx.tick().repeat(2); ctx.set(d.resetb, 1); ctx.set(d.act, 0); await ctx.tick()
        seen.append((ctx.get(d.own), ctx.get(d.down), ctx.get(d.run), ctx.get(d.pins)))
    d, edges = run(body)
    assert seen[0][0] == 1 and seen[1] == (0, 0) and seen[2] == (0, 0, 0, 0)


def test_optional_source_counts_only_when_enabled():
    async def body(ctx, d):
        await start(ctx, d)
        ctx.set(d.act_opt, 1); await ctx.tick().repeat(60)
        assert ctx.get(d.down) == 0
        await pulse(ctx, d.ctl_stb, d.ctl_opt, 1); await ctx.tick().repeat(60)
        assert ctx.get(d.down) == N
    run(body)
