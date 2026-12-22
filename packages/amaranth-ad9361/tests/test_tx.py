# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""amaranth_ad9361.tx: HostWdt, IqGuard and TxRate in Amaranth's simulator, against docs/TX.md."""
import math

import pytest
from amaranth.hdl import ClockDomain, Elaboratable, Module
from amaranth.sim import Simulator

from amaranth_ad9361.tx import (HostWdt, IqGuard, TxRate, hostwdt_units, TX_RATES, TX_TAIL, IQG_LEN_SHIFT,
                                IQG_LEN_DEFAULT, IQG_IDLE_SHIFT, IQG_IDLE_DEFAULT, IQG_HOLD_CLOCKS, IQG_WINDOW_LOG2,
                                HOSTWDT_UNIT_LOG2)


def run(dut, bench, domain="sync"):
    sim = Simulator(dut)
    sim.add_clock(1e-8, domain=domain)
    sim.add_testbench(bench)
    sim.run()


# ---------------------------------------------------------------------------------------------------- HostWdt
def wdt_bench(w, script):
    """script(ctx, step, out) with step(n=1, **sets): set the inputs (strobes for one clock), tick; `out` collects the
    outputs after every clock."""
    out = []

    async def bench(ctx):
        async def step(n=1, **sets):
            for k, v in sets.items(): ctx.set(getattr(w, k), v)
            for _ in range(n):
                await ctx.tick()
                out.append(dict(tripped=ctx.get(w.tripped), ev=ctx.get(w.ev), trips=ctx.get(w.trips)))
                for k in ("feed", "load"):
                    if k in sets: ctx.set(getattr(w, k), 0)
            return out[-1]
        await script(ctx, step, out)

    run(w, bench)
    return out


@pytest.mark.parametrize("t", [1, 2, 5])
def test_hostwdt_trips_exactly_timeout_units_after_the_last_feed(t):
    w = HostWdt(unit_log2=3)
    out = wdt_bench(w, lambda ctx, step, out: _feed_then_wait(step, t, 8 * t + 10))
    first = next(i for i, o in enumerate(out) if o["tripped"])
    assert first == 8 * t                       # edge 0 took the feed; the trip is set by edge 8t
    assert sum(o["ev"] for o in out) == 1 and out[first]["ev"] and out[-1]["trips"] == 1


async def _feed_then_wait(step, t, n):
    await step(timeout=t, feed=1)
    await step(n)


def test_hostwdt_feeds_hold_it_off_and_a_feed_does_not_clear_a_trip():
    w = HostWdt(unit_log2=2)

    async def script(ctx, step, out):
        await step(timeout=3, load=1)
        for _ in range(20):                     # a feed every 10 clocks, under the 12-clock timeout
            await step(9); await step(feed=1)
        assert not any(o["tripped"] for o in out)
        await step(30)                          # silence: trips
        assert out[-1]["tripped"]
        await step(feed=1); await step(20)      # feeds after the trip leave it latched
        assert out[-1]["tripped"] and out[-1]["trips"] == 1
        await step(load=1); await step(5)       # only a load clears it
        assert not out[-1]["tripped"]

    wdt_bench(w, script)


def test_hostwdt_off_never_trips_and_off_does_not_clear_a_trip():
    w = HostWdt(unit_log2=1)

    async def script(ctx, step, out):
        await step(timeout=0, load=1); await step(200)
        assert not any(o["tripped"] for o in out)
        await step(timeout=1, load=1); await step(4)
        assert out[-1]["tripped"]
        await step(timeout=0); await step(10)
        assert out[-1]["tripped"]               # turning it off does not clear a latched trip

    wdt_bench(w, script)


def test_hostwdt_lowering_the_timeout_trips_at_the_next_unit_boundary():
    w = HostWdt(unit_log2=2)

    async def script(ctx, step, out):
        await step(timeout=10, load=1)
        await step(13)                          # 3 units counted (edge 12) and one clock into the 4th
        assert not out[-1]["tripped"]
        await step(timeout=2)
        n = 1
        while not out[-1]["tripped"]:
            await step(); n += 1
        assert n == 3                           # the next boundary (edge 16)

    wdt_bench(w, script)


def test_hostwdt_trip_counter_wraps():
    w = HostWdt(unit_log2=1, count_bits=2)

    async def script(ctx, step, out):
        for _ in range(5):
            await step(timeout=1, load=1); await step(4)
        assert out[-1]["trips"] == 5 % 4

    wdt_bench(w, script)


def test_hostwdt_units():
    assert hostwdt_units(0, 100e6) == 0 and hostwdt_units(None, 100e6) == 0
    assert hostwdt_units(2.0, 100e6) == 191                 # 191 x 2**20 / 100 MHz = 2.003 s, rounded up
    assert hostwdt_units(1e-9, 100e6) == 1
    assert hostwdt_units(2.0, 100e6) * (1 << HOSTWDT_UNIT_LOG2) / 100e6 >= 2.0
    assert hostwdt_units(1.0, 1e6, unit_log2=10, timeout_bits=10) == 977
    with pytest.raises(ValueError):
        hostwdt_units(700.0, 100e6)                          # past 65535 x 10.49 ms
    with pytest.raises(ValueError):
        hostwdt_units(2.0, 1e6, unit_log2=10, timeout_bits=10)


def test_hostwdt_parameters():
    w = HostWdt(unit_log2=4, timeout_bits=5, count_bits=3)
    assert (len(w.timeout), len(w.trips)) == (5, 3)
    for bad in (dict(unit_log2=0), dict(timeout_bits=0), dict(count_bits=-1), dict(unit_log2=1.5)):
        with pytest.raises(ValueError):
            HostWdt(**bad)


# ---------------------------------------------------------------------------------------------------- IqGuard
# small units: burst limit len_lim x 16 clocks, starvation idle_lim x 4, hold 64, window 4096
G_KW = dict(len_shift=4, idle_shift=2, hold_clocks=64, window_log2=12, len_default=8, idle_default=4)


def guard_run(g, levels, n, len_lim=0, idle_lim=0):
    """levels(k, hold) -> (busy, starved, chain) for clock k given the guard's hold on the clock before."""
    out = []

    async def bench(ctx):
        ctx.set(g.len_lim, len_lim); ctx.set(g.idle_lim, idle_lim)
        hold = 0
        for k in range(n):
            b, s, c = levels(k, hold)
            ctx.set(g.busy, b); ctx.set(g.starved, s); ctx.set(g.chain, c)
            await ctx.tick()
            hold = ctx.get(g.hold)
            out.append(dict(k=k, chain=c, busy=b, cut=ctx.get(g.cut), duty=ctx.get(g.duty_block), hold=hold,
                            ev_len=ctx.get(g.ev_len), ev_idle=ctx.get(g.ev_idle), ev_duty=ctx.get(g.ev_duty)))

    run(g, bench)
    return out


@pytest.mark.parametrize("len_lim,limit", [(0, 8 * 16), (3, 3 * 16), (1, 16)])
def test_iqguard_length_cut_timing(len_lim, limit):
    g = IqGuard(**G_KW)
    out = guard_run(g, lambda k, h: (1, 0, 1), limit + 10, len_lim=len_lim)
    first = next(o["k"] for o in out if o["cut"])
    assert first == limit                       # set by the (limit + 1)-th edge with chain high
    assert sum(o["ev_len"] for o in out) == 1 and sum(o["ev_idle"] for o in out) == 0


def test_iqguard_short_key_downs_are_left_alone():
    g = IqGuard(**G_KW)
    out = guard_run(g, lambda k, h: (1, 0, 1) if k % 100 < 48 else (0, 0, 0), 1000, len_lim=3)   # 48 = the limit
    assert not any(o["cut"] for o in out)


@pytest.mark.parametrize("idle_lim,limit", [(0, 4 * 4), (6, 6 * 4)])
def test_iqguard_starvation_cut_timing(idle_lim, limit):
    g = IqGuard(**G_KW)
    out = guard_run(g, lambda k, h: (1, int(k >= 10), 1), 10 + limit + 10, idle_lim=idle_lim)
    first = next(o["k"] for o in out if o["cut"])
    assert first == 10 + limit
    assert sum(o["ev_idle"] for o in out) == 1 and sum(o["ev_len"] for o in out) == 0


def test_iqguard_starvation_counts_only_inside_a_burst():
    g = IqGuard(**G_KW)
    out = guard_run(g, lambda k, h: (0, 1, 0), 500)
    assert not any(o["cut"] for o in out)


def test_iqguard_both_on_one_clock_reports_length():
    g = IqGuard(**G_KW)            # starvation limit 16 from clock 0, length limit 16 from clock 0
    out = guard_run(g, lambda k, h: (1, 1, 1), 40, len_lim=1, idle_lim=4)
    assert sum(o["ev_len"] for o in out) == 1 and sum(o["ev_idle"] for o in out) == 0


def test_iqguard_hold_lasts_at_least_hold_clocks_then_until_the_burst_is_down():
    g = IqGuard(**G_KW)
    # a source that ends its burst 20 clocks after the cut: hold is the 64-clock minimum
    st = {}

    def drop_after_cut(k, h):
        if h and "cut" not in st: st["cut"] = k
        return (0, 0, 0) if "cut" in st and k >= st["cut"] + 20 else (1, 0, 1)
    out = guard_run(g, drop_after_cut, 300, len_lim=1)
    held = [o["k"] for o in out if o["hold"]]
    assert held[-1] - held[0] + 1 == 64 + 1      # cut set at the edge that tripped, cleared hold_clocks + 1 later
    # a source that keeps its burst open stays cut
    g = IqGuard(**G_KW)
    out = guard_run(g, lambda k, h: (1, 0, 1), 1000, len_lim=1)
    assert all(o["cut"] for o in out[20:]) and sum(o["ev_len"] for o in out) == 1


def test_iqguard_duty_ceiling():
    g = IqGuard(**G_KW)            # window 4096: at most 2048 key-down clocks
    out = guard_run(g, lambda k, h: (1, 0, 1) if k % 100 < 90 else (0, 0, 0), 4096 + 200, len_lim=8)
    win = out[:4096]
    on = sum(1 for o in win if o["chain"] and not o["hold"])
    assert 2048 <= on <= 2049
    assert sum(o["ev_duty"] for o in win) == 1 and not any(o["ev_len"] for o in out)
    assert not out[4096 + 10]["duty"]             # the next window starts unblocked


def test_iqguard_parameters_and_widths():
    g = IqGuard(len_bits=10, idle_bits=6, len_default=5, idle_default=7)
    assert (len(g.len_lim), len(g.idle_lim)) == (10, 6)
    assert (g.len_shift, g.idle_shift, g.hold_clocks, g.window_log2) == (IQG_LEN_SHIFT, IQG_IDLE_SHIFT,
                                                                        IQG_HOLD_CLOCKS, IQG_WINDOW_LOG2)
    assert (IqGuard().len_default, IqGuard().idle_default) == (IQG_LEN_DEFAULT, IQG_IDLE_DEFAULT)
    for bad in (dict(len_default=0), dict(len_bits=8, len_default=256), dict(idle_default=256),
                dict(window_log2=1), dict(hold_clocks=-1), dict(len_shift=1.0)):
        with pytest.raises(ValueError):
            IqGuard(**bad)


# ---------------------------------------------------------------------------------------------------- TxRate
class _RateTop(Elaboratable):
    def __init__(self, **kw):
        self.dut = TxRate(**kw)

    def elaborate(self, platform):
        m = Module()
        m.domains.radio = ClockDomain("radio")
        m.submodules.dut = self.dut
        return m


def rate_run(sel, samples, n, start=5, **kw):
    """A source that offers `samples` as one burst from clock `start`, moving on at each `adv`."""
    pytest.importorskip("amaranth_dsp")
    top = _RateTop(**kw); r = top.dut
    out = []

    async def bench(ctx):
        ctx.set(r.sel, sel)
        k = 0; idx = None
        for t in range(n):
            if t == start: idx = 0
            on = idx is not None and idx < len(samples)
            ctx.set(r.tx_active, on); ctx.set(r.tx_stb, on)
            ctx.set(r.tx_i, samples[idx][0] if on else 0); ctx.set(r.tx_q, samples[idx][1] if on else 0)
            adv = ctx.get(r.adv)
            out.append(dict(t=t, use=ctx.get(r.use), i=ctx.get(r.dac_i), q=ctx.get(r.dac_q), active=ctx.get(r.active),
                            adv=adv, on=on))
            await ctx.tick("radio")
            if on and adv: idx += 1

    sim = Simulator(top)
    sim.add_clock(1 / 60e6, domain="radio")
    sim.add_testbench(bench)
    sim.run()
    return out


def test_txrate_raw_is_straight_through_with_the_top_bits():
    samples = [(k << 4, -k << 4) for k in range(1, 21)]
    out = rate_run(TX_RATES.index(1), samples, 100, tail_clocks=10)
    used = [(o["i"], o["q"]) for o in out if o["use"]]
    assert used == [(k, -k) for k in range(1, 21)]
    assert all(o["adv"] for o in out)
    act = [o["t"] for o in out if o["active"]]
    assert act[0] == 5 and act[-1] == 5 + 20 - 1 + 10     # the burst, then exactly tail_clocks more


def test_txrate_ratio_paces_the_burst_and_interpolates():
    """Ratio 16: a 40-sample tone lasts 640 clocks, the DAC carries it at 1/16 of its frequency at unity gain, and
    `use` covers the burst plus the tail."""
    n, amp = 40, 1000
    samples = [(int(round(amp * 16 * math.cos(2 * math.pi * k / 10))),
                int(round(amp * 16 * math.sin(2 * math.pi * k / 10)))) for k in range(n)]
    out = rate_run(TX_RATES.index(16), samples, 1400, tail_clocks=TX_TAIL)
    takes = [o["t"] for o in out if o["on"] and o["adv"]]
    assert len(takes) == n and 15 * (n - 1) <= takes[-1] - takes[0] <= 17 * (n - 1)
    assert all(o["use"] == o["active"] for o in out)
    mid = [o for o in out if takes[0] + 200 <= o["t"] < takes[0] + 500]
    mag = [math.hypot(o["i"], o["q"]) for o in mid]
    assert 0.8 * amp < sum(mag) / len(mag) < 1.2 * amp
    # phase advances 2 pi / 160 per clock
    ph = [math.atan2(o["q"], o["i"]) for o in mid]
    d = [(b - a + math.pi) % (2 * math.pi) - math.pi for a, b in zip(ph, ph[1:])]
    assert abs(sum(d) / len(d) - 2 * math.pi / 160) < 0.01


def test_txrate_unselected_interpolators_stay_quiet():
    samples = [(16000, 0)] * 50
    out = rate_run(TX_RATES.index(1), samples, 200, tail_clocks=0)
    assert all(not o["use"] for o in out if not o["on"])


def test_txrate_parameters():
    pytest.importorskip("amaranth_dsp")
    r = TxRate(rates=(1, 2), tail_clocks=7, in_bits=14, out_bits=10, domain="dac")
    assert (len(r.tx_i), len(r.dac_i), len(r.sel)) == (14, 10, 1)
    for bad in (dict(rates=()), dict(rates=(0,)), dict(tail_clocks=-1), dict(in_bits=12, out_bits=14)):
        with pytest.raises(ValueError):
            TxRate(**bad)
