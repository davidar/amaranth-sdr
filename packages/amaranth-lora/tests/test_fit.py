# SPDX-License-Identifier: MIT
"""fit.SlowRx under a clock enable and fit.TxPlayer, in simulation."""

import numpy as np
from amaranth.hdl import EnableInserter, Module, Mux, Signal, signed
from amaranth.sim import Simulator

from amaranth_lora import fixed, model
from amaranth_lora.gateware.fit import SlowRx, TxPlayer, multicycle_xdc
from rxsim import run_rx
from test_lorarx import synth

DIV = 3


def run_slow(xi, xq, sf, sf_max, gap):
    """The samples one every ``gap`` clocks through a holding register into SlowRx, enabled one clock in DIV."""
    m = Module()
    ce = Signal(); n = Signal(range(DIV)); fresh = Signal()
    m.d.sync += [n.eq(Mux(n == DIV - 1, 0, n + 1)), ce.eq(n == 0), fresh.eq(ce)]
    rx = SlowRx(sf_max=sf_max)
    m.submodules.rxs = EnableInserter(ce)(rx)
    s_i = Signal(signed(16)); s_q = Signal(signed(16)); s_stb = Signal()
    pend = Signal(); h_i = Signal(signed(16)); h_q = Signal(signed(16))
    with m.If(s_stb):
        m.d.sync += [pend.eq(1), h_i.eq(s_i), h_q.eq(s_q)]
    with m.Elif(ce):
        m.d.sync += pend.eq(0)
    m.d.comb += [rx.i_in.eq(h_i), rx.q_in.eq(h_q), rx.valid.eq(pend), rx.sf.eq(sf)]
    sim = Simulator(m); sim.add_clock(1e-8)
    frames, cur = [], None

    async def drive(ctx):
        for a, b in zip(xi, xq):
            ctx.set(s_i, int(a)); ctx.set(s_q, int(b)); ctx.set(s_stb, 1)
            await ctx.tick()
            ctx.set(s_stb, 0)
            await ctx.tick().repeat(gap - 1)
        await ctx.tick().repeat(80 * gap << sf)

    async def watch(ctx):
        nonlocal cur
        async for _c, _r, f, fs, hok, stb, d, eof, ok, cwe in ctx.tick().sample(
                fresh, rx.frame_stb, rx.hdr_ok, rx.stb, rx.data, rx.eof, rx.crc_ok, rx.cw_errors):
            if not f: continue
            if fs: cur = dict(hdr_ok=hok, bytes=b"")
            if stb: cur["bytes"] += bytes([d])
            if eof: cur.update(crc_ok=ok, cw_errors=cwe); frames.append(cur)

    sim.add_testbench(drive); sim.add_testbench(watch, background=True); sim.run()
    return frames


def test_slow_rx_gives_the_plain_receivers_frame():
    p, i, q = synth(7, 1)
    plain = run_rx(i, q, 7, sf_max=7)
    slow = run_slow(i, q, 7, sf_max=7, gap=8 * DIV)            # LoraRx's 8 clocks a sample, times the enable
    assert len(plain) == 1 and len(slow) == 1
    assert slow[0]["bytes"] == plain[0]["bytes"] == p and slow[0]["crc_ok"]
    assert slow[0]["cw_errors"] == plain[0]["cw_errors"]


def test_multicycle_text():
    t = multicycle_xdc("*lora/rxs/*", 3).splitlines()
    assert t[0].startswith("set_multicycle_path 3 -setup") and t[1].startswith("set_multicycle_path 2 -hold")
    assert all("NAME =~ *lora/rxs/* && IS_SEQUENTIAL" in x for x in t)


def play(payload, sf, hold, kill_at=None, os_log=3, n_clk=None):
    dut = TxPlayer(sf_max=7, os_log=os_log)
    sim = Simulator(dut); sim.add_clock(1e-8)
    out, flags = [], []

    async def bench(ctx):
        for a, b in enumerate(payload):
            ctx.set(dut.tx.wr_addr, a); ctx.set(dut.tx.wr_data, b); ctx.set(dut.tx.wr_en, 1)
            await ctx.tick()
        ctx.set(dut.tx.wr_en, 0); ctx.set(dut.tx.sf, sf); ctx.set(dut.tx.length, len(payload))
        ctx.set(dut.hold, hold); ctx.set(dut.step, 65536 // hold)
        ctx.set(dut.start, 1); await ctx.tick(); ctx.set(dut.start, 0)
        t = 0
        while n_clk is None or t < n_clk:
            if kill_at is not None: ctx.set(dut.kill, kill_at <= t < kill_at + 4)
            await ctx.tick(); t += 1
            if ctx.get(dut.stb): out.append((t, ctx.get(dut.i), ctx.get(dut.q)))
            flags.append((ctx.get(dut.busy), ctx.get(dut.air)))
            if ctx.get(dut.done): break
            assert t < 4_000_000
    sim.add_testbench(bench); sim.run()
    return out, flags


def test_player_sends_a_frame_without_a_gap_at_constant_envelope():
    pay = b"fit"
    sf, hold, os_log = 7, 3, 3
    out, flags = play(pay, sf, hold)
    t = np.array([a for a, _i, _q in out]); mag = np.hypot([i for _t, i, _q in out], [q for _t, _i, q in out])
    assert (np.diff(t) == 2).all()
    ref_i, _ref_q = fixed.tx_samples(model.encode(pay, sf, 1), sf, os_log=os_log)
    assert abs(len(t) - hold * len(ref_i)) <= 2 * hold          # the ramp down is one more line
    body = mag[4 * hold:-4 * hold]
    assert body.min() > 0.9 * body.max() and body.max() < 2060
    assert mag[0] < 0.5 * body.max() and mag[-1] < 0.5 * body.max()      # ramps from and to 0
    assert flags[-1] == (0, 0)


def test_kill_stops_the_player_at_once():
    out, flags = play(b"killed", 7, 3, kill_at=3000, n_clk=4000)
    assert out and max(t for t, _i, _q in out) <= 3001
    assert flags[-1] == (0, 0)
