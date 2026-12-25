# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""amaranth_ad9361.gpio.GpioAtr: state selection, kill, swap and the transmit permit (docs/CONTROL.md section 2)."""
import itertools

import pytest
from amaranth.hdl import ClockDomain, Elaboratable, Module
from amaranth.sim import Simulator

from amaranth_ad9361.gpio import GpioAtr, ATR_HOLD, ATR_RX_ON, ATR_MANUAL_ON, ATR_FROM_PHY, ATR_FROM_TXIQ

IDLE, RX, TX, FDX, MAN = 0x0101, 0x8282, 0x8484, 0x8888, 0x9090
MASK = 0x8080


class Top(Elaboratable):
    def __init__(self, **kw):
        self.dut = GpioAtr(**kw)

    def elaborate(self, platform):
        m = Module()
        m.domains.sync = ClockDomain("sync")
        m.submodules.dut = self.dut
        return m


def model(ctl, phy, iq, kill, permit=None, swap=0):
    """The value GpioAtr should drive: (fe0, fe1). permit = (phy, iq, hold) or None (no permit built)."""
    pp, pi, ho = permit if permit is not None else (1, 1, 1)
    tx = ((ctl & ATR_HOLD and ho) or (ctl & ATR_FROM_PHY and phy and pp) or (ctl & ATR_FROM_TXIQ and iq and pi)) \
        and not kill
    rx = ctl & ATR_RX_ON
    te = True
    if ctl & ATR_MANUAL_ON and not kill: v, te = MAN, bool(ho)
    elif tx and rx: v = FDX
    elif tx: v = TX
    elif rx: v, te = RX, False
    else: v, te = IDLE, False
    if permit is not None and not te: v &= ~MASK
    lo, hi = v & 0xFF, v >> 8
    return (hi, lo) if swap else (lo, hi)


@pytest.mark.parametrize("permit", [False, True])
def test_every_input_combination(permit):
    top = Top(permit=permit, tx_en_mask=MASK if permit else None); d = top.dut
    sim = Simulator(top); sim.add_clock(1e-8)
    bad = []

    async def bench(ctx):
        for p, v in (("idle", IDLE), ("rx", RX), ("tx", TX), ("fdx", FDX), ("manual", MAN)):
            ctx.set(getattr(d, p), v)
        perms = list(itertools.product((0, 1), repeat=3)) if permit else [None]
        for ctl, phy, iq, kill, swap, pm in itertools.product(range(32), (0, 1), (0, 1), (0, 1), (0, 1), perms):
            ctx.set(d.ctl, ctl); ctx.set(d.phy_active, phy); ctx.set(d.txiq_active, iq); ctx.set(d.kill, kill)
            ctx.set(d.swap, swap)
            if pm is not None:
                ctx.set(d.permit_phy, pm[0]); ctx.set(d.permit_iq, pm[1]); ctx.set(d.hold_ok, pm[2])
            await ctx.tick()
            got = (ctx.get(d.fe0), ctx.get(d.fe1))
            want = model(ctl, phy, iq, kill, pm, swap)
            if got != want: bad.append((ctl, phy, iq, kill, swap, pm, got, want))

    sim.add_testbench(bench)
    sim.run()
    assert not bad, bad[:5]


def test_permit_needs_the_mask():
    with pytest.raises(ValueError):
        GpioAtr(permit=True)
