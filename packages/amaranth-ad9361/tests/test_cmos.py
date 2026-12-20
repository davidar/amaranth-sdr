# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""Tests for amaranth_ad9361.cmos (behaviour: docs/SPEC.md).

The Xilinx primitives are not simulated here (bench/sim-cmos.sh runs the Verilog benches with Vivado's unisim models
where they are installed); these tests cover the generated module's ports and the io-domain logic (CmosCore,
FrameTrack) with Python models of the IDDR and of the ODDR -> pad -> capture loop.
"""

import re

from amaranth.hdl import ClockDomain, ClockSignal, Module, ResetSignal, Signal
from amaranth.sim import Simulator

from amaranth_ad9361.cmos import CmosCore as AdioCore, CORE_PORTS, FrameTrack, FLAT_PORTS as PORTS, generate


def _module_ports(text, name):
    head = re.search(rf"module {name}\s*\((.*?)\);", text, re.S)
    assert head, f"module {name} not found"
    return {n.strip().lstrip("\\") for n in head.group(1).split(",")}   # `tri` is escaped (keyword)


def test_generated_ports(tmp_path):
    path = generate(tmp_path / "ad9361_cmos.v", "ad9361_cmos", tmp_path / "ad9361_cmos_core.v")
    text = open(path).read()
    assert len(PORTS) == 31
    assert _module_ports(text, "ad9361_cmos") == set(PORTS)
    core = (tmp_path / "ad9361_cmos_core.v").read_text()
    assert _module_ports(core, "ad9361_cmos_core") == set(CORE_PORTS)
    for prim in ("BUFG", "IDDR", "ODDR", "IOBUF"):
        assert not re.search(rf"\b{prim}\b", core), prim
    for name, w in {"rx_q1": 12, "rx_q2": 12, "rx_q1_out": 12, "od1": 14, "od2": 14, "pad": 14, "run_cmp_g": 32}.items():
        assert re.search(rf"(input|output)\s+(wire\s+|reg\s+)?\[{w - 1}:0\]\s+{name};", core), name
    assert re.search(r"output\s+(wire\s+|reg\s+)?\\tri\s*;", core)
    widths = {"rx_i0": 12, "rx_q1": 12, "tx_i1": 12, "rx_data": 12, "tx_data": 12, "rx_frame_q": 2, "tx_pad": 14,
              "run_lane": 14, "run_cmp_g": 32, "run_mis_g": 32}
    for name, w in widths.items():
        assert re.search(rf"(input|output|inout)\s+(wire\s+|reg\s+)?\[{w - 1}:0\]\s+{name};", text), name
    assert re.search(r"inout\s+(wire\s+)?tx_clk;", text)
    for prim in ("BUFG ", "BUFGCE ", "IDDR ", "ODDR ", "IOBUF "):
        assert prim in text, prim
    assert "ASYNC_REG" in text


def _sim(top, domain="io"):
    m = Module()
    m.domains += ClockDomain(domain)
    m.submodules.dut = top
    if isinstance(top, AdioCore):                     # the core takes its clock and reset as ports
        m.d.comb += [top.clk.eq(ClockSignal(domain)), top.rst.eq(ResetSignal(domain))]
    sim = Simulator(m)
    sim.add_clock(16e-9, domain=domain)
    return sim


def test_frame_track():
    ft = FrameTrack("io")
    top = Module()
    top.submodules.ft = ft
    ce = Signal(init=1)                              # the radio-CE register as AdioCore drives it in two-channel mode
    top.d.io += ce.eq(~ft.first)
    top.d.comb += ft.ce.eq(ce)
    # (frame level, expected first) per period
    seq = [(1, 1), (0, 0), (1, 1), (0, 0),          # alternating: kind follows the level
           (0, 1), (0, 0), (0, 1), (0, 0),          # stuck low: free-runs
           (1, 1), (0, 0), (1, 1),                  # alternates again, same phase
           (1, 0), (1, 1), (1, 0),                  # stuck high: free-runs
           (1, 1), (0, 0), (1, 1), (0, 0)]          # alternates again: kind = level
    got = []

    async def tb(ctx):
        for f, _ in seq:
            ctx.set(ft.frame, f)
            got.append(ctx.get(ft.first))
            await ctx.tick("io")

    sim = _sim(top)
    sim.add_testbench(tb)
    sim.run()
    assert got == [e for _, e in seq]


def _rx_feed(ctx, core, i, q, f):
    """Set the IDDR outputs for one period: Q2 = I, Q1 = Q and the frame level."""
    ctx.set(core.rx_q2, i)
    ctx.set(core.rx_q1, q)
    ctx.set(core.frame_q1, f)


def test_rx_two_channel_and_radio_ce():
    core = AdioCore()
    log = []

    async def tb(ctx):
        ctx.set(core.mimo, 1)
        for n in range(80):
            ch1 = n % 2 == 0
            v = ((n // 2) << 1) | (1 if ch1 else 0)
            _rx_feed(ctx, core, v, ~v & 0xFFF, 1 if ch1 else 0)
            await ctx.tick("io")
            log.append((ctx.get(core.rx_stb), ctx.get(core.radio_ce), ctx.get(core.rx_i0), ctx.get(core.rx_q0),
                        ctx.get(core.rx_i1), ctx.get(core.rx_q1_out), ctx.get(core.tx_stb)))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    tail = log[10:]
    stbs = [r[0] for r in tail]
    assert stbs == [stbs[0], 1 - stbs[0]] * (len(stbs) // 2)       # every second period
    last = None
    for stb, ce, i0, q0, i1, q1, txs in tail:
        assert ce == stb and txs == stb
        if stb:
            assert i0 & 1 == 0 and i1 & 1 == 1 and i0 >> 1 == i1 >> 1
            assert q0 == ~i0 & 0xFFF and q1 == ~i1 & 0xFFF
            if last is not None:
                assert i0 >> 1 == (last >> 1) + 1
            last = i0


def test_rx_one_channel():
    core = AdioCore()
    log = []

    async def tb(ctx):
        for n in range(40):
            _rx_feed(ctx, core, n, ~n & 0xFFF, 1)
            await ctx.tick("io")
            log.append((ctx.get(core.rx_stb), ctx.get(core.radio_ce), ctx.get(core.rx_i0), ctx.get(core.rx_i1)))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    for k, (stb, ce, i0, i1) in enumerate(log[6:]):
        assert stb == 1 and ce == 1 and i0 == i1
    assert [r[2] for r in log[6:12]] == list(range(log[6][2], log[6][2] + 6))


def _comparator_run(delay, fight_lane=None, periods=600):
    """ODDR/pad/capture loop model: `delay` picks what the capture at edge E sees: "l1" = l(E-1) (no loop delay),
    "h1" = h(E-1) (between half a period and a period). The window is fixed by docs/SPEC.md section 6 ("The window, exactly")."""
    core = AdioCore()
    out = {}

    async def tb(ctx):
        ctx.set(core.mimo, 1)
        ctx.set(core.pins_oe, 1)
        hist = []                       # (h, l) taken by the ODDRs at successive edges
        for n in range(periods):
            ch1 = n % 2 == 0
            v = ((n // 2) << 1) | (1 if ch1 else 0)
            _rx_feed(ctx, core, v, ~v & 0xFFF, 1 if ch1 else 0)
            m = n // 2
            ctx.set(core.tx_i0, (m * 7) & 0xFFF)
            ctx.set(core.tx_q0, ~(m * 7) & 0xFFF)
            ctx.set(core.tx_i1, (m * 13 + 5) & 0xFFF)
            ctx.set(core.tx_q1, (m * 3) & 0xFFF)
            tri = ctx.get(core.tri)
            if len(hist) >= 2 and not tri:
                pick = {"l1": hist[-1][1], "h1": hist[-1][0]}[delay]
            else:
                pick = 0
            if fight_lane is not None:
                pick &= ~(1 << fight_lane)
            ctx.set(core.pad, pick)
            hist.append((ctx.get(core.od1), ctx.get(core.od2)))   # taken by the ODDRs at this edge
            await ctx.tick("io")
        out["cmp"] = _ungray(ctx.get(core.run_cmp_g))
        out["mis"] = _ungray(ctx.get(core.run_mis_g))
        out["lane"] = ctx.get(core.run_lane)
        ctx.set(core.pins_clear, 1)
        await ctx.tick("io").repeat(5)
        out["after_clear"] = (ctx.get(core.run_cmp_g), ctx.get(core.run_mis_g), ctx.get(core.run_lane))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    return out


def _ungray(g):
    b = 0
    while g:
        b ^= g
        g >>= 1
    return b


def test_comparator_delay_independent():
    for delay in ("l1", "h1"):
        r = _comparator_run(delay)
        assert r["cmp"] > 100, (delay, r)
        assert r["mis"] == 0 and r["lane"] == 0, (delay, r)
        assert r["after_clear"] == (0, 0, 0)


def test_comparator_names_fought_lane():
    for delay in ("l1", "h1"):
        r = _comparator_run(delay, fight_lane=3)
        assert r["lane"] == 1 << 3, (delay, r)
        assert r["mis"] > 0


def test_pins_off_by_default():
    core = AdioCore()
    seen = []

    async def tb(ctx):
        for _ in range(5):
            await ctx.tick("io")
            seen.append((ctx.get(core.tri), ctx.get(core.pins_oe_q)))
        ctx.set(core.pins_oe, 1)
        await ctx.tick("io").repeat(4)
        seen.append((ctx.get(core.tri), ctx.get(core.pins_oe_q)))
        ctx.set(core.pins_test, 1)
        ctx.set(core.pins_level, 1)
        await ctx.tick("io").repeat(4)
        seen.append((ctx.get(core.od1), ctx.get(core.od2)))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    assert all(s == (1, 0) for s in seen[:5])
    assert seen[5] == (0, 1)
    assert seen[6] == (0x3FFF, 0x3FFF)


def test_latency():
    """docs/SPEC.md "Latency": the IDDR outputs present after edge k are on rx_* after edge k+1 (one-channel: every
    period); a tx_* sample taken at edge k is on drv_hi/drv_lo (the ODDR inputs, taken at edge k+1) right after k."""
    core = AdioCore()
    got = {}

    async def tb(ctx):
        await ctx.tick("io").repeat(4)
        _rx_feed(ctx, core, 0x123, 0xEDC, 1)                  # IDDR outputs after edge k
        ctx.set(core.tx_i0, 0x456)
        ctx.set(core.tx_q0, 0xBA9)
        await ctx.tick("io")                                  # edge k+1
        got["rx"] = (ctx.get(core.rx_i0), ctx.get(core.rx_q0))
        got["drv"] = (ctx.get(core.od1) & 0xFFF, ctx.get(core.od2) & 0xFFF)

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    assert got["rx"] == (0x123, 0xEDC)
    assert got["drv"] == (0x456, 0xBA9)


def test_switch_off_names_nothing():
    """Spec 6 "Enable window, precisely": the period in which the outputs go off (pads fall to the pull-downs while
    the drive history still holds data) must not count."""
    core = AdioCore()
    out = {}

    async def tb(ctx):
        ctx.set(core.mimo, 1)
        ctx.set(core.pins_oe, 1)
        hist = []
        for n in range(400):
            ch1 = n % 2 == 0
            v = ((n // 2) << 1) | (1 if ch1 else 0)
            _rx_feed(ctx, core, v, ~v & 0xFFF, 1 if ch1 else 0)
            m = n // 2
            ctx.set(core.tx_i0, (m * 7) & 0xFFF)
            ctx.set(core.tx_q0, ~(m * 7) & 0xFFF)
            ctx.set(core.tx_i1, (m * 13 + 5) & 0xFFF)
            ctx.set(core.tx_q1, (m * 3) & 0xFFF)
            if n == 300:
                ctx.set(core.pins_oe, 0)
            # zero loop delay; the pads read the pull-downs (0) whenever the tristate register is off
            ctx.set(core.pad, hist[-1][1] if hist and not ctx.get(core.tri) else 0)
            hist.append((ctx.get(core.od1), ctx.get(core.od2)))
            await ctx.tick("io")
        out["cmp"] = _ungray(ctx.get(core.run_cmp_g))
        out["mis"] = _ungray(ctx.get(core.run_mis_g))
        out["lane"] = ctx.get(core.run_lane)

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    assert out["cmp"] > 50 and out["mis"] == 0 and out["lane"] == 0, out


def test_window_exact():
    """Spec 6 "The window, exactly": counters and run_lane update at E+1 for the capture pad(E). A fighter that starts
    after edge F = 19 is first captured at edge 20 (pad(E) = D2(E-1) otherwise) and must be named after edge 21 = F+2,
    not earlier. The lane is driven steadily 1 (test mode), so every capture is eligible."""
    core = AdioCore()
    seen = []

    async def tb(ctx):
        ctx.set(core.pins_oe, 1)
        ctx.set(core.pins_test, 1)
        ctx.set(core.pins_level, 1)
        hist = []
        for n in range(30):
            fight = n >= 20                            # pad as captured at edge n; the fighter shows from edge 20
            pad = hist[-1][1] if hist and not ctx.get(core.tri) else 0
            if fight:
                pad &= ~(1 << 5)
            ctx.set(core.pad, pad)
            hist.append((ctx.get(core.od1), ctx.get(core.od2)))
            await ctx.tick("io")                      # this is edge n
            seen.append(ctx.get(core.run_lane))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    first = next(k for k, v in enumerate(seen) if v)
    assert first == 21 and seen[first] == 1 << 5, seen


def test_steady_frame_first_period_is_first_half():
    """Spec 3 "Exactly": entering two-channel mode with RX_FRAME not changing, the first period is a first half
    (outputs do not update, rx_stb and CE go 0)."""
    core = AdioCore()
    log = []

    async def tb(ctx):
        for n in range(8):                                    # one-channel, frame steady high
            _rx_feed(ctx, core, n, ~n & 0xFFF, 1)
            await ctx.tick("io")
        ctx.set(core.mimo, 1)
        for n in range(8, 16):
            _rx_feed(ctx, core, n, ~n & 0xFFF, 1)             # still steady high
            await ctx.tick("io")
            log.append((ctx.get(core.rx_stb), ctx.get(core.radio_ce)))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    # two edges of synchroniser, then the first two-channel decision is a first half
    k = next(i for i, (stb, _) in enumerate(log) if stb == 0)
    assert log[:k] == [(1, 1)] * k and k == 2
    assert log[k:] == [(0, 0), (1, 1)] * ((len(log) - k) // 2)


def test_reset_follows_one_channel_rule():
    """Spec 3 "Mode synchroniser and reset": under io reset in two-channel mode the data outputs keep loading with
    the one-channel rule; rx_stb is 0 and CE 1."""
    core = AdioCore()
    log = []

    async def tb(ctx):
        ctx.set(core.mimo, 1)
        for n in range(10):
            _rx_feed(ctx, core, n, ~n & 0xFFF, n % 2 == 0)
            await ctx.tick("io")
        ctx.set(core.rst, 1)
        for n in range(10, 16):
            _rx_feed(ctx, core, n, ~n & 0xFFF, n % 2 == 0)
            await ctx.tick("io")
            log.append((n, ctx.get(core.rx_i0), ctx.get(core.rx_i1), ctx.get(core.rx_stb), ctx.get(core.radio_ce)))

    m = Module()
    m.domains += ClockDomain("io")
    m.submodules.dut = core
    m.d.comb += core.clk.eq(ClockSignal("io"))                 # rst driven by the testbench
    sim = Simulator(m)
    sim.add_clock(16e-9, domain="io")
    sim.add_testbench(tb)
    sim.run()
    for n, i0, i1, stb, ce in log[2:]:                          # after the reset has cleared the synchroniser
        assert (i0, i1, stb, ce) == (n, n, 0, 1), log


def test_mode_sync_latency():
    """Spec 3 "Mode synchroniser and reset": flop 1 samples the pin at every edge, flop 2 copies flop 1, and the
    decision at edge E uses flop 2's value after edge E-1, i.e. the pin sampled at edge E-2. Edges are counted from 0
    (the first tick); the pin is 1 only while edge 0 samples it, so edge 2 (and only edge 2) makes a two-channel
    decision (a first half with a steady frame: rx_stb and CE go 0 after edge 2)."""
    core = AdioCore()
    after = []

    async def tb(ctx):
        for e, v in enumerate([1, 0, 0, 0, 0, 0]):
            ctx.set(core.mimo, v)
            ctx.set(core.frame_q1, 1)
            await ctx.tick("io")                        # edge e samples mimo = v
            after.append((ctx.get(core.rx_stb), ctx.get(core.radio_ce)))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    assert after == [(1, 1), (1, 1), (0, 0), (1, 1), (1, 1), (1, 1)], after


def test_tx_frame_second_half_follows_current_mode():
    """Spec "Transmit frame bit timing at a mode change": D1[12] = txf(E), D2[12] = txf(E) & mode(E), with mode(E)
    the second synchroniser flop after edge E (no registered copy)."""
    core = AdioCore()
    bad = []

    async def tb(ctx):
        pins = [0, 0, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0, 1, 1]
        prev = 0
        for e, v in enumerate(pins):
            ctx.set(core.mimo, v)
            ctx.set(core.frame_q1, e % 2 == 0)
            await ctx.tick("io")
            mode = prev                       # flop 2 after edge e = pin sampled at edge e-1
            prev = v
            d1 = (ctx.get(core.od1) >> 12) & 1
            d2 = (ctx.get(core.od2) >> 12) & 1
            if d2 != (d1 & mode):
                bad.append((e, v, mode, d1, d2))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    assert not bad, bad


# ---- the stream component -----------------------------------------------------------------------------------------

def test_component_elaborates_and_maps_channels():
    """Ad9361Cmos elaborates inside a design that uses the radio domain; rx/tx payload fields map to the flat ports by
    chip channel (ch1 = index 1, ch2 = index 0)."""
    from amaranth.back import rtlil
    from amaranth.hdl import Elaboratable, IOPort
    from amaranth.lib import wiring
    from amaranth_ad9361.cmos import Ad9361Cmos

    class Top(Elaboratable):
        def __init__(self):
            self.o = Signal(12)

        def elaborate(self, platform):
            m = Module()
            m.submodules.c = c = Ad9361Cmos(IOPort(1, name="fb"), IOPort(1, name="tf"), IOPort(12, name="td"))
            assert isinstance(c, wiring.Component)
            acc = Signal(12)
            m.d.radio += acc.eq(acc + c.rx.payload.ch1_i)
            m.d.comb += [c.tx.payload.ch2_i.eq(acc), self.o.eq(acc)]
            return m
    t = Top()
    text = rtlil.convert(t, name="t", ports=[t.o])
    assert "BUFGCE" in text and "IDDR" in text


# ---------------------------------------------------------------------------------- board parameters (SPEC section 8)

import pytest


def _chan_ports(core):
    """{chip channel: (rx_i, rx_q, tx_i, tx_q)} for a core's index0_channel."""
    idx0 = (core.rx_i0, core.rx_q0, core.tx_i0, core.tx_q0)
    idx1 = (core.rx_i1, core.rx_q1_out, core.tx_i1, core.tx_q1)
    return {1: idx1, 2: idx0} if core.index0_channel == 2 else {1: idx0, 2: idx1}


@pytest.mark.parametrize("index0_channel", [2, 1])
def test_rx_two_channel_mapping(index0_channel):
    """Channel 1 (the RX_FRAME-high period, odd values here) appears on the ports of the index the parameter gives."""
    core = AdioCore(index0_channel=index0_channel)
    ch = _chan_ports(core)
    log = []

    async def tb(ctx):
        ctx.set(core.mimo, 1)
        for n in range(60):
            first = n % 2 == 0
            v = ((n // 2) << 1) | (1 if first else 0)
            _rx_feed(ctx, core, v, ~v & 0xFFF, 1 if first else 0)
            await ctx.tick("io")
            if ctx.get(core.rx_stb):
                log.append(tuple(ctx.get(s) for s in (ch[1][0], ch[1][1], ch[2][0], ch[2][1])))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    assert len(log) > 20
    for i1, q1, i2, q2 in log[3:]:
        assert i1 & 1 == 1 and i2 & 1 == 0 and i1 >> 1 == i2 >> 1
        assert q1 == ~i1 & 0xFFF and q2 == ~i2 & 0xFFF


@pytest.mark.parametrize("index0_channel", [2, 1])
def test_tx_two_channel_mapping(index0_channel):
    """Two-channel transmit: the TX_FRAME-high period carries chip channel 1's sample, the next one channel 2's,
    both from the same radio-clock sample."""
    core = AdioCore(index0_channel=index0_channel)
    ch = _chan_ports(core)
    periods = []

    async def tb(ctx):
        ctx.set(core.mimo, 1)
        m = 0
        for n in range(80):
            first = n % 2 == 0
            v = ((n // 2) << 1) | (1 if first else 0)
            _rx_feed(ctx, core, v, ~v & 0xFFF, 1 if first else 0)
            if ctx.get(core.tx_stb):                          # the radio logic updates on its clock
                m += 1
            ctx.set(ch[1][2], (m << 1) | 1)
            ctx.set(ch[1][3], ~((m << 1) | 1) & 0xFFF)
            ctx.set(ch[2][2], m << 1)
            ctx.set(ch[2][3], ~(m << 1) & 0xFFF)
            await ctx.tick("io")
            od1, od2 = ctx.get(core.od1), ctx.get(core.od2)
            periods.append((od1 & 0xFFF, od2 & 0xFFF, (od1 >> 12) & 1, (od2 >> 12) & 1))

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()
    tail = periods[10:]
    for k, (i, q, f1, f2) in enumerate(tail):
        assert q == ~i & 0xFFF
        assert f1 == f2 == (i & 1), (k, tail[k])            # TX_FRAME high for the whole channel-1 (odd) period
        if f1 and k + 1 < len(tail):
            assert tail[k + 1][0] >> 1 == i >> 1               # channel 2 of the same pair follows


@pytest.mark.parametrize("source", ["ch2_if_nonzero", "ch1_if_nonzero", "ch1", "ch2"])
@pytest.mark.parametrize("index0_channel", [2, 1])
def test_tx_one_channel_source(source, index0_channel):
    core = AdioCore(index0_channel=index0_channel, tx_1r1t_source=source)
    ch = _chan_ports(core)
    A, B = 0x155, 0x2AA                                       # channel 1's and channel 2's I when non-zero
    cases = [(A, B), (A, 0), (0, B), (0, 0)]
    got = []

    async def tb(ctx):
        _rx_feed(ctx, core, 0, 0xFFF, 1)
        await ctx.tick("io").repeat(4)
        for c1, c2 in cases:
            ctx.set(ch[1][2], c1)
            ctx.set(ch[2][2], c2)
            await ctx.tick("io")
            got.append(ctx.get(core.od1) & 0xFFF)

    sim = _sim(core)
    sim.add_testbench(tb)
    sim.run()

    def rule(c1, c2):
        return {"ch2_if_nonzero": c2 if c2 else c1, "ch1_if_nonzero": c1 if c1 else c2,
                "ch1": c1, "ch2": c2}[source]
    assert got == [rule(c1, c2) for c1, c2 in cases]


def test_parameter_validation():
    from amaranth_ad9361.cmos import CmosXilinx7, Ad9361Cmos
    from amaranth.hdl import IOPort
    with pytest.raises(ValueError):
        AdioCore(index0_channel=0)
    with pytest.raises(ValueError):
        CmosXilinx7(tx_1r1t_source="ch3")
    with pytest.raises(ValueError):
        Ad9361Cmos(IOPort(1, name="a"), IOPort(1, name="b"), IOPort(12, name="c"), tx_1r1t_source="both")


def test_default_parameters_reproduce_the_golden_text(tmp_path):
    """Explicit defaults and no arguments give the same Verilog (the golden equivalence check covers the defaults)."""
    a = generate(tmp_path / "a.v", core_path=tmp_path / "ac.v")
    b = generate(tmp_path / "b.v", core_path=tmp_path / "bc.v", index0_channel=2, tx_1r1t_source="ch2_if_nonzero")
    assert open(a).read() == open(b).read()
    assert (tmp_path / "ac.v").read_text() == (tmp_path / "bc.v").read_text()
