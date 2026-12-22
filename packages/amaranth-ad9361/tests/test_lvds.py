# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""Tests for amaranth_ad9361.lvds (behaviour: docs/LVDS.md).

The SERDES primitives are not simulated here (the Xilinx SERDES and delay models are encrypted and need Vivado's
simulator); these tests check the generated module's ports and primitives and drive LvdsCore through a bit-level model of the
ISERDESE2 parallel side (a window of 8 serial bits per clock, Q8 = the oldest, BITSLIP moves the window by one bit)
and of the AD9361 data-port loopback (the OSERDES D1..D8 bytes come back as received bytes).
"""

import random
import re

from amaranth.hdl import ClockDomain, ClockSignal, Module, ResetSignal
from amaranth.sim import Simulator

from amaranth_ad9361.lvds import (LvdsCore, FLAT_PORTS as PORTS, CORE_PORTS, generate, prbs_next, CHK_LOOP, CHK_BIST,
                                  CHK_OFF, RAIL_THR_DEFAULT, IODELAY_GROUP)


def frame_bits(i1, q1, i2, q2):
    """Per lane, the 8 serial bits of one frame in time order; plus RX_FRAME's."""
    lanes = []
    for k in range(6):
        b = lambda v, n: (v >> n) & 1
        lanes.append([b(i1, 6 + k), b(q1, 6 + k), b(i1, k), b(q1, k), b(i2, 6 + k), b(q2, 6 + k), b(i2, k), b(q2, k)])
    return lanes, [1, 1, 1, 1, 0, 0, 0, 0]


def bitrev12(x):
    return int("{:012b}".format(x)[::-1], 2)


def _top(core):
    """One clock ("sdr") drives both core clock ports, as BUFR and its BUFG do in the FPGA; the core's falling-edge
    copy runs on the inverted radio clock inside the core."""
    m = Module()
    m.domains.sdr = ClockDomain("sdr")
    m.d.comb += [core.clk_sdr.eq(ClockSignal("sdr")), core.rst_sdr.eq(ResetSignal("sdr")),
                 core.clk_radio.eq(ClockSignal("sdr")), core.rst_radio.eq(ResetSignal("sdr")),
                 core.rail_thr.eq(RAIL_THR_DEFAULT)]          # the rail threshold's default
    m.submodules.core = core
    sim = Simulator(m)
    sim.add_clock(16.667e-9, domain="sdr")
    return sim


def _ctl(ctx, core, mode=CHK_OFF, mirror=0, clr=0):
    """The checker control word: ctl = {chk_clr, tx1_mirror, chk_mode[1:0]}."""
    ctx.set(core.ctl, (mode & 3) | (mirror << 2) | (clr << 3))


class SerdesModel:
    """Serial streams per lane (lists of bits) and a window offset; des() gives the ISERDES bytes for clock n."""

    def __init__(self, offset=0):
        self.lanes = [[] for _ in range(6)]; self.frame = []
        self.off = offset; self.n = 0; self.pending = 0

    def push(self, i1, q1, i2, q2):
        lanes, fr = frame_bits(i1 & 0xFFF, q1 & 0xFFF, i2 & 0xFFF, q2 & 0xFFF)
        for k in range(6): self.lanes[k] += lanes[k]
        self.frame += fr

    def byte(self, bits):
        s = 8 * self.n + self.off
        w = bits[s:s + 8]
        if len(w) < 8: w = w + [0] * (8 - len(w))
        return sum(bit << (7 - j) for j, bit in enumerate(w))          # first (oldest) bit -> bit 7 = Q8

    def set(self, ctx, core):
        d = 0
        for k in range(6): d |= self.byte(self.lanes[k]) << (8 * k)
        ctx.set(core.des_d, d); ctx.set(core.des_f, self.byte(self.frame))

    def step(self, slip):
        self.n += 1
        if self.pending: self.off = (self.off + 1) % 8; self.pending = 0
        if slip: self.pending = 1


def s12(v):
    v &= 0xFFF
    return v - 4096 if v & 0x800 else v


def test_generated_ports(tmp_path):
    text = open(generate(tmp_path / "ad9361_lvds.v")).read()
    head = re.search(r"module ad9361_lvds\s*\((.*?)\);", text, re.S)
    assert {n.strip() for n in head.group(1).split(",")} == set(PORTS)
    for prim in ("ISERDESE2", "OSERDESE2", "IDELAYE2", "ODELAYE2", "IDELAYCTRL", "IBUFDS", "IOBUFDS", "BUFIO", "BUFR",
                 "BUFG", "PLLE2_BASE"):
        assert re.search(rf"\b{prim}\b", text), prim
    assert text.count("ISERDESE2 ") == 7 and text.count("OSERDESE2 ") == 8
    assert text.count("IDELAYE2 ") == 7 and text.count("ODELAYE2 ") == 8
    assert "ASYNC_REG" in text and f'IODELAY_GROUP = "{IODELAY_GROUP}"' in text


def test_align_and_chain_order():
    """Starting 3 bits off, the frame search slips into place; then chain A = AD9361 channel 2, chain B = channel 1,
    same clock, constant latency; rail flags follow |x| >= threshold."""
    core = LvdsCore()
    model = SerdesModel(offset=3)
    rng = random.Random(1)
    sent = []
    for n in range(400):
        v = [rng.randrange(4096) for _ in range(4)]
        if n % 50 == 7: v = [2047, 5, 0x800, 9]           # rails: +2047 on ch1 I, -2048 on ch2 I
        sent.append(v); model.push(*v)
    log = []

    async def tb(ctx):
        for n in range(380):
            model.set(ctx, core)
            await ctx.tick("sdr")
            model.step(ctx.get(core.bitslip))
            log.append(dict(n=n, al=ctx.get(core.rx_aligned), stb=ctx.get(core.rx_stb),
                            ia=ctx.get(core.rx_ia), qa=ctx.get(core.rx_qa), ib=ctx.get(core.rx_ib),
                            qb=ctx.get(core.rx_qb), ra=ctx.get(core.rail_a), rb=ctx.get(core.rail_b),
                            slips=ctx.get(core.slips), ferr=ctx.get(core.frame_errs), ach=ctx.get(core.align_changes)))

    sim = _top(core)
    sim.add_testbench(tb)
    sim.run()
    first = next(r["n"] for r in log if r["al"])
    assert first < 200
    tail = [r for r in log if r["n"] > first + 5]
    assert all(r["al"] and r["stb"] for r in tail)
    # find the latency: the frame index whose ch2 value matches
    r0 = tail[0]
    cand = [k for k, v in enumerate(sent) if s12(v[2]) == r0["ia"] and s12(v[3]) == r0["qa"]]
    assert cand, "chain A output is not any sent channel-2 sample"
    lat = r0["n"] - cand[0]
    for r in tail:
        v = sent[r["n"] - lat]
        assert (r["ia"], r["qa"]) == (s12(v[2]), s12(v[3]))           # chain A = channel 2
        assert (r["ib"], r["qb"]) == (s12(v[0]), s12(v[1]))           # chain B = channel 1, same frame
        assert r["ra"] == int(abs(s12(v[2])) >= RAIL_THR_DEFAULT or abs(s12(v[3])) >= RAIL_THR_DEFAULT)
        assert r["rb"] == int(abs(s12(v[0])) >= RAIL_THR_DEFAULT or abs(s12(v[1])) >= RAIL_THR_DEFAULT)
    assert any(r["ra"] for r in tail) and any(r["rb"] for r in tail)
    last = log[-1]
    assert last["slips"] >= 1 and last["ach"] == 1 and last["ferr"] >= last["slips"]
    stable = [r["ferr"] for r in tail]
    assert stable[0] == stable[-1]                                    # no frame errors once aligned


def test_frame_error_counts_and_realign():
    """A frame glitch after alignment: counted, the search runs again and re-aligns."""
    core = LvdsCore()
    model = SerdesModel(offset=0)
    for n in range(400): model.push(n, n, n, n)
    log = []

    async def tb(ctx):
        for n in range(360):
            model.set(ctx, core)
            if n == 200: ctx.set(core.des_f, 0x70)                    # one bad RX_FRAME byte
            await ctx.tick("sdr")
            model.step(ctx.get(core.bitslip))
            log.append((ctx.get(core.rx_aligned), ctx.get(core.frame_errs), ctx.get(core.align_changes)))

    sim = _top(core)
    sim.add_testbench(tb)
    sim.run()
    assert log[150][0] == 1 and log[150][1] == 0
    assert log[-1][0] == 1 and log[-1][1] >= 1 and log[-1][2] == 3   # up, down, up


def _loopback(core, mode, cycles=500, corrupt=None, mirror=0, delay=3):
    """OSERDES bytes back into the ISERDES side (the AD9361 0x3F5 loopback): D1..D8 -> Q8..Q1, `delay` clocks later."""
    hist = []
    out = {}

    async def tb(ctx):
        _ctl(ctx, core, mode, mirror)
        ctx.set(core.tx_i, 0x123); ctx.set(core.tx_q, -5)
        for n in range(cycles):
            if len(hist) > delay:
                od, of = hist[-1 - delay]
                d = 0
                for k in range(6):
                    b = (od >> (8 * k)) & 0xFF
                    d |= int("{:08b}".format(b)[::-1], 2) << (8 * k)
                if corrupt and corrupt[0] <= n < corrupt[1]: d ^= corrupt[2]
                ctx.set(core.des_d, d); ctx.set(core.des_f, int("{:08b}".format(of)[::-1], 2))
            await ctx.tick("sdr")
            hist.append((ctx.get(core.od), ctx.get(core.of)))
        out.update(n=ctx.get(core.chk_n), a=ctx.get(core.chk_bad_a), b=ctx.get(core.chk_bad_b),
                   al=ctx.get(core.rx_aligned), ib=ctx.get(core.rx_ib), qb=ctx.get(core.rx_qb),
                   ia=ctx.get(core.rx_ia), qa=ctx.get(core.rx_qa))

    sim = _top(core)
    sim.add_testbench(tb)
    sim.run()
    return out


def test_loopback_checker_clean():
    r = _loopback(LvdsCore(), CHK_LOOP)
    assert r["al"] == 1 and r["n"] > 300 and r["a"] < 20 and r["b"] < 20  # only the samples before the frame search locks fail
    r2 = _loopback(LvdsCore(), CHK_LOOP, cycles=900)
    assert r2["a"] == r["a"] and r2["b"] == r["b"]                         # and none after


def _prbs_back(w, n):
    """n steps of prbs_next backwards (its feedback bit is the next word's bit 0)."""
    for _ in range(n):
        top = (w ^ (w >> 23) ^ (w >> 22) ^ (w >> 17)) & 1      # old bit 23 = new bit 0 ^ old bits 22, 21, 16
        w = (w >> 1) | (top << 23)
    return w


def test_prbs_back_inverts_next():
    w = 0x5A3C11
    assert prbs_next(_prbs_back(w, 1)) == w and _prbs_back(prbs_next(w), 1) == w


def test_loopback_checker_all_ones_word_is_not_an_error():
    # The loop sequence passes 0xFFFFFF once per period; chain B carries it inverted, as 0. Both chains must take it as
    # a good word (the old chain-B guard rejected it: ~16 % false chain-B errors per verify on hardware).
    base = _loopback(LvdsCore(), CHK_LOOP)
    core = LvdsCore(); core._prbs_init = _prbs_back(0xFFFFFF, 300)
    r = _loopback(core, CHK_LOOP)
    assert r["al"] == 1 and r["n"] > 300
    assert r["a"] == base["a"] and r["b"] == base["b"]


def test_loopback_checker_sees_each_chain():
    base = _loopback(LvdsCore(), CHK_LOOP)
    lane0_ch2 = 1 << 0                       # lane 0 bit 0 = Q1 = ch2 Q LSB-half -> chain A
    lane3_ch1 = 1 << (8 * 3 + 7)             # lane 3 bit 7 = Q8 = ch1 I MSB-half -> chain B
    ra = _loopback(LvdsCore(), CHK_LOOP, corrupt=(300, 310, lane0_ch2))
    rb = _loopback(LvdsCore(), CHK_LOOP, corrupt=(300, 310, lane3_ch1))
    assert ra["a"] >= base["a"] + 10 and ra["b"] == base["b"]
    assert rb["b"] >= base["b"] + 10 and rb["a"] == base["a"]


def test_tx_path_and_mirror():
    r = _loopback(LvdsCore(), CHK_OFF, mirror=0)
    assert (r["ia"], r["qa"]) == (0x123, -5) and (r["ib"], r["qb"]) == (0, 0)
    r = _loopback(LvdsCore(), CHK_OFF, mirror=1)
    assert (r["ia"], r["qa"]) == (0x123, -5) and (r["ib"], r["qb"]) == (s12(~0x123), s12(~(-5)))


def test_bist_relation():
    """Words that satisfy the receive-PRBS relation of docs/LVDS.md section 7 (I = w[15:4], Q = bitrev12(w[11:0]))."""
    for corrupt in (False, True):
        core = LvdsCore()
        model = SerdesModel()
        rng = random.Random(2)
        for n in range(500):
            w1, w2 = rng.randrange(1, 65536), rng.randrange(1, 65536)
            i2, q2 = w2 >> 4, bitrev12(w2 & 0xFFF)
            if corrupt and 300 <= n < 320: i2 ^= 0x10
            model.push(w1 >> 4, bitrev12(w1 & 0xFFF), i2, q2)
        res = {}

        async def tb(ctx):
            _ctl(ctx, core, CHK_BIST)
            for n in range(480):
                model.set(ctx, core)
                await ctx.tick("sdr")
                model.step(ctx.get(core.bitslip))
                if n == 150: _ctl(ctx, core, CHK_BIST, clr=1)                   # clear once aligned
            res.update(n=ctx.get(core.chk_n), a=ctx.get(core.chk_bad_a), b=ctx.get(core.chk_bad_b))

        sim = _top(core)
        sim.add_testbench(tb)
        sim.run()
        assert res["n"] > 300 and res["b"] == 0
        assert res["a"] == (20 if corrupt else 0)


def test_pin_test_mode():
    core = LvdsCore()
    seen = {}

    async def tb(ctx):
        ctx.set(core.tx_i, 0x5A5); ctx.set(core.tx_q, 0x0F0)
        for _ in range(8): await ctx.tick("sdr")
        seen["run"] = (ctx.get(core.od), ctx.get(core.of), ctx.get(core.oc))
        for lvl in (0, 1):
            ctx.set(core.pins_test, 1); ctx.set(core.pins_level, lvl)
            for _ in range(4): await ctx.tick("sdr")
            seen[lvl] = (ctx.get(core.od), ctx.get(core.of), ctx.get(core.oc))

    sim = _top(core)
    sim.add_testbench(tb)
    sim.run()
    od, of, oc = seen["run"]
    assert of == 0x0F and oc == 0x55
    for k in range(6):                                  # D5..D8 = ch2 I MSB, Q MSB, I LSB, Q LSB (lane k)
        b = (od >> (8 * k)) & 0xFF
        assert (b >> 4) & 1 == (0x5A5 >> (6 + k)) & 1 and (b >> 6) & 1 == (0x5A5 >> k) & 1
        assert (b >> 5) & 1 == (0x0F0 >> (6 + k)) & 1 and (b >> 7) & 1 == (0x0F0 >> k) & 1
        assert b & 0x0F == 0                            # Tx1 zero
    assert seen[0] == (0, 0, 0) and seen[1] == ((1 << 48) - 1, 0xFF, 0xFF)


def test_prbs_model_maximal_start():
    w, seen = 1, set()
    for _ in range(5000):
        w = prbs_next(w); assert w not in seen; seen.add(w)


# ---- core ports, parameters, component ----------------------------------------------------------------------------

import pytest


def test_core_ports(tmp_path):
    generate(tmp_path / "t.v", core_path=tmp_path / "c.v")
    core = (tmp_path / "c.v").read_text()
    head = re.search(r"module ad9361_lvds_core\s*\((.*?)\);", core, re.S)
    assert {n.strip() for n in head.group(1).split(",")} == {n for n, _, _ in CORE_PORTS}
    for prim in ("ISERDESE2", "OSERDESE2", "IDELAYE2", "BUFG", "IBUFDS"):
        assert not re.search(rf"\b{prim}\b", core), prim
    for name, d, w in CORE_PORTS:
        kind = "input" if d == "i" else "output"
        if w == 1:
            assert re.search(rf"{kind}\s+(wire\s+|reg\s+)?{name};", core), name
        else:
            assert re.search(rf"{kind}\s+(wire\s+|reg\s+)?(signed\s+)?\[{w - 1}:0\]\s+{name};", core), name
    assert "pg_s1" in core                              # timing constraints can name the pin-test synchroniser


def _rx_chains(core, cycles=260):
    """Aligned receive with distinct channel values: returns (rx_ia, rx_qa, rx_ib, rx_qb) of the last clock and the
    values sent per frame (ch1 I, ch1 Q, ch2 I, ch2 Q)."""
    model = SerdesModel(offset=2)
    for n in range(cycles + 10):
        model.push(0x100 + n, 0x200 + n, 0x300 + n, 0x400 + n)
    out = {}

    async def tb(ctx):
        for n in range(cycles):
            model.set(ctx, core)
            await ctx.tick("sdr")
            model.step(ctx.get(core.bitslip))
        out.update(al=ctx.get(core.rx_aligned), v=tuple(ctx.get(s) for s in (core.rx_ia, core.rx_qa, core.rx_ib,
                                                                               core.rx_qb)))

    sim = _top(core)
    sim.add_testbench(tb)
    sim.run()
    return out


@pytest.mark.parametrize("chain_a_channel", [2, 1])
def test_chain_a_channel_receive(chain_a_channel):
    r = _rx_chains(LvdsCore(chain_a_channel=chain_a_channel))
    assert r["al"] == 1
    ia, qa, ib, qb = r["v"]
    a_base, b_base = (0x300, 0x100) if chain_a_channel == 2 else (0x100, 0x300)
    assert ia - a_base == qa - a_base - 0x100 == ib - b_base == qb - b_base - 0x100      # same frame on both chains
    assert 0 <= ia - a_base < 260


@pytest.mark.parametrize("chain_a_channel", [2, 1])
def test_chain_a_channel_transmit_and_mirror(chain_a_channel):
    """The transmit input goes out on chain A's channel; the other channel carries 0, or the complement with mirror;
    read back through the loopback model (which keeps chain A on rx_ia/rx_qa)."""
    for mirror in (0, 1):
        r = _loopback(LvdsCore(chain_a_channel=chain_a_channel), CHK_OFF, mirror=mirror)
        assert (r["ia"], r["qa"]) == (0x123, -5)
        assert (r["ib"], r["qb"]) == ((s12(~0x123), s12(~(-5))) if mirror else (0, 0))


def test_chain_a_channel_one_loop_checker():
    r = _loopback(LvdsCore(chain_a_channel=1), CHK_LOOP)
    assert r["al"] == 1 and r["n"] > 300 and r["a"] < 20 and r["b"] < 20


def test_chain_a_channel_one_packs_channel_1():
    """With chain A on channel 1, the transmit sample occupies D1..D4 (the channel-1 half) of every lane byte."""
    core = LvdsCore(chain_a_channel=1)
    seen = {}

    async def tb(ctx):
        ctx.set(core.tx_i, 0x5A5); ctx.set(core.tx_q, 0x0F0)
        for _ in range(8): await ctx.tick("sdr")
        seen["od"] = ctx.get(core.od)

    sim = _top(core)
    sim.add_testbench(tb)
    sim.run()
    for k in range(6):                                  # D1..D4 = ch1 I MSB, Q MSB, I LSB, Q LSB (lane k)
        b = (seen["od"] >> (8 * k)) & 0xFF
        assert b & 1 == (0x5A5 >> (6 + k)) & 1 and (b >> 2) & 1 == (0x5A5 >> k) & 1
        assert (b >> 1) & 1 == (0x0F0 >> (6 + k)) & 1 and (b >> 3) & 1 == (0x0F0 >> k) & 1
        assert b & 0xF0 == 0                            # channel 2 zero


def test_parameter_validation():
    from amaranth.hdl import IOPort
    from amaranth_ad9361.lvds import LvdsXilinx7, Ad9361Lvds
    with pytest.raises(ValueError):
        LvdsCore(chain_a_channel=3)
    with pytest.raises(ValueError):
        LvdsCore(sync_wait=0)
    with pytest.raises(ValueError):
        LvdsXilinx7(taps=(8, 14))
    with pytest.raises(ValueError):
        LvdsXilinx7(taps=(8, 32, 1))
    with pytest.raises(ValueError):
        Ad9361Lvds(*[IOPort(w, name=f"p{n}") for n, w in enumerate((1, 1, 1, 1, 6, 6))], chain_a_channel=0)


def test_generate_parameters(tmp_path):
    """Explicit defaults give the default text; module names, taps and the IODELAY group reach the netlist."""
    a = open(generate(tmp_path / "a.v", core_path=tmp_path / "ac.v")).read()
    b = open(generate(tmp_path / "b.v", core_path=tmp_path / "bc.v", sync_wait=64, taps=(8, 14, 1),
                      chain_a_channel=2, iodelay_group=IODELAY_GROUP)).read()
    assert a == b and (tmp_path / "ac.v").read_text() == (tmp_path / "bc.v").read_text()
    c = open(generate(tmp_path / "c.v", "my_port", taps=(3, 20, 4), iodelay_group="grp")).read()
    assert re.search(r"module my_port\s*\(", c)
    assert 'IODELAY_GROUP = "grp"' in c and ".IDELAY_VALUE(32'd3)" in c
    assert ".ODELAY_VALUE(32'd20)" in c and ".ODELAY_VALUE(32'd4)" in c


def test_component_elaborates_and_maps_channels():
    """Ad9361Lvds elaborates inside a design that uses the radio domain and a 100 MHz reference domain."""
    from amaranth.back import rtlil
    from amaranth.hdl import Elaboratable, IOPort, Signal
    from amaranth.lib import wiring
    from amaranth_ad9361.lvds import Ad9361Lvds

    for ch in (2, 1):
        class Top(Elaboratable):
            def __init__(self):
                self.o = Signal(12)

            def elaborate(self, platform):
                m = Module()
                m.domains.sync = ClockDomain()
                pads = [IOPort(w, name=n) for n, w in (("fbp", 1), ("fbn", 1), ("tfp", 1), ("tfn", 1), ("tdp", 6),
                                                       ("tdn", 6))]
                m.submodules.c = c = Ad9361Lvds(*pads, chain_a_channel=ch)
                assert isinstance(c, wiring.Component)
                acc = Signal(12)
                m.d.radio += acc.eq(acc + c.rx.payload.ch1_i + c.rx.payload.ch2_q)
                m.d.sync += c.delay.load.eq(~c.delay.load)
                m.d.comb += [c.tx.payload.i.eq(acc), self.o.eq(acc)]
                return m
        t = Top()
        text = rtlil.convert(t, name="t", ports=[t.o])
        assert "ISERDESE2" in text and "OSERDESE2" in text and "PLLE2_BASE" in text
