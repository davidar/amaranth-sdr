# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""amaranth_ad9361.rxgain: the snoop rules on raw SPI op words, the clock crossing (two unrelated clocks), and the
path fed by a real SpiMaster (docs/CONTROL.md section 3)."""
from amaranth.hdl import ClockDomain, Elaboratable, Module
from amaranth.sim import Simulator

from amaranth_ad9361.rxgain import RxGainPath, REG_RX2_GAIN, RX_GAIN_REGS
from amaranth_ad9361.spi import SpiMaster, spi_write
from spimodel import Ad9361SpiModel

REG_GAIN = REG_RX2_GAIN


def w(reg, val):
    return 0x800000 | (reg & 0x3FF) << 8 | (val & 0xFF)


def rd(reg):
    return (reg & 0x3FF) << 8


def test_register_map():
    assert RX_GAIN_REGS == {1: (0x109, 0), 2: (0x10C, 2)}


class PathTop(Elaboratable):
    def __init__(self, rx=2):
        self.dut = RxGainPath("fast", rx=rx)

    def elaborate(self, platform):
        m = Module()
        m.domains += [ClockDomain("sync"), ClockDomain("fast")]
        m.submodules.dut = self.dut
        return m

def test_snoop_rules_and_crossing():
    top = PathTop(); d = top.dut
    sim = Simulator(top)
    sim.add_clock(1e-8, domain="sync"); sim.add_clock(1 / 119.3e6, domain="fast")
    seen = []

    async def host(ctx):
        async def op(word, gap=40):
            ctx.set(d.wr_word, word); ctx.set(d.wr_stb, 1)
            await ctx.tick("sync")
            ctx.set(d.wr_stb, 0)
            for _ in range(gap): await ctx.tick("sync")

        async def look(tag):
            for _ in range(20): await ctx.tick("sync")
            seen.append((tag, ctx.get(d.value_sync), ctx.get(d.value)))

        for _ in range(20): await ctx.tick("sync")
        await look("reset")                                   # FPGA load: invalid
        await op(w(0x10C, 40)); await look("chip in reset")   # RESETB low: not taken
        ctx.set(d.resetb, 1)
        await op(w(0x10C, 0x80 | 40)); await look("40")       # bit 7 (the register's own) is not the index
        await op(w(0x109, 65)); await look("Rx1")             # Rx1: ignored
        await op(rd(0x10C)); await look("read")               # a read op: ignored
        await op(0x900000 | REG_GAIN << 8 | 50); await look("multi-byte")   # count 1: ignored
        await op(w(0x10C, 46)); await look("46")
        await op(w(0x0FA, 0xE4)); await look("Rx2 AGC")       # [3:2] = 1: fast attack owns the gain
        await op(w(0x10C, 47)); await look("AGC write")       # taken, still invalid
        await op(w(0x0FA, 0xE1)); await look("Rx1 AGC only")  # Rx2 back to manual: 47 holds
        await op(w(0x000, 0x81)); await look("soft reset")
        await op(w(0x10C, 30)); await look("30")
        ctx.set(d.resetb, 0); await look("RESETB low")
        ctx.set(d.resetb, 1); await op(w(0x10C, 76), gap=0); await op(w(0x10C, 0), gap=0)
        await op(w(0x10C, 33), gap=0); await look("burst")    # back-to-back: the last one arrives whole

    sim.add_testbench(host)
    sim.run()
    V = 0x80
    want = {"reset": 0, "chip in reset": 0, "40": V | 40, "Rx1": V | 40, "read": V | 40, "multi-byte": V | 40,
            "46": V | 46, "Rx2 AGC": 46, "AGC write": 47, "Rx1 AGC only": V | 47, "soft reset": 0, "30": V | 30,
            "RESETB low": 0, "burst": V | 33}
    got = {t: (s, f) for t, s, f in seen}
    for t, v in want.items():
        assert got[t] == (v, v), (t, got[t], v)


def test_crossing_never_shows_a_value_the_sender_did_not_hold():
    """Values changing every few bus clocks: every value the fast side shows is one the snoop held, whole."""
    top = PathTop(); d = top.dut
    sim = Simulator(top)
    sim.add_clock(1e-8, domain="sync"); sim.add_clock(1 / 119.3e6, domain="fast")
    sent, shown = {0}, []

    async def host(ctx):
        ctx.set(d.resetb, 1)
        for k in range(300):
            v = (k * 37) & 0x7F
            ctx.set(d.wr_word, w(0x10C, v)); ctx.set(d.wr_stb, 1)
            await ctx.tick("sync")
            sent.add(0x80 | v)
            ctx.set(d.wr_stb, 0)
            for _ in range(k % 7): await ctx.tick("sync")

    async def fast(ctx):
        while True:
            await ctx.tick("fast")
            shown.append(ctx.get(d.value))

    sim.add_testbench(host)
    sim.add_testbench(fast, background=True)
    sim.run()
    assert set(shown) <= sent and len(set(shown)) > 20


def test_rx1_snoop_follows_0x109_and_rx1_mode():
    """RxGainPath(rx=1): AD9361 Rx1's register 0x109, manual while 0x0FA [1:0] = 0; Rx2's 0x10C
    and Rx2's mode bits are not its business."""
    top = PathTop(rx=1); d = top.dut
    sim = Simulator(top)
    sim.add_clock(1e-8, domain="sync"); sim.add_clock(1 / 119.3e6, domain="fast")
    seen = []

    async def host(ctx):
        async def op(word):
            ctx.set(d.wr_word, word); ctx.set(d.wr_stb, 1)
            await ctx.tick("sync")
            ctx.set(d.wr_stb, 0)
            for _ in range(40): await ctx.tick("sync")

        async def look(tag):
            for _ in range(20): await ctx.tick("sync")
            seen.append((tag, ctx.get(d.value_sync), ctx.get(d.value)))

        ctx.set(d.resetb, 1)
        await op(w(0x109, 65)); await look("65")
        await op(w(0x10C, 40)); await look("Rx2 write")
        await op(w(0x0FA, 0xE4)); await look("Rx2 AGC")       # [3:2] = 1: Rx2's AGC, Rx1 still manual
        await op(w(0x0FA, 0xE1)); await look("Rx1 AGC")       # [1:0] = 1: Rx1's gain belongs to the AGC
        await op(w(0x109, 60)); await look("AGC write")
        await op(w(0x0FA, 0xE0)); await look("manual again")

    sim.add_testbench(host)
    sim.run()
    V = 0x80
    want = {"65": V | 65, "Rx2 write": V | 65, "Rx2 AGC": V | 65, "Rx1 AGC": 65, "AGC write": 60,
            "manual again": V | 60}
    got = {t: (s, f) for t, s, f in seen}
    for t, v in want.items():
        assert got[t] == (v, v), (t, got[t], v)



class SpiPathTop(Elaboratable):
    def __init__(self):
        self.spi = SpiMaster(op_depth=16, snoop=True)
        self.path = RxGainPath("fast", rx=2)

    def elaborate(self, platform):
        m = Module()
        m.domains += [ClockDomain("sync"), ClockDomain("fast")]
        m.submodules.spi = s = self.spi
        m.submodules.path = p = self.path
        m.d.comb += [p.wr_stb.eq(s.wr_stb), p.wr_word.eq(s.wr_word), p.resetb.eq(1), s.div.eq(1)]
        return m


def test_spi_master_messages_drive_the_value():
    top = SpiPathTop(); s = top.spi; p = top.path
    model = Ad9361SpiModel()
    sim = Simulator(top)
    sim.add_clock(1e-8, domain="sync"); sim.add_clock(1 / 119.3e6, domain="fast")
    seen = []

    async def bench(ctx):
        async def msg(ops):
            for k, op in enumerate(ops):
                ctx.set(s.op_valid, 1); ctx.set(s.op_data, op); ctx.set(s.op_last, k == len(ops) - 1)
                await ctx.tick("sync")
            ctx.set(s.op_valid, 0)
            while not ctx.get(s.r_valid): await ctx.tick("sync")
            ctx.set(s.r_done, 1); await ctx.tick("sync"); ctx.set(s.r_done, 0)
            for _ in range(30): await ctx.tick("sync")
            seen.append(ctx.get(p.value))

        await msg([spi_write(0x10C, 40)])
        await msg([spi_write(0x109, 20), spi_write(0x0FA, 0xE4)])
        await msg([spi_write(0x0FA, 0xE0), spi_write(0x10C, 46)])

    async def mdl(ctx):
        await model.run(ctx, s)

    sim.add_testbench(bench)
    sim.add_testbench(mdl, background=True)
    sim.run()
    assert seen == [0x80 | 40, 40, 0x80 | 46]
    assert model.regs[0x10C] == 46
