# amaranth: UnusedElaboratable=no
# SPDX-License-Identifier: MIT
"""amaranth_ad9361.spi.SpiMaster against SPI models of the AD9361 and a mode-0 device (docs/CONTROL.md section 1)."""
from amaranth.hdl import ClockDomain, Elaboratable, Module
from amaranth.sim import Simulator

from amaranth_ad9361.spi import (SpiMaster, SPI_MODE0, SPI_WAIT, R_OVERFLOW_BIT, spi_write, spi_read, spi_wait,
                                 POLL_TX_REG, POLL_RX_REG)
from spimodel import Ad9361SpiModel, Mode0SpiModel


class SpiTop(Elaboratable):
    def __init__(self, **kw):
        self.dut = SpiMaster(**kw)

    def elaborate(self, platform):
        m = Module()
        m.domains.sync = ClockDomain("sync")
        m.submodules.dut = self.dut
        return m


def spi_m0(word): return SPI_MODE0 << 28 | (word & 0xFFFFFF)


def run_spi(messages, div=2, regs=None, polls=None, **kw):
    """messages: [(tag, [op, ...])]. polls: a list of (clock, rx, urgent) poll requests. Returns (replies, model, extra)
    with replies [(t, tag, type, [words])] and extra {"snoop": [(t, word)], "polls": [(t, data)]}."""
    top = SpiTop(**kw); d = top.dut
    model = Ad9361SpiModel(regs if regs is not None else {0x37: 0x0A, 0x3F4: 0x5C}); m0 = Mode0SpiModel()
    sim = Simulator(top)
    sim.add_clock(1e-8)
    replies, extra = [], {"snoop": [], "polls": []}
    st = {"t": 0}

    async def bench(ctx):
        ctx.set(d.div, div)
        for tag, ops in messages:
            for k, op in enumerate(ops):
                ctx.set(d.op_valid, 1); ctx.set(d.op_data, op); ctx.set(d.op_last, k == len(ops) - 1)
                ctx.set(d.op_tag, tag)
                await ctx.tick()
            ctx.set(d.op_valid, 0)
        t = 0
        while (len(replies) < len(messages) or len(extra["polls"]) < len(polls or ())) and t < 200000:
            await ctx.tick(); t += 1
            if ctx.get(d.r_valid):
                n = ctx.get(d.r_n); words = []
                for i in range(n):
                    ctx.set(d.r_idx, i); words.append(ctx.get(d.r_data))
                replies.append((t, ctx.get(d.r_arg), ctx.get(d.r_type), words))
                ctx.set(d.r_done, 1); await ctx.tick(); ctx.set(d.r_done, 0)

    async def watch(ctx):
        pend = sorted(polls or ())
        while True:
            await ctx.tick(); st["t"] += 1
            if kw.get("snoop") and ctx.get(d.wr_stb): extra["snoop"].append((st["t"], ctx.get(d.wr_word)))
            if kw.get("poll"):
                if ctx.get(d.poll_done):            # a request stays up until its poll has run (as a scheduler holds it)
                    extra["polls"].append((st["t"], ctx.get(d.poll_data)))
                    ctx.set(d.poll_req, 0); ctx.set(d.poll_urg, 0)
                if pend and st["t"] >= pend[0][0]:
                    _, rx, urg = pend.pop(0)
                    ctx.set(d.poll_rx, rx); ctx.set(d.poll_urg if urg else d.poll_req, 1)

    async def mdl(ctx):
        await model.run(ctx, d)

    async def mdl2(ctx):
        await m0.run(ctx, d)

    sim.add_testbench(bench)
    sim.add_testbench(watch, background=True)
    sim.add_testbench(mdl, background=True)
    sim.add_testbench(mdl2, background=True)
    sim.run()
    model.m0 = m0
    return replies, model, extra


def test_writes_reads_and_reply():
    msgs = [(7, [spi_write(0x3DF, 0x01), spi_write(0x2A6, 0x0E), spi_read(0x37), spi_read(0x3F4), spi_read(0x2A6)])]
    replies, model, _ = run_spi(msgs, reply_type=0x8A)
    (t, tag, ty, words), = replies
    assert tag == 7 and ty == 0x8A
    assert words[0] & 0xFFFF == 5 and (words[0] >> 16) & 0xFF == 3 and not words[0] >> R_OVERFLOW_BIT & 1
    assert [w & 0xFF for w in words[1:]] == [0x0A, 0x5C, 0x0E]
    assert model.regs[0x3DF] == 1 and model.regs[0x2A6] == 0x0E
    # 5 transfers of 24 bits at 6 clocks per bit (div 2: half period 3), plus set-up and gaps
    assert 5 * 24 * 6 < t < 5 * 24 * 6 + 200


def test_wait_op_and_message_order():
    msgs = [(1, [spi_write(0x10, 1)]), (2, [spi_wait(20), spi_read(0x10)])]
    assert spi_wait(20) == SPI_WAIT << 28 | 20
    replies, model, _ = run_spi(msgs)
    assert [r[1] for r in replies] == [1, 2]
    assert replies[1][3][1] & 0xFF == 1
    assert replies[1][0] - replies[0][0] > 2000      # 20 us = 2000 bus clocks
    assert [x[0] for x in model.log] == ["w", "r"]


def test_mode0_device_launches_on_the_falling_edge():
    """A mode-0 op in the same message as AD9361 ops: the mode-0 model (rising-edge sampler) gets the whole word and
    the AD9361 model (falling-edge sampler) its register write, each on its own select."""
    replies, model, _ = run_spi([(5, [spi_write(0x3DF, 1), spi_m0(0x812345), spi_m0(0x000001), spi_read(0x37)])])
    assert model.m0.words == [0x812345, 0x000001]
    assert [x[0] for x in model.log] == ["w", "r"] and model.regs[0x3DF] == 1
    assert replies and replies[0][3][-1] & 0xFF == 0x0A


def test_snoop_strobes_each_completed_ad9361_op_only():
    msgs = [(1, [spi_write(0x10C, 40), spi_m0(0x123456), spi_wait(1), spi_read(0x37), spi_write(0x0FA, 0xE0)])]
    _, model, extra = run_spi(msgs, snoop=True)
    words = [w for _, w in extra["snoop"]]
    assert words == [0x800000 | 0x10C << 8 | 40, 0x37 << 8, 0x800000 | 0x0FA << 8 | 0xE0]


def test_poll_reads_between_messages_and_moves_no_host_state():
    """Polls of the lock registers between host messages: their bytes come out on poll_data, never in a reply, and
    the snoop does not see them; a poll with div below poll_div_min reports 0."""
    regs = {POLL_TX_REG: 0x02, POLL_RX_REG: 0x03, 0x37: 0x0A}
    msgs = [(1, [spi_read(0x37)]), (2, [spi_write(0x10, 5), spi_read(0x10)])]
    replies, model, extra = run_spi(msgs, regs=regs, snoop=True, poll=True,
                                    polls=[(5, 0, True), (3000, 1, False)], poll_div_min=2)
    assert [d for _, d in extra["polls"]] == [0x02, 0x03]
    assert [len(r[3]) for r in replies] == [2, 2] and replies[0][3][1] & 0xFF == 0x0A and replies[1][3][1] & 0xFF == 5
    assert [w for _, w in extra["snoop"]] == [0x37 << 8, 0x800000 | 0x10 << 8 | 5, 0x10 << 8]
    assert [x[1] for x in model.log] == [0x37, POLL_TX_REG, 0x10, 0x10, POLL_RX_REG]   # urgent: before the next message
    _, _, extra = run_spi([(1, [spi_read(0x37)])], div=2, regs=regs, poll=True, polls=[(5, 0, True)],
                          poll_div_min=9)
    assert [d for _, d in extra["polls"]] == [0]
