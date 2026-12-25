# SPDX-License-Identifier: MIT
"""A batched SPI master for the AD9361 control port, with an optional second device on its own select.

  SpiMaster  ops in (one 32-bit word per strobe, grouped into tagged messages), one reply per message out; a snoop
             tap of completed AD9361 writes for blocks that shadow chip registers, and an optional background poll of
             one register between host messages.

Runs in "sync" (rename it with `DomainRenamer`). Op words, the reply format and timing: docs/CONTROL.md section 1.
"""
from amaranth.hdl import Array, C, Cat, Elaboratable, Module, Mux, Signal
from amaranth.lib.cdc import FFSynchronizer
from amaranth.lib.fifo import SyncFIFOBuffered

__all__ = ["SpiMaster", "SPI_READ", "SPI_AD9361", "SPI_MODE0", "SPI_WAIT", "SPI_WRITE1", "POLL_TX_REG", "POLL_RX_REG",
           "R_OVERFLOW_BIT", "R_TRUNC_BIT", "spi_write", "spi_read", "spi_wait"]

SPI_READ = 1 << 31               # op [31]: return the captured 24 bits in the reply
SPI_AD9361, SPI_MODE0, SPI_WAIT = 0, 1, 7   # op [30:28]: the AD9361 (select 0), a mode-0 device (select 1), a wait
SPI_WRITE1 = 1 << 23             # 24-bit AD9361 word: [23] write, [22:20] bytes - 1, [17:8] address, [7:0] data
POLL_TX_REG, POLL_RX_REG = 0x287, 0x247     # AD9361 TX / RX synthesiser lock-detect registers (default poll targets)
R_TRUNC_BIT, R_OVERFLOW_BIT = 24, 25         # reply status word: results truncated / an op of the message was dropped


def spi_write(reg, val):
    """An op writing one byte to AD9361 register `reg`."""
    return SPI_AD9361 << 28 | SPI_WRITE1 | (reg & 0x3FF) << 8 | (val & 0xFF)


def spi_read(reg):
    """An op reading one byte of AD9361 register `reg` (the reply carries it in the low byte)."""
    return SPI_READ | SPI_AD9361 << 28 | (reg & 0x3FF) << 8


def spi_wait(us):
    """An op that waits `us` microseconds (`clocks_per_us` clocks each) before the next op."""
    return SPI_WAIT << 28 | (int(us) & 0xFFFFFF)


class SpiMaster(Elaboratable):
    """Batched AD9361 SPI, "sync" domain (a bus clock that does not depend on the radio).

    Ops arrive one word per strobe (no back-pressure: a full op FIFO drops the op and counts it) with the message's
    tag and a last mark. Each op: [31] return the captured 24 bits, [30:28] kind (0 AD9361 on select 0, 1 a mode-0
    device on select 1, 7 wait [23:0] microseconds), [23:0] the 24-bit word, sent MSB first. SCLK idles low.
    The AD9361 launches and samples on the opposite edges from SPI mode 0 (UG-570 "SPI Data Transfer Protocol":
    data is launched on the RISING edge of SPI_CLK and sampled on the FALLING edge by both sides), so MOSI changes
    with the rising edge (the first bit goes out with the select, before the first rising edge) and is stable
    through the falling edge; MISO is sampled through a two-flop synchroniser at the falling edge. A master that
    shifts MOSI at the falling edge races the chip's sampling edge (every read returns 0x00). The select-1 device
    gets SPI mode 0 instead (launched at the falling edge: e.g. an ADF4001 reference PLL, which latches DATA at the
    rising edge). Half period = div + 1 bus clocks (div 49: 1 MHz at 100 MHz).
    After a message's last op the reply ({ops, results, flags}, then each returned word) is offered (r_valid); the next
    message's ops wait until it has been taken (r_done).

    Parameters:
      op_depth       op FIFO depth (words)
      max_results    returned words kept per message (more set the truncated flag)
      clocks_per_us  bus clocks per microsecond (wait ops)
      snoop          drive busy_wr / cur_word / wr_stb / wr_word (snoop=False leaves them undriven, poll or not)
      poll           build the background poll
      poll_div_min   a poll with `div` below this at any point of its transfer reports 0x00 (a fast SPI clock can slip
                     the falling-edge capture by a bit, seen at div 1 in simulation; the result must not depend on it)
      poll_regs      (TX, RX) registers the poll reads (default the synthesiser lock-detect registers)
      reply_type     constant on r_type (a tag for whatever merges this reply with other traffic)

    Ports:
      op_valid/op_data/op_last/op_tag   in   the op stream
      div            in   SPI clock divider (half period = div + 1 clocks)
      sclk, mosi, sen[1:0], miso        the pins (sen[0] the AD9361's select, sen[1] select 1; active low)
      r_valid, r_type, r_arg (the tag), r_n (words), r_idx (in), r_data, r_done (in)   the reply, read by index:
                     word 0 = {ops[15:0], results[21:16], truncated [24], an op was dropped [25]}, then the results
      ops_done, overflows   counters
      rise           in   return the rising-edge capture instead of the falling-edge one
      miso_s, busy, last_tx, cap_f, cap_r, xfers, hi_cnt, hi_last, hi_ever   instrumentation (MISO activity)
      busy_wr, cur_word, wr_stb, wr_word   the snoop (snoop=True): wr_stb is one clock when an AD9361 op has gone out
      poll_req, poll_urg, poll_rx (in), poll_start, poll_done, poll_data (out)   the poll (poll=True): a one-byte read
                     of poll_regs[0] (poll_rx: [1]) slipped in BETWEEN host ops, never inside one: from idle when
                     poll_req and no host op can be taken, or poll_urg (then before the next host op); from a host wait
                     op on poll_urg (the wait resumes after it, a poll longer). It moves no host-visible state: no reply,
                     result, counter, capture or hi_* update, no wr_stb, no busy_wr. poll_start at the launch, poll_done
                     with poll_data (the falling-edge capture whatever `rise` says) after the transfer."""

    def __init__(self, op_depth=1024, max_results=31, clocks_per_us=100, snoop=False, poll=False, poll_div_min=9,
                 poll_regs=(POLL_TX_REG, POLL_RX_REG), reply_type=0):
        self.op_depth, self.max_results, self.cpu = op_depth, max_results, clocks_per_us
        self.reply_type = reply_type
        self.op_valid = Signal(); self.op_data = Signal(32); self.op_last = Signal(); self.op_tag = Signal(8)
        self.div = Signal(16, init=49)
        self.sclk = Signal(); self.mosi = Signal(); self.miso = Signal(); self.sen = Signal(2, init=3)
        # reply
        self.r_valid = Signal(); self.r_type = Signal(8); self.r_arg = Signal(8); self.r_n = Signal(6)
        self.r_idx = Signal(6); self.r_data = Signal(32); self.r_done = Signal()
        self.ops_done = Signal(32); self.overflows = Signal(32)
        # instrumentation
        self.rise = Signal()                 # in: return the rising-edge capture
        self.miso_s = Signal()               # out: MISO after the synchroniser (live)
        self.busy = Signal()
        self.last_tx = Signal(32); self.cap_f = Signal(24); self.cap_r = Signal(24); self.xfers = Signal(32)
        self.hi_cnt = Signal(16); self.hi_last = Signal(); self.hi_ever = Signal()
        # snoop (snoop=True): the AD9361 op on the wire (busy_wr while it is being sent, cur_word its 24 bits) and a
        # one-clock strobe when an AD9361 op has gone out (wr_stb, with wr_word). snoop=False leaves them undriven.
        self.snoop = snoop
        self.busy_wr = Signal(); self.cur_word = Signal(24); self.wr_stb = Signal(); self.wr_word = Signal(24)
        # background poll (poll=True): a one-byte AD9361 read slipped in between host ops (see the class docstring)
        self.poll = poll
        self.poll_div_min = poll_div_min
        self.poll_regs = tuple(poll_regs)
        self.poll_req = Signal(); self.poll_urg = Signal(); self.poll_rx = Signal()
        self.poll_start = Signal(); self.poll_done = Signal(); self.poll_data = Signal(8)

    def elaborate(self, platform):
        m = Module()
        m.submodules.q = q = SyncFIFOBuffered(width=41, depth=self.op_depth)
        m.d.comb += [q.w_data.eq(Cat(self.op_data, self.op_last, self.op_tag)), q.w_en.eq(self.op_valid)]
        with m.If(self.op_valid & ~q.w_rdy):
            m.d.sync += self.overflows.eq(self.overflows + 1)
        miso_s = self.miso_s
        m.submodules.miso_sync = FFSynchronizer(self.miso, miso_s, stages=2)
        op = Signal(32); last = Signal(); tag = Signal(8)
        sh = Signal(24); cap = Signal(24); capr = Signal(24); bit = Signal(5); ph = Signal(16); us = Signal(24); sub = Signal(8)
        res = Array([Signal(24, name=f"spi_res{i}") for i in range(self.max_results)])
        nres = Signal(6); nops = Signal(16); trunc = Signal(); ovf_seen = Signal()
        m.d.comb += [self.r_type.eq(self.reply_type), self.r_arg.eq(tag), self.r_n.eq(nres + 1)]
        with m.If(self.r_idx == 0):
            m.d.comb += self.r_data.eq(Cat(nops, nres, C(0, 2), trunc, ovf_seen, C(0, 6)))
        with m.Else():
            m.d.comb += self.r_data.eq(res[(self.r_idx - 1)[0:5]])
        with m.If(self.op_valid & ~q.w_rdy):
            m.d.sync += ovf_seen.eq(1)
        tick = ph == self.div
        if self.poll:
            poll_tx_reg, poll_rx_reg = self.poll_regs
            pol = Signal(name="spi_pol"); resume = Signal(name="spi_resume")
            pword = Mux(self.poll_rx, C(poll_rx_reg << 8, 24), C(poll_tx_reg << 8, 24))     # read: [23] = 0
            div_low = self.div < self.poll_div_min
            plow = Signal(name="spi_poll_div_low")          # SPI_DIV below the minimum during this poll
            with m.If(pol & div_low):
                m.d.sync += plow.eq(1)

            def launch(res):
                m.d.comb += self.poll_start.eq(1)
                m.d.sync += [pol.eq(1), resume.eq(res), sh.eq(pword), bit.eq(0), cap.eq(0), ph.eq(0),
                             self.sen.eq(2), self.mosi.eq(pword[23]), plow.eq(div_low)]
                m.next = "SETUP"

        def finish():
            stmts = [nops.eq(nops + 1), self.ops_done.eq(self.ops_done + 1)]
            return stmts

        with m.FSM(name="spi") as fsm:       # (fsm: the snoop's busy_wr)
            with m.State("IDLE"):
                m.d.sync += [self.sclk.eq(0), self.sen.eq(3)]
                host_ok = q.r_rdy & ~self.r_valid
                if self.poll:       # urgent: before the next host op; else only when no host op can be taken
                    go_poll = self.poll_urg | (self.poll_req & ~host_ok)
                    with m.If(go_poll):
                        launch(0)
                    host_ok = host_ok & ~go_poll
                with m.If(host_ok):
                    m.d.comb += q.r_en.eq(1)
                    d = q.r_data
                    m.d.sync += [op.eq(d[0:32]), last.eq(d[32]), tag.eq(d[33:41]), ph.eq(0)]
                    with m.If(d[28:31] == SPI_WAIT):
                        m.d.sync += [us.eq(d[0:24]), sub.eq(0)]
                        m.next = "WAIT"
                    with m.Else():
                        m.d.sync += [sh.eq(d[0:24]), bit.eq(0), cap.eq(0), capr.eq(0), self.hi_cnt.eq(0),
                                     self.last_tx.eq(d[0:32]), *([pol.eq(0)] if self.poll else []),
                                     self.sen.eq(Mux(d[28:31] == SPI_MODE0, 1, 2)), self.mosi.eq(d[23])]
                        m.next = "SETUP"
            with m.State("SETUP"):                 # CS low, first bit on MOSI, half a period
                m.d.sync += ph.eq(ph + 1)
                with m.If(tick):
                    m.d.sync += [ph.eq(0), self.sclk.eq(1), capr.eq(Cat(miso_s, capr[0:23]))]
                    m.next = "HIGH"
            # Launch edge per chip: the AD9361 samples SPI_DI at the FALLING edge (UG-570), so its bits are launched at
            # the rising edge; the ADF4001 latches DATA at the RISING edge with 25 ns of hold (datasheet t3), so its bits
            # are launched at the falling edge (SPI mode 0). The first bit is on MOSI before the first rising edge either
            # way (SETUP).
            launch_fall = (op[28:31] == SPI_MODE0) & ~pol if self.poll else op[28:31] == SPI_MODE0
            with m.State("HIGH"):
                m.d.sync += ph.eq(ph + 1)
                with m.If(tick):                   # falling edge
                    m.d.sync += [ph.eq(0), self.sclk.eq(0), cap.eq(Cat(miso_s, cap[0:23])), bit.eq(bit + 1)]
                    with m.If(bit == 23):
                        m.next = "LAST"
                    with m.Else():
                        with m.If(launch_fall):
                            m.d.sync += [sh.eq(sh << 1), self.mosi.eq(sh[22])]
                        m.next = "LOW"
            with m.State("LOW"):
                m.d.sync += ph.eq(ph + 1)
                with m.If(tick):                   # rising edge
                    m.d.sync += [ph.eq(0), self.sclk.eq(1), capr.eq(Cat(miso_s, capr[0:23]))]
                    with m.If(~launch_fall):
                        m.d.sync += [sh.eq(sh << 1), self.mosi.eq(sh[22])]
                    m.next = "HIGH"
            with m.State("LAST"):                  # half a period after the last falling edge, then CS high
                m.d.sync += ph.eq(ph + 1)
                with m.If(tick):
                    m.d.sync += [ph.eq(0), self.sen.eq(3), self.mosi.eq(0)]
                    m.next = "GAP"
            def gap_host():
                if self.snoop: m.d.comb += self.wr_stb.eq(op[28:31] == SPI_AD9361)
                m.d.sync += finish()
                m.d.sync += [self.cap_f.eq(cap), self.cap_r.eq(capr), self.xfers.eq(self.xfers + 1),
                             self.hi_last.eq(self.hi_cnt != 0)]
                with m.If(op[31]):
                    with m.If(nres < self.max_results):
                        m.d.sync += [res[nres[0:5]].eq(Mux(self.rise, capr, cap)), nres.eq(nres + 1)]
                    with m.Else():
                        m.d.sync += trunc.eq(1)
                m.next = "DONE"

            with m.State("GAP"):
                m.d.sync += ph.eq(ph + 1)
                with m.If(tick):
                    if self.poll:
                        with m.If(pol):         # the poll's byte; back to the host's WAIT op if it was taken from one
                            m.d.comb += [self.poll_done.eq(1),
                                         self.poll_data.eq(Mux(plow | div_low, 0, cap[0:8]))]
                            m.d.sync += pol.eq(0)
                            with m.If(resume):
                                m.next = "WAIT"
                            with m.Else():
                                m.next = "IDLE"
                        with m.Else():
                            gap_host()
                    else:
                        gap_host()
            with m.State("WAIT"):
                m.d.comb += self.busy.eq(1)
                m.d.sync += sub.eq(sub + 1)
                with m.If(sub == self.cpu - 1):
                    m.d.sync += [sub.eq(0), us.eq(us - 1)]
                with m.If(us == 0):
                    m.d.sync += finish()
                    m.next = "DONE"
                if self.poll:
                    with m.Elif(self.poll_urg):
                        launch(1)
            with m.State("DONE"):
                with m.If(last):
                    m.d.sync += self.r_valid.eq(1)
                m.next = "IDLE"
        if self.snoop:                       # busy_wr: an AD9361 host op on the wire (never the poll's byte)
            on_wire = fsm.ongoing("SETUP") | fsm.ongoing("HIGH") | fsm.ongoing("LOW") | fsm.ongoing("LAST") | \
                fsm.ongoing("GAP")
            m.d.comb += [self.cur_word.eq(op[0:24]), self.wr_word.eq(op[0:24]),
                         self.busy_wr.eq(((op[28:31] == SPI_AD9361) & ~pol & on_wire) if self.poll else
                                         ((op[28:31] == SPI_AD9361) & on_wire))]
        with m.If(self.r_done):
            m.d.sync += [self.r_valid.eq(0), nres.eq(0), nops.eq(0), trunc.eq(0), ovf_seen.eq(0)]
        with m.If(~self.sen.all()):
            m.d.comb += self.busy.eq(1)
            with m.If((miso_s & ~self.hi_cnt.all() & ~pol) if self.poll else (miso_s & ~self.hi_cnt.all())):
                m.d.sync += self.hi_cnt.eq(self.hi_cnt + 1)
        with m.If(miso_s):
            m.d.sync += self.hi_ever.eq(1)
        return m

