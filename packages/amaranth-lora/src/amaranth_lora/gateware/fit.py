# SPDX-License-Identifier: MIT
"""Fitting LoraRx and LoraTx into a design whose clock is much faster than the LoRa channel.

SlowRx    LoraRx between boundary registers, made to run under one clock enable. LoraRx's header decoder and timing
          estimates are single-step logic of about 20 ns on a Kintex-7 by a Yosys estimate; its samples come many
          clocks apart. Wrapped in ``EnableInserter(ce)`` with ``ce`` high one clock in ``div``, every register
          inside loads on that clock only, so register to register the logic has ``div`` clock periods, and the
          tools can be told so (``multicycle_xdc``). LoraRx needs 8 of ITS clocks per input sample: with the enable
          that is ``8 * div`` system clocks between two channel samples.

TxPlayer  LoraTx's samples (2^os_log a chip) carried up to a sample every second clock: between two of them the
          output moves in a straight line over ``hold`` output samples, and the frame ramps up from 0 and down to 0
          the same way. Output is signed 12 bits.

A receive chain in front of SlowRx, as built and run on a 60 MS/s radio (one sample every second 120 MHz clock):
a tunable down-converter to 2 samples a chip whose filter passes 0.8 BW and stops at 1.2 BW (amaranth_dsp
TunableDdc; one more halving, amaranth_dsp HalfDec, for channels narrower than its slowest ratio gives), a one-sample
holding register that keeps a channel sample until the next enabled clock (``SlowRx.valid`` high until ``ce``), and
SlowRx with ``div = 3``.

    ce = Signal(); n = Signal(range(3))
    m.d.sync += [n.eq(Mux(n == 2, 0, n + 1)), ce.eq(n == 0)]
    m.submodules.rxs = rx = EnableInserter(ce)(SlowRx(sf_max=9))
    with m.If(ddc.stb):
        m.d.sync += [pend.eq(1), held_i.eq(ddc.i), held_q.eq(ddc.q)]
    with m.Elif(ce):
        m.d.sync += pend.eq(0)
    m.d.comb += [rx.i_in.eq(held_i), rx.q_in.eq(held_q), rx.valid.eq(pend)]

SlowRx's outputs change on the clock after an enabled one; its strobes (frame_stb, stb, eof) then stay for ``div``
clocks, so a user takes them on the clock after ``ce`` only (``fresh`` = ``ce`` delayed by one clock).
"""
from amaranth import *
from amaranth.lib.fifo import SyncFIFOBuffered

from .lorarx import LoraRx
from .loratx import LoraTx


def multicycle_xdc(cells, div):
    """Vivado constraints for a SlowRx whose registers match the cell name pattern ``cells`` (for example
    ``*lora/rxs/*``) and load on one clock in ``div``. The enable itself and what enters or leaves the boundary
    registers stay single-cycle."""
    sel = "[get_cells -hierarchical -filter {NAME =~ %s && IS_SEQUENTIAL}]" % cells
    return ("set_multicycle_path %d -setup -from %s -to %s\n" % (div, sel, sel) +
            "set_multicycle_path %d -hold -from %s -to %s\n" % (div - 1, sel, sel))


class SlowRx(Elaboratable):
    """LoraRx between boundary registers. Use as ``EnableInserter(ce)(SlowRx(...))``. Ports: LoraRx's own, by name."""
    IN = ("i_in", "q_in", "valid", "sf", "ldro", "li_reduced", "implicit", "impl_len", "impl_cr", "impl_crc")
    OUT = ("frame_stb", "hdr_ok", "hdr_len", "hdr_cr_field", "hdr_crc", "cfo", "shift", "sync0", "sync1", "n_pre",
           "payload_pos", "n_sym", "data", "stb", "eof", "crc_ok", "has_crc", "cw_errors")

    def __init__(self, sf_min=7, sf_max=12):
        self.rx = LoraRx(sf_min=sf_min, sf_max=sf_max)
        for n in self.IN + self.OUT:
            setattr(self, n, Signal.like(getattr(self.rx, n), name=n, init=0))

    def elaborate(self, platform):
        m = Module()
        m.submodules.rx = self.rx
        for n in self.IN:
            r = Signal.like(getattr(self.rx, n), name=n + "_r")
            m.d.sync += r.eq(getattr(self, n))
            m.d.comb += getattr(self.rx, n).eq(r)
        m.d.sync += [getattr(self, n).eq(getattr(self.rx, n)) for n in self.OUT]
        return m


class TxPlayer(Elaboratable):
    """LoraTx's samples at one output sample every second clock (``stb``), from the first one on without a gap.

    start   one clock: send the frame loaded into ``tx`` (its own ports: payload bytes, sf, cr, length, ...)
    kill    stop at once (held or pulsed); nothing more leaves
    hold    output samples per LoraTx sample (>= 2): the output rate is hold * 2^os_log samples a chip
    step    65536 / hold, rounded down: the line's slope per output sample
    busy    start to the last output; air: samples are leaving; done: one clock after the last
    i, q    signed 12 bits, valid with stb
    """

    def __init__(self, sf_max=12, os_log=3):
        self.tx = LoraTx(sf_max=sf_max, os_log=os_log)
        self.start = Signal(); self.kill = Signal(); self.hold = Signal(8); self.step = Signal(16)
        self.busy = Signal(); self.air = Signal(); self.i = Signal(signed(12)); self.q = Signal(signed(12))
        self.stb = Signal(); self.done = Signal()

    def elaborate(self, platform):
        m = Module()
        rst = self.kill | self.done
        m.submodules.tx = tx = ResetInserter(rst)(self.tx)
        # LoraTx makes a sample in 3 clocks and pauses for up to 4 more between chirps; 2 x hold >= 6 clocks are
        # there on average, and the FIFO starts full
        m.submodules.fifo = fifo = ResetInserter(rst)(SyncFIFOBuffered(width=32, depth=16))
        m.d.comb += [fifo.w_data.eq(Cat(tx.i_out, tx.q_out)), fifo.w_en.eq(tx.valid), tx.ready.eq(fifo.w_rdy),
                     tx.start.eq(self.start)]
        tick = Signal(); k = Signal(8); first = Signal(); ending = Signal()
        tgt = [Signal(signed(16), name=f"tgt_{n}") for n in "iq"]           # where the current line ends
        nxt = [Signal(signed(16), name=f"nxt_{n}") for n in "iq"]
        slope = [Signal(signed(34), name=f"slope_{n}") for n in "iq"]
        cur = [Signal(signed(34), name=f"cur_{n}") for n in "iq"]
        acc = [Signal(signed(34), name=f"acc_{n}") for n in "iq"]
        have = Signal()
        m.d.comb += have.eq(fifo.r_rdy)
        for n in range(2):
            m.d.comb += nxt[n].eq(Mux(have, fifo.r_data.word_select(n, 16), 0))      # past the last sample: to 0
            m.d.sync += slope[n].eq((nxt[n] - tgt[n]) * self.step)
        m.d.sync += [self.stb.eq(0), self.done.eq(0)]
        with m.If(self.start):
            m.d.sync += self.busy.eq(1)
        with m.If(self.busy & ~self.air):
            m.d.sync += [tick.eq(0), k.eq(0), first.eq(1), ending.eq(0)] + [s.eq(0) for s in tgt + acc]
            with m.If(~fifo.w_rdy):                                          # full: 16 samples ahead
                m.d.sync += self.air.eq(1)
        with m.If(self.air):
            m.d.sync += tick.eq(~tick)
            with m.If(tick):
                m.d.sync += self.stb.eq(1)
                m.d.sync += [k.eq(k + 1), first.eq(0)]
                with m.If(first):                                            # a new line, from exactly the last target
                    m.d.comb += fifo.r_en.eq(1)
                    m.d.sync += ending.eq(~have)
                    for n in range(2):
                        m.d.sync += [acc[n].eq((tgt[n] << 16) + slope[n]), cur[n].eq(slope[n]), tgt[n].eq(nxt[n])]
                with m.Else():
                    for n in range(2):
                        m.d.sync += acc[n].eq(acc[n] + cur[n])
                with m.If(k + 1 == self.hold):
                    m.d.sync += [k.eq(0), first.eq(1)]
                    with m.If(ending):
                        m.d.sync += [self.air.eq(0), self.busy.eq(0), self.done.eq(1)]
        m.d.comb += [self.i.eq(acc[0] >> 20), self.q.eq(acc[1] >> 20)]
        with m.If(self.kill):
            m.d.sync += [self.busy.eq(0), self.air.eq(0), self.stb.eq(0), self.done.eq(0)]
        return m
