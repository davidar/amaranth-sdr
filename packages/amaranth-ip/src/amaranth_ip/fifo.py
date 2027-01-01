"""FrameFifo: a word FIFO for a stream of frames, each word with its `last` and its frame's length.

It goes in front of a block that takes one frame at a time and stalls its input while it answers (a responder): the
stall then does not reach the source, nor any other consumer of the same stream, until the FIFO is full. From there on
it stalls exactly as without the FIFO.
"""
from amaranth import *


class FrameFifo(Elaboratable):
    """Ports (domain "sync"): i_data (32), i_last, i_valid, i_ready, i_len (16, the frame's length in bytes, held for
    the whole frame) in; the same as o_* out; hwm (out): the FIFO's high-water mark in words.
    depth: words. i_ready is the FIFO's room only and does not depend on i_valid, so the input may be one branch of a
    fork; o_len is the length stored with each word."""

    def __init__(self, depth=1024):
        self.depth = depth
        self.i_data = Signal(32); self.i_last = Signal(); self.i_valid = Signal(); self.i_ready = Signal()
        self.i_len = Signal(16)
        self.o_data = Signal(32); self.o_last = Signal(); self.o_valid = Signal(); self.o_ready = Signal()
        self.o_len = Signal(16)
        self.hwm = Signal(range(depth + 2))

    def elaborate(self, platform):
        from amaranth.lib.fifo import SyncFIFOBuffered
        m = Module()
        m.submodules.fifo = f = SyncFIFOBuffered(width=32 + 1 + 16, depth=self.depth)
        m.d.comb += [f.w_data.eq(Cat(self.i_data, self.i_last, self.i_len)), f.w_en.eq(self.i_valid),
                     self.i_ready.eq(f.w_rdy),
                     self.o_data.eq(f.r_data[0:32]), self.o_last.eq(f.r_data[32]), self.o_len.eq(f.r_data[33:49]),
                     self.o_valid.eq(f.r_rdy), f.r_en.eq(self.o_ready)]
        with m.If(f.level > self.hwm):
            m.d.sync += self.hwm.eq(f.level)
        return m
