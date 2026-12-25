# SPDX-License-Identifier: MIT
"""The AD9361 receive gain as the host last set it, recovered from the SPI traffic, for logic in another clock domain.

  RxGainSnoop  watches `SpiMaster`'s completed AD9361 writes (its wr_stb / wr_word snoop tap) and keeps the manual
               full-table gain index of one receiver, with a valid bit that drops while an AGC owns the gain
  GainXfer     a word crossing between clock domains by a toggle handshake (no torn words; re-converges by itself
               after either side's reset)
  RxGainPath   both: the snoop in "sync" (the SPI master's clock), the value in another domain

Behaviour and limits: docs/CONTROL.md section 3.
"""
from amaranth.hdl import Cat, Elaboratable, Module, Signal
from amaranth.lib.cdc import FFSynchronizer

__all__ = ["RxGainSnoop", "GainXfer", "RxGainPath", "REG_RX1_GAIN", "REG_RX2_GAIN", "REG_GAIN_MODE", "REG_SPI_CONF",
           "RX_GAIN_REGS"]

REG_RX1_GAIN = 0x109            # Rx1 manual full-table gain index (UG-671)
REG_RX2_GAIN = 0x10C            # Rx2 manual full-table gain index
REG_GAIN_MODE = 0x0FA           # gain control mode: [1:0] Rx1, [3:2] Rx2 (0 = manual)
REG_SPI_CONF = 0x000            # SPI configuration: soft reset bits 0 and 7
RX_GAIN_REGS = {1: (REG_RX1_GAIN, 0), 2: (REG_RX2_GAIN, 2)}     # receiver -> (gain register, mode field shift)


class RxGainSnoop(Elaboratable):
    """One receiver's manual gain index from the completed SPI writes ("sync", the SPI master's clock).

    value = {valid, index[6:0]}:
      - a single-byte write of `reg`: index = data[6:0], seen.
      - a single-byte write of 0x0FA: the receiver's gain control mode is [mode_shift+1:mode_shift]; anything but 0
        (manual) means an AGC owns the gain and `reg` is ignored by the chip: valid drops until a write puts the
        receiver back in manual (then the index last written holds again, as on the chip).
      - the chip in reset (`resetb` low) or a soft reset (0x000 with bit 0 or 7): value 0, mode manual.
      valid = seen and manual; the reset value is invalid until the first write of `reg`.
    Not seen: writes that bypass the SPI master (a bit-banged port), multi-byte writes (the index must be written as a
    single-byte op), and gain changes made by the chip's gain-control pins.

    Parameters: reg (default 0x10C, Rx2), mode_shift (default 2, Rx2's mode field); RX_GAIN_REGS maps a receiver number
    to the pair.
    Ports: wr_stb, wr_word[23:0] (in, SpiMaster's snoop), resetb (in, the chip's RESETB), value[7:0] (out)."""

    def __init__(self, reg=REG_RX2_GAIN, mode_shift=2):
        self.reg, self.mode_shift = reg, mode_shift
        self.wr_stb = Signal(); self.wr_word = Signal(24); self.resetb = Signal()
        self.value = Signal(8)

    def elaborate(self, platform):
        m = Module()
        w = self.wr_word
        wr1 = self.wr_stb & w[23] & (w[20:23] == 0)
        addr, data = w[8:18], w[0:8]
        idx = Signal(7); seen = Signal(); manual = Signal(init=1)
        with m.If(~self.resetb | (wr1 & (addr == REG_SPI_CONF) & (data[0] | data[7]))):
            m.d.sync += [idx.eq(0), seen.eq(0), manual.eq(1)]
        with m.Elif(wr1 & (addr == self.reg)):
            m.d.sync += [idx.eq(data[0:7]), seen.eq(1)]
        with m.Elif(wr1 & (addr == REG_GAIN_MODE)):
            m.d.sync += manual.eq(data[self.mode_shift:self.mode_shift + 2] == 0)
        m.d.comb += self.value.eq(Cat(idx, seen & manual))
        return m


class GainXfer(Elaboratable):
    """A `width`-bit word from `i_domain` to `o_domain` by a toggle handshake.

    The sender holds a copy (stable while a transfer is in flight) and toggles req; req crosses through two flops; the
    receiver loads the held copy on the toggle and returns ack through two flops. A new transfer starts whenever the
    last one is acknowledged, changed or not, so the receiver re-converges by itself after either domain's reset. The
    value seen in `o_domain` is always one the sender held whole: no torn bits. Latency: a change reaches o_data within
    two round trips (about 4 clocks of each domain each).

    Ports: i_data (in, i_domain), o_data (out, o_domain; reset value 0 until the first transfer lands)."""

    def __init__(self, width=8, i_domain="sync", o_domain="fast"):
        self.width, self.i_domain, self.o_domain = width, i_domain, o_domain
        self.i_data = Signal(width); self.o_data = Signal(width)

    def elaborate(self, platform):
        m = Module()
        held = Signal(self.width)
        req = Signal(); req_s = Signal(); req_d = Signal(); ack = Signal(); ack_s = Signal()
        m.submodules.req_sync = FFSynchronizer(req, req_s, o_domain=self.o_domain, stages=2)
        m.submodules.ack_sync = FFSynchronizer(ack, ack_s, o_domain=self.i_domain, stages=2)
        with m.If(req == ack_s):
            m.d[self.i_domain] += [held.eq(self.i_data), req.eq(~req)]
        m.d[self.o_domain] += req_d.eq(req_s)
        with m.If(req_s != req_d):
            m.d[self.o_domain] += [self.o_data.eq(held), ack.eq(req_s)]
        return m


class RxGainPath(Elaboratable):
    """RxGainSnoop + GainXfer: SpiMaster's snoop and RESETB in ("sync"), the value out in `o_domain`.

    Parameters: o_domain (default "fast"), rx (the AD9361 receiver, 1 or 2: RX_GAIN_REGS).
    Ports: wr_stb, wr_word, resetb (in, "sync"); value_sync (out, "sync"); value (out, o_domain)."""

    def __init__(self, o_domain="fast", rx=2):
        if rx not in RX_GAIN_REGS: raise ValueError("rx is 1 or 2, not %r" % (rx,))
        self.o_domain, self.rx = o_domain, rx
        self.wr_stb = Signal(); self.wr_word = Signal(24); self.resetb = Signal()
        self.value_sync = Signal(8)          # the snoop's value in "sync"
        self.value = Signal(8)               # in o_domain

    def elaborate(self, platform):
        m = Module()
        m.submodules.snoop = sn = RxGainSnoop(*RX_GAIN_REGS[self.rx])
        m.submodules.xfer = x = GainXfer(8, "sync", self.o_domain)
        m.d.comb += [sn.wr_stb.eq(self.wr_stb), sn.wr_word.eq(self.wr_word), sn.resetb.eq(self.resetb),
                     self.value_sync.eq(sn.value), x.i_data.eq(sn.value), self.value.eq(x.o_data)]
        return m
