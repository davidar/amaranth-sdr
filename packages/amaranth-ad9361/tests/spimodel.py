# SPDX-License-Identifier: MIT
"""Simulation models of the two SPI slaves `SpiMaster` talks to, for the control-block tests."""


class Ad9361SpiModel:
    """The AD9361's SPI as the master sees it (4-wire, 24-bit transfers: [23] write, [22:8] register (10 bits used),
    [7:0] data). Edges as UG-570: the chip SAMPLES SPI_DI at the falling edge and LAUNCHES SPI_DO at the rising edge
    (read data MSB first from the 17th rising edge). A master that changes MOSI at the falling edge races this model
    exactly as it races the chip. `regs` is the register file; `log` lists ("r"|"w", reg, data) per transfer."""

    def __init__(self, regs=None):
        self.regs = dict(regs or {}); self.log = []

    async def run(self, ctx, d):
        sclk_p = 0; sen_p = 1; sh = 0; nr = 0; nf = 0; addr = None; rd = False
        while True:
            await ctx.tick()
            sen = ctx.get(d.sen) & 1; sclk = ctx.get(d.sclk); mosi = ctx.get(d.mosi)
            if sen_p and not sen:
                sh = 0; nr = 0; nf = 0; rd = False
            if not sen:
                if sclk and not sclk_p:                       # rising edge: the chip launches read data
                    nr += 1
                    if rd and 17 <= nr <= 24:
                        ctx.set(d.miso, (self.regs.get(addr, 0) >> (24 - nr)) & 1)
                if sclk_p and not sclk:                       # falling edge: the chip samples MOSI
                    sh = (sh << 1) | mosi; nf += 1
                    if nf == 16:
                        rd = not (sh >> 15) & 1; addr = sh & 0x3FF
            if not sen_p and sen and nf == 24:
                if not rd:
                    self.regs[sh >> 8 & 0x3FF] = sh & 0xFF
                self.log.append(("r" if rd else "w", sh >> 8 & 0x3FF, sh & 0xFF))
            sen_p, sclk_p = sen, sclk


class Mode0SpiModel:
    """A select-1 device of the ADF4001 kind: DATA is latched into a 24-bit shift register on the CLK RISING edge and
    the word moves to a latch on the rising edge of LE (select 1 going high). MOSI must be stable at the rising edge:
    a master that launches at the rising edge races this model."""

    def __init__(self):
        self.words = []

    async def run(self, ctx, d):
        sh = 0; n = 0; sen_p = 1; sclk_p = 0
        while True:
            await ctx.tick()
            sen = (ctx.get(d.sen) >> 1) & 1; sclk = ctx.get(d.sclk); mosi = ctx.get(d.mosi)
            if sen_p and not sen: sh = 0; n = 0
            if not sen and sclk and not sclk_p:
                sh = (sh << 1) | mosi; n += 1
            if not sen_p and sen and n == 24: self.words.append(sh)
            sen_p, sclk_p = sen, sclk
