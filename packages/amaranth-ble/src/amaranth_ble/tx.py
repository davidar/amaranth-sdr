"""BLE LE 1M GFSK modulator: PDU bytes in, 60 MS/s constant-envelope baseband out.

Bit generator: preamble (0xAA or 0x55 from AA bit 0), access address LSB first, PDU bytes from the
valid/ready/last stream (CRC-24 accumulated and whitening applied on the fly), 24 CRC bits (whitened).
Symbol engine: 60 samples per symbol, one sample every second clock. The phase step for each sample
comes from a 512 x 14 ROM indexed by (b_prev, b_cur, b_next, j): the Gaussian (BT = 0.5) frequency
pulse truncated to three symbols, scaled so a symbol advances the phase by exactly h*pi = pi/2.
A 20-bit phase accumulator drives a 1024-entry cosine table (12-bit amplitude, two read ports for
cos and sin). Output samples = 60 per air bit; `busy` is high from the first accepted byte until the
last sample has left.

Input timing: `ready` is high whenever the one-byte buffer is empty; the next byte is needed by the
end of the current one (8 us). If it is not there (underrun) the frame is closed early with the CRC
of what was sent, so the receiver sees a frame whose length field does not match.
`tx_model` in model.py is this block sample for sample.

Raw mode (`raw` high while the first byte is accepted): no preamble, access address, whitening or
CRC. The frame is `lead` symbols of unmodulated carrier at the channel centre, then the bytes exactly
as given, LSB first (the caller bit-reverses if the protocol is MSB first), so any 1 Mbit/s GFSK frame
can be sent, for example the proprietary 2.4 GHz framings of low-cost remote controls. `lead` must be at least 2.
"""
from amaranth import *
from amaranth.lib import wiring, memory
from amaranth.lib.wiring import In, Out

from .model import tx_inc_rom, tx_cos_table

AA_ADV = 0x8E89BED6
SPS = 60


class BleTx(wiring.Component):
    def __init__(self):
        super().__init__({
            "data": In(8), "valid": In(1), "ready": Out(1), "last": In(1),
            "access_address": In(32, init=AA_ADV),
            "channel_index": In(6, init=37),
            "crc_init": In(24, init=0x555555),
            "raw": In(1), "lead": In(8),
            "i": Out(signed(16)), "q": Out(signed(16)), "stb": Out(1),
            "busy": Out(1),
        })

    def elaborate(self, platform):
        m = Module()

        rom = tx_inc_rom(SPS, 20)
        rom_init = [0] * 512
        for pat in range(8):
            for j in range(SPS):
                rom_init[(pat << 6) | j] = int(rom[pat, j])
        m.submodules.inc = inc = memory.Memory(shape=signed(14), depth=512, init=rom_init)
        m.submodules.lut = lut = memory.Memory(shape=signed(12), depth=1024, init=tx_cos_table(10, 2047))
        inc_rd = inc.read_port(domain="sync")
        cos_rd = lut.read_port(domain="sync")
        sin_rd = lut.read_port(domain="sync")

        # ------------------------------------------------------------ input buffer
        nbuf = Signal(8); nbuf_v = Signal(); nbuf_last = Signal(); seen_last = Signal()
        m.d.comb += self.ready.eq(~nbuf_v & ~seen_last)
        take = Signal()
        m.d.comb += take.eq(self.valid & self.ready)
        with m.If(take):
            m.d.sync += [nbuf.eq(self.data), nbuf_v.eq(1), nbuf_last.eq(self.last), seen_last.eq(self.last)]

        # ------------------------------------------------------------ bit generator
        G_PRE, G_AA, G_PDU, G_CRC, G_TAIL, G_CW = range(6)
        gst = Signal(3); gcnt = Signal(5)
        israw = Signal(); cwcnt = Signal(8)        # raw mode latched per frame; carrier lead symbols sent
        sh = Signal(8); cur_last = Signal()
        wl = Signal(7); crc = Signal(24)
        aa = self.access_address
        bit = Signal()
        with m.Switch(gst):
            with m.Case(G_PRE):
                m.d.comb += bit.eq(aa[0] ^ gcnt[0])
            with m.Case(G_AA):
                m.d.comb += bit.eq(aa.bit_select(gcnt, 1))
            with m.Case(G_PDU):
                m.d.comb += bit.eq(sh[0] ^ (wl[6] & ~israw))
            with m.Case(G_CRC):
                m.d.comb += bit.eq(crc[0] ^ wl[6])
            with m.Default():
                m.d.comb += bit.eq(0)

        adv = Signal()
        wl_next = Cat(wl[6], wl[0], wl[1], wl[2], wl[3] ^ wl[6], wl[4], wl[5])

        def load_byte():
            return [sh.eq(nbuf), cur_last.eq(nbuf_last), nbuf_v.eq(0)]

        with m.If(adv):
            with m.Switch(gst):
                with m.Case(G_CW):
                    m.d.sync += cwcnt.eq(cwcnt + 1)
                    with m.If(cwcnt == self.lead - 1):
                        m.d.sync += [gst.eq(G_PDU), gcnt.eq(0)] + load_byte()
                with m.Case(G_PRE):
                    m.d.sync += gcnt.eq(gcnt + 1)
                    with m.If(gcnt == 7):
                        m.d.sync += [gst.eq(G_AA), gcnt.eq(0)]
                with m.Case(G_AA):
                    m.d.sync += gcnt.eq(gcnt + 1)
                    with m.If(gcnt == 31):
                        m.d.sync += [gst.eq(G_PDU), gcnt.eq(0)] + load_byte()
                with m.Case(G_PDU):
                    nb = sh[0] ^ crc[0]
                    crc_sh = Cat(crc[1:], Const(0, 1))
                    m.d.sync += [crc.eq(Mux(nb, crc_sh ^ 0xDA6000, crc_sh)), wl.eq(wl_next),
                                 sh.eq(sh >> 1), gcnt.eq(gcnt + 1)]
                    with m.If(gcnt[:3] == 7):
                        m.d.sync += gcnt.eq(0)
                        with m.If(~cur_last & nbuf_v):
                            m.d.sync += load_byte()
                        with m.Else():
                            m.d.sync += gst.eq(Mux(israw, G_TAIL, G_CRC))
                with m.Case(G_CRC):
                    m.d.sync += [crc.eq(crc >> 1), wl.eq(wl_next), gcnt.eq(gcnt + 1)]
                    with m.If(gcnt == 23):
                        m.d.sync += [gst.eq(G_TAIL), gcnt.eq(0)]

        # ------------------------------------------------------------ symbol engine
        S_IDLE, S_START0, S_START1, S_RUN = range(4)
        st = Signal(2)
        bp = Signal(); bc = Signal(); bn = Signal()
        cwc = Signal(); cwn = Signal()             # the current / next symbol is carrier (raw lead)
        j = Signal(6); tog = Signal(); acc = Signal(20); tails = Signal()
        va = Signal(); vl = Signal()

        chn = self.channel_index
        ci = self.crc_init
        m.d.comb += inc_rd.addr.eq(Cat(j, bp, bc, bn))
        m.d.sync += [va.eq(0), vl.eq(va), self.stb.eq(vl)]
        m.d.comb += adv.eq(0)

        with m.Switch(st):
            with m.Case(S_IDLE):
                with m.If(nbuf_v):
                    m.d.sync += [
                        st.eq(S_START0), gst.eq(Mux(self.raw, G_CW, G_PRE)), gcnt.eq(0),
                        israw.eq(self.raw), cwcnt.eq(0),
                        wl.eq(Cat(Const(1, 1), chn[5], chn[4], chn[3], chn[2], chn[1], chn[0])),
                        crc.eq(Cat(*[ci[23 - n] for n in range(24)])),
                        j.eq(0), tog.eq(0), acc.eq(0), tails.eq(0),
                    ]
            with m.Case(S_START0):
                m.d.comb += adv.eq(1)
                m.d.sync += [bc.eq(bit), bp.eq(~bit), cwc.eq(gst == G_CW), st.eq(S_START1)]
            with m.Case(S_START1):
                m.d.comb += adv.eq(1)
                m.d.sync += [bn.eq(bit), cwn.eq(gst == G_CW), st.eq(S_RUN)]
            with m.Case(S_RUN):
                m.d.sync += tog.eq(~tog)
                with m.If(tog):
                    m.d.sync += [acc.eq(Mux(cwc, acc, acc + inc_rd.data)), va.eq(1), j.eq(j + 1)]
                    with m.If(j == SPS - 1):
                        m.d.sync += [j.eq(0), bp.eq(bc), bc.eq(bn), bn.eq(bit), cwc.eq(cwn), cwn.eq(gst == G_CW)]
                        m.d.comb += adv.eq(1)
                        with m.If(gst == G_TAIL):
                            m.d.sync += tails.eq(1)
                            with m.If(tails):
                                m.d.sync += [st.eq(S_IDLE), seen_last.eq(0)]

        # phase -> I/Q (addresses from the registered accumulator, data the clock after)
        idx = acc[10:20]
        m.d.comb += [cos_rd.addr.eq(idx), sin_rd.addr.eq(idx - 256)]
        with m.If(vl):
            m.d.sync += [self.i.eq(cos_rd.data), self.q.eq(sin_rd.data)]

        m.d.comb += self.busy.eq((st != S_IDLE) | va | vl | self.stb)
        return m
