"""BLE LE 1M transmitter: BleFramer (PDU bytes -> air bits) and BleTx (BleFramer + GfskMod: PDU bytes in, 60 MS/s
constant-envelope baseband out).

BleFramer: preamble (0xAA or 0x55 from AA bit 0), access address LSB first, PDU bytes from the valid/ready/last
stream (CRC-24 accumulated and whitening applied on the fly), 24 CRC bits (whitened), as a symbol stream with the
handshake amaranth_dsp.gfsk.GfskMod consumes (`sym_bit`, `sym_last` out, `sym_take` in). The caller starts each
frame: `pending` says a first byte is buffered, `begin` (one clock) starts the frame (channel index and CRC init are
sampled then; the access address is read as its bits go out, so hold it for the frame), and `done` (one clock, the
modulator's) ends it.

BleTx: a BleFramer in front of a GfskMod at its defaults (BLE 1M: 60 samples per symbol, one sample every second
clock, Gaussian BT = 0.5 pulse truncated to three symbols, h = 0.5, 20-bit phase accumulator, 1024-entry cosine
table, 12-bit amplitude). Output samples = 60 per air bit; `busy` is high from the first accepted byte until the
last sample has left.

Input timing: `ready` is high whenever the one-byte buffer is empty; the next byte is needed by the
end of the current one (8 us). If it is not there (underrun) the frame is closed early with the CRC
of what was sent, so the receiver sees a frame whose length field does not match.
`tx_model` in model.py is BleTx sample for sample.
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from amaranth_dsp.gfsk import GfskMod

AA_ADV = 0x8E89BED6
SPS = 60


class BleFramer(wiring.Component):
    """PDU bytes -> the air bits of one LE 1M packet, as a symbol stream for GfskMod (see the module docstring)."""

    def __init__(self):
        super().__init__({
            "data": In(8), "valid": In(1), "ready": Out(1), "last": In(1),
            "access_address": In(32, init=AA_ADV),
            "channel_index": In(6, init=37),
            "crc_init": In(24, init=0x555555),
            "pending": Out(1), "begin": In(1), "done": In(1),
            "sym_bit": Out(1), "sym_last": Out(1), "sym_take": In(1),
        })

    def elaborate(self, platform):
        m = Module()

        # ------------------------------------------------------------ input buffer
        nbuf = Signal(8); nbuf_v = Signal(); nbuf_last = Signal(); seen_last = Signal()
        m.d.comb += [self.ready.eq(~nbuf_v & ~seen_last), self.pending.eq(nbuf_v)]
        take = Signal()
        m.d.comb += take.eq(self.valid & self.ready)
        with m.If(take):
            m.d.sync += [nbuf.eq(self.data), nbuf_v.eq(1), nbuf_last.eq(self.last), seen_last.eq(self.last)]

        # ------------------------------------------------------------ bit generator
        G_PRE, G_AA, G_PDU, G_CRC, G_TAIL = range(5)
        gst = Signal(3); gcnt = Signal(5)
        sh = Signal(8); cur_last = Signal()
        wl = Signal(7); crc = Signal(24)
        aa = self.access_address
        with m.Switch(gst):
            with m.Case(G_PRE):
                m.d.comb += self.sym_bit.eq(aa[0] ^ gcnt[0])
            with m.Case(G_AA):
                m.d.comb += self.sym_bit.eq(aa.bit_select(gcnt, 1))
            with m.Case(G_PDU):
                m.d.comb += self.sym_bit.eq(sh[0] ^ wl[6])
            with m.Case(G_CRC):
                m.d.comb += [self.sym_bit.eq(crc[0] ^ wl[6]), self.sym_last.eq(gcnt == 23)]

        wl_next = Cat(wl[6], wl[0], wl[1], wl[2], wl[3] ^ wl[6], wl[4], wl[5])

        def load_byte():
            return [sh.eq(nbuf), cur_last.eq(nbuf_last), nbuf_v.eq(0)]

        with m.If(self.sym_take):
            with m.Switch(gst):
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
                            m.d.sync += gst.eq(G_CRC)
                with m.Case(G_CRC):
                    m.d.sync += [crc.eq(crc >> 1), wl.eq(wl_next), gcnt.eq(gcnt + 1)]
                    with m.If(gcnt == 23):
                        m.d.sync += [gst.eq(G_TAIL), gcnt.eq(0)]

        # ------------------------------------------------------------ frame start / end
        chn = self.channel_index
        ci = self.crc_init
        with m.If(self.begin):
            m.d.sync += [
                gst.eq(G_PRE), gcnt.eq(0),
                wl.eq(Cat(Const(1, 1), chn[5], chn[4], chn[3], chn[2], chn[1], chn[0])),
                crc.eq(Cat(*[ci[23 - n] for n in range(24)])),
            ]
        with m.If(self.done):
            m.d.sync += seen_last.eq(0)
        return m


class BleTx(wiring.Component):
    """BleFramer + GfskMod (see the module docstring)."""

    def __init__(self):
        super().__init__({
            "data": In(8), "valid": In(1), "ready": Out(1), "last": In(1),
            "access_address": In(32, init=AA_ADV),
            "channel_index": In(6, init=37),
            "crc_init": In(24, init=0x555555),
            "i": Out(signed(16)), "q": Out(signed(16)), "stb": Out(1),
            "busy": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        m.submodules.framer = fr = BleFramer()
        m.submodules.mod = mod = GfskMod(SPS)
        m.d.comb += [
            fr.data.eq(self.data), fr.valid.eq(self.valid), self.ready.eq(fr.ready), fr.last.eq(self.last),
            fr.access_address.eq(self.access_address), fr.channel_index.eq(self.channel_index),
            fr.crc_init.eq(self.crc_init),
            mod.start.eq(~mod.active & fr.pending), fr.begin.eq(mod.start), fr.done.eq(mod.done),
            mod.bit.eq(fr.sym_bit), mod.carrier.eq(0), mod.last.eq(fr.sym_last), fr.sym_take.eq(mod.take),
            self.i.eq(mod.i), self.q.eq(mod.q), self.stb.eq(mod.stb), self.busy.eq(mod.busy),
        ]
        return m
