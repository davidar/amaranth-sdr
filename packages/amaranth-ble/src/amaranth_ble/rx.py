"""BLE LE 1M GFSK receiver: 4 MS/s complex in, dewhitened PDU bytes out with CRC check.

The demodulator and the search for the preamble and access address are amaranth_dsp.gfsk_rx's front end
(`gfsk_front`: CORDIC, symbol-integrated discriminator, serial correlator over the 8 preamble bits and the 32 of the
access address, then one sample in four sliced against the preamble's DC level), built into this module; it needs
27 clocks between input strobes, and the Ddc gives 30. What is BLE's is here: after a sync the bits are dewhitened,
assembled LSB first, and run through the CRC-24; the length byte sets where the CRC starts.

`rx_model` in model.py is this algorithm step for step; tests compare the two. What has to happen to the
sliced bits, and what `abort` does, is specified in spec/Link.md (Cryptol), and proved of this block for every
bit stream, sync timing and use of `abort` (formal/, `blerx_link`).
"""
import math

from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

from amaranth_dsp.gfsk_rx import gfsk_front

AA_ADV = 0x8E89BED6


class BleRx(wiring.Component):
    def __init__(self, hmax=4, cp_min=1600, caa_min=9000):
        self.hmax = hmax
        self.cp_min = cp_min
        self.caa_min = caa_min
        super().__init__({
            "i_in": In(signed(16)), "q_in": In(signed(16)), "stb_in": In(1),
            "access_address": In(32, init=AA_ADV),
            "channel_index": In(6, init=37),
            "crc_init": In(24, init=0x555555),
            "data": Out(8), "stb": Out(1),
            "sof": Out(1), "eof": Out(1), "crc_ok": Out(1),
            "rssi": Out(16),
            "abort": In(1),      # give up on the frame being received: back to sync search at once, no eof after this clock
        })

    def elaborate(self, platform):
        m = Module()
        # Configuration is registered locally: it comes from a far-away register in the top level.
        aa = Signal(32, init=AA_ADV); chn = Signal(6, init=37); ci = Signal(24, init=0x555555)
        m.d.sync += [aa.eq(self.access_address), chn.eq(self.channel_index), ci.eq(self.crc_init)]

        # bit-level state
        wl = Signal(7); crc = Signal(24); sr = Signal(8)
        bitcnt = Signal(3); bytecnt = Signal(9); length = Signal(8)
        in_crc = Signal(); crc_cnt = Signal(5); mism = Signal()

        m.d.sync += [self.stb.eq(0), self.eof.eq(0)]

        wl_init = Cat(Const(1, 1), chn[5], chn[4], chn[3], chn[2], chn[1], chn[0])
        crc_init_rev = Cat(*[ci[23 - n] for n in range(24)])

        # ---------------------------------------------------------------- demodulator, search, slicer
        f = gfsk_front(m, i_in=self.i_in, q_in=self.q_in, stb_in=self.stb_in, aa=aa, a0=aa[0], sof=self.sof, rssi=self.rssi,
                       hmax=self.hmax, cp_min=self.cp_min, caa_min=self.caa_min,
                       on_commit=[wl.eq(wl_init), crc.eq(crc_init_rev), bitcnt.eq(0), bytecnt.eq(0),
                                  in_crc.eq(0), crc_cnt.eq(0), mism.eq(0), length.eq(0)])
        searching, cand, bv, braw = f.searching, f.cand, f.bv, f.braw

        # ---------------------------------------------------------------- the bits after a sync
        with m.If(bv & ~searching):
            db = Signal()
            m.d.comb += db.eq(braw ^ wl[6])
            m.d.sync += wl.eq(Cat(wl[6], wl[0], wl[1], wl[2], wl[3] ^ wl[6], wl[4], wl[5]))
            with m.If(~in_crc):
                nb = db ^ crc[0]
                crc_sh = Cat(crc[1:], Const(0, 1))
                m.d.sync += crc.eq(Mux(nb, crc_sh ^ 0xDA6000, crc_sh))   # bit 23 set, then ^ 0x5A6000
                m.d.sync += [sr.eq(Cat(sr[1:], db)), bitcnt.eq(bitcnt + 1)]
                with m.If(bitcnt == 7):
                    byte = Cat(sr[1:], db)
                    m.d.sync += [self.data.eq(byte), self.stb.eq(1), bytecnt.eq(bytecnt + 1)]
                    with m.If(bytecnt == 1):
                        m.d.sync += length.eq(byte)
                        with m.If(byte == 0):
                            m.d.sync += in_crc.eq(1)
                    with m.Elif((bytecnt >= 2) & (bytecnt == length + 1)):
                        m.d.sync += in_crc.eq(1)
            with m.Else():
                mm = db ^ crc[0]
                m.d.sync += [crc.eq(crc >> 1), crc_cnt.eq(crc_cnt + 1), mism.eq(mism | mm)]
                with m.If(crc_cnt == 23):
                    m.d.sync += [self.eof.eq(1), self.crc_ok.eq(~(mism | mm)), searching.eq(1)]

        # abort: the caller gives up on the frame (e.g. a length check). Last, so it wins over anything above in the
        # same clock. The ring, its write pointer and the sample phase run on untouched, so the correlator window
        # keeps the true recent past (a reset would re-sync on stale samples); the next commit re-initialises the
        # bit-level state. Ignored while searching: that includes the clock that commits a sync, which would otherwise
        # still raise sof for a frame that never runs (found by the blerx_link proof).
        with m.If(self.abort & ~searching):
            m.d.sync += [searching.eq(1), cand.eq(0)]

        return m
