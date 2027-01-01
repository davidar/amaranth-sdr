"""NtbWrap: one frame in, one single-datagram CDC-NCM NTB out.

The transmit side of an NCM function at its plainest: every frame leaves as an NTB of its own (NTH16, one NDP16 at
offset 12 with one entry, the frame at offset 30). Input is a frame stream as NcmOutParser gives it (and as amaranth-ip's NetResponder takes and
gives it): 32-bit words, two zero bytes first, `len` (the frame's bytes, held for the frame), `last`. The two
zero bytes are what puts the frame at 30: the 28 header bytes are seven words and the frame's words follow as they
come. wBlockLength is the frame's end rounded up to a word, plus one zero word when that would be a multiple of
1024 bytes (an NTB that ends on a USB packet boundary would need a zero-length packet to end the transfer).
wSequence is left 0: NtbMux writes it.

Ports: i_data, i_last, i_valid, i_ready, i_len; o_data, o_last (the NTB's last word), o_valid, o_ready.
The source must hold i_valid and i_len from the frame's first word until its last is taken. Two clocks pass between
the first word being offered and the NTB's first word.
"""
from amaranth import *

NTH16_SIGN = 0x484D434E            # "NCMH"
NDP16_NOCRC_SIGN = 0x304D434E      # "NCM0"
HDR_WORDS = 7


class NtbWrap(Elaboratable):
    def __init__(self, max_frame_words=520):
        self.max_frame_words = max_frame_words
        self.i_data = Signal(32); self.i_last = Signal(); self.i_valid = Signal(); self.i_ready = Signal()
        self.i_len = Signal(16)
        self.o_data = Signal(32); self.o_last = Signal(); self.o_valid = Signal(); self.o_ready = Signal()

    def elaborate(self, platform):
        m = Module()
        n = self.max_frame_words + HDR_WORDS + 1
        blen = Signal(16); rlen = Signal(16)
        oi = Signal(range(n)); onw = Signal(range(n)); body_done = Signal()
        hdr = [C(NTH16_SIGN, 32), C(12, 32), Cat(blen, C(12, 16)), C(NDP16_NOCRC_SIGN, 32), C(16, 32),
               Cat(C(30, 16), rlen), C(0, 32)]
        with m.FSM():
            with m.State("IDLE"):
                with m.If(self.i_valid):
                    b = Signal(16)
                    m.d.comb += b.eq((30 + self.i_len + 3) & ~3)
                    m.d.sync += [blen.eq(Mux(b[0:10] == 0, b + 4, b)), rlen.eq(self.i_len), oi.eq(0), body_done.eq(0)]
                    m.next = "LEN"
            with m.State("LEN"):
                m.d.sync += onw.eq(blen >> 2)
                m.next = "SEND"
            with m.State("SEND"):
                m.d.comb += [self.o_valid.eq(1), self.o_last.eq(oi == onw - 1)]
                with m.If(oi < HDR_WORDS):
                    with m.Switch(oi):
                        for i, w in enumerate(hdr):
                            with m.Case(i):
                                m.d.comb += self.o_data.eq(w)
                with m.Elif(~body_done):
                    m.d.comb += [self.o_data.eq(self.i_data), self.o_valid.eq(self.i_valid), self.i_ready.eq(self.o_ready)]
                with m.Else():                   # the tail word
                    m.d.comb += self.o_data.eq(0)
                with m.If(self.o_valid & self.o_ready):
                    m.d.sync += oi.eq(oi + 1)
                    with m.If((oi >= HDR_WORDS) & ~body_done & self.i_last):
                        m.d.sync += body_done.eq(1)
                    with m.If(oi == onw - 1):
                        m.next = "IDLE"
        return m
