"""A framer for GFSK packets that are not BLE: sliced bits in (BleRx's `bit` / `bit_stb` with its `raw` input high),
bytes out, with the framing set by inputs instead of built in.

BleRx finds a packet by 8 alternating preamble bits followed by a 32-bit sync word (its `access_address`: bit k is the
k-th bit on air) at four samples per symbol; the symbol rate is whatever a quarter of its input sample rate is. What
follows the sync word differs per radio family, and this block covers the common shapes:

  whitening   the data XORed with a maximal-length sequence: a right-shifting Galois LFSR of up to 9 bits,
              `wh_mask` (0 = no whitening) and `wh_init`; `whitening()` below gives both for BLE and for PN9
  bit order   `msb_first`: the first bit on air is bit 7 of its byte (else bit 0)
  length      `len_fixed`: every frame is `len_value` bytes. Otherwise the byte at index `len_off` is a length
              field: the frame is len_off + 1 + (field & len_mask) + len_add bytes, cut at `len_value` (`over`)

There is no CRC here: polynomial, width, coverage and byte order differ too much to be worth fabric, and a CPU checks
a frame's CRC in tens of microseconds. `done` pulses with the last byte; wired to BleRx's `abort` it returns the
receiver to its search. `frame_model` is this block bit for bit; the tests compare the two.
"""
from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out

LEN_BITS = 10


def lfsr_bits(n, mask, init):
    """n bits of the whitening sequence (the block's LFSR: out = bit 0; shift right; XOR mask when out was 1)"""
    out, l = [], init
    for _ in range(n):
        o = l & 1
        out.append(o)
        l = (l >> 1) ^ (mask if o else 0)
    return out


def whitening(kind, channel_index=37):
    """(wh_mask, wh_init) for "ble" (x^7 + x^4 + 1, seeded with the channel index) or "pn9" (x^9 + x^5 + 1, all
    ones: the CC1101 / CC2500 family's data whitening)"""
    if kind == "ble":
        return 0x44, 0x40 | (channel_index & 0x3F)
    if kind == "pn9":
        return 0x108, 0x00F          # the Galois form of that Fibonacci register: same bits (tests)
    raise ValueError(kind)


def frame_model(bits, wh_mask=0, wh_init=0, msb_first=False, len_fixed=False, len_value=255, len_off=0,
                len_mask=0xFF, len_add=0):
    """The bits after a sync -> (bytes, over, bits used): what GfskFramer puts out for one frame"""
    w = lfsr_bits(len(bits), wh_mask, wh_init) if wh_mask else [0] * len(bits)
    total = len_value if len_fixed else None
    out = bytearray()
    over = False
    for n in range(0, len(bits) - len(bits) % 8, 8):
        b = [bits[n + k] ^ w[n + k] for k in range(8)]
        byte = sum(v << (7 - k if msb_first else k) for k, v in enumerate(b))
        out.append(byte)
        if total is None and len(out) == len_off + 1:
            total = len_off + 1 + (byte & len_mask) + len_add
            if total > len_value:
                total, over = len_value, True
        if total is not None and len(out) >= total:
            return bytes(out), over, n + 8
    return bytes(out), over, len(bits) - len(bits) % 8


class GfskFramer(wiring.Component):
    def __init__(self):
        super().__init__({
            "start": In(1),                   # a sync was found (BleRx.sof): the next bit is the frame's first
            "bit": In(1), "bit_stb": In(1),
            "wh_mask": In(9), "wh_init": In(9), "msb_first": In(1),
            "len_fixed": In(1), "len_value": In(LEN_BITS), "len_off": In(4), "len_mask": In(8), "len_add": In(8),
            "data": Out(8), "stb": Out(1), "sof": Out(1), "eof": Out(1), "over": Out(1),
            "done": Out(1),                   # with the last byte: to BleRx.abort
            "busy": Out(1),
        })

    def elaborate(self, platform):
        m = Module()
        lfsr = Signal(9); sr = Signal(8); bitcnt = Signal(3)
        count = Signal(LEN_BITS)              # bytes put out so far
        total = Signal(LEN_BITS); known = Signal(); first = Signal()
        m.d.sync += [self.stb.eq(0), self.sof.eq(0), self.eof.eq(0), self.done.eq(0)]

        db = Signal(); byte = Signal(8)
        m.d.comb += db.eq(self.bit ^ (lfsr[0] & (self.wh_mask != 0)))
        m.d.comb += byte.eq(Mux(self.msb_first, Cat(db, sr[:7]), Cat(sr[1:], db)))
        field = Signal(LEN_BITS + 1)
        m.d.comb += field.eq(self.len_off + 1 + (byte & self.len_mask) + self.len_add)

        with m.If(self.bit_stb & self.busy):
            m.d.sync += lfsr.eq((lfsr >> 1) ^ Mux(lfsr[0], self.wh_mask, 0))
            m.d.sync += [sr.eq(byte), bitcnt.eq(bitcnt + 1)]
            with m.If(bitcnt == 7):
                last = Signal()
                # the length as known after this byte: fixed, already read, or read from this very byte
                here = Signal(LEN_BITS)
                m.d.comb += here.eq(Mux(field > self.len_value, self.len_value, field))
                reads = ~known & (count == self.len_off)
                m.d.comb += last.eq(Mux(known, count + 1 >= total, reads & (count + 1 >= here)))
                m.d.sync += [self.data.eq(byte), self.stb.eq(1), self.sof.eq(first), first.eq(0), count.eq(count + 1)]
                with m.If(reads):
                    m.d.sync += [total.eq(here), known.eq(1), self.over.eq(field > self.len_value)]
                with m.If(last):
                    m.d.sync += [self.eof.eq(1), self.done.eq(1), self.busy.eq(0)]
        # a sync starts a frame; it wins over the end of the one before
        with m.If(self.start):
            m.d.sync += [self.busy.eq(1), lfsr.eq(self.wh_init), bitcnt.eq(0), count.eq(0), first.eq(1),
                         known.eq(self.len_fixed), total.eq(self.len_value), self.over.eq(0)]
        return m
