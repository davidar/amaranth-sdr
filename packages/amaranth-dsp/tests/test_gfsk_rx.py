"""GfskFramer against its model and the CC1101 / CC2500 family's PN9 sequence; GfskRx (TunableDdc -> GfskSync -> GfskFramer) on
modulated packets at 60 MS/s: that family's format at 500 kbit/s and 1 Mbit/s, its 16-bit sync, and a frame whose only
alternating bits are the 8 before a 16-bit sync."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_dsp.gfsk import gfsk_float
from amaranth_dsp.gfsk_rx import CORDIC_ATAN, CORDIC_ITERS, GfskFramer, GfskRx, frame_model, lfsr_bits, whitening
from amaranth_dsp.tunable_ddc import RATIOS, inc_for

CFG = ("wh_mask", "wh_init", "msb_first", "len_fixed", "len_value", "len_off", "len_mask", "len_add")


def run_framer(frames, gap=3):
    """frames: [(bits, cfg dict)] -> [(bytes, over, bits taken before `done`)]"""
    dut = GfskFramer()
    sim = Simulator(dut)
    sim.add_clock(8e-9)
    out = []

    async def drive(ctx):
        for bits, cfg in frames:
            for k in CFG:
                ctx.set(getattr(dut, k), int(cfg.get(k, {"len_value": 255, "len_mask": 0xFF}.get(k, 0))))
            cur = {"data": bytearray(), "over": False, "used": None, "sof": 0, "eof": 0}
            out.append(cur)
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)
            for n, b in enumerate(bits):
                await ctx.tick().repeat(gap)
                ctx.set(dut.bit, b); ctx.set(dut.bit_stb, 1)
                await ctx.tick()
                ctx.set(dut.bit_stb, 0)
                if ctx.get(dut.stb):
                    cur["data"].append(ctx.get(dut.data))
                    cur["sof"] += ctx.get(dut.sof); cur["eof"] += ctx.get(dut.eof)
                if ctx.get(dut.done) and cur["used"] is None:
                    cur["used"] = n + 1
                    cur["over"] = bool(ctx.get(dut.over))
                    assert not ctx.get(dut.busy)
            await ctx.tick().repeat(4)

    sim.add_testbench(drive)
    sim.run()
    return out


def test_pn9_is_the_cc2500_sequence():
    """x^9 + x^5 + 1 from all ones, as the CC1101 / CC2500 data sheets draw it (the first byte out is 0xFF, bit 0
    first); the block's Galois form with whitening("pn9") gives the same bits."""
    l, ref = 0x1FF, []
    for _ in range(8 * 64):
        ref.append(l & 1)
        l = (l >> 1) | ((l ^ (l >> 5)) & 1) << 8
    assert bytes(sum(ref[8 * n + k] << k for k in range(8)) for n in range(8)) == bytes.fromhex("ffe11d9aed853324")
    assert lfsr_bits(len(ref), *whitening("pn9")) == ref


def test_random_framings_match_the_model():
    rng = np.random.default_rng(11)
    frames = []
    for _ in range(60):
        cfg = dict(wh_mask=int(rng.integers(0, 512)) if rng.integers(0, 3) else 0, wh_init=int(rng.integers(0, 512)),
                   msb_first=int(rng.integers(0, 2)), len_fixed=int(rng.integers(0, 2)), len_value=int(rng.integers(1, 40)),
                   len_off=int(rng.integers(0, 5)), len_mask=int(rng.choice([0xFF, 0x3F, 0x1F, 0x07])),
                   len_add=int(rng.integers(0, 5)))
        frames.append(([int(b) for b in rng.integers(0, 2, 8 * 44)], cfg))
    for (bits, cfg), got in zip(frames, run_framer(frames, gap=1)):
        data, over, used = frame_model(bits, **cfg)
        assert (bytes(got["data"]), got["over"], got["used"]) == (data, over, used), cfg


def crc16_cc(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x8005 if c & 0x8000 else c << 1) & 0xFFFF
    return bytes([c >> 8, c & 0xFF])


msb = lambda data: [(b >> (7 - k)) & 1 for b in data for k in range(8)]
word = lambda bits: sum(b << k for k, b in enumerate(bits))


def receive(air, sps, off, cfo, sigma, seed, **cfg):
    """air: [bit lists] sent `sps` samples a bit at 60 MS/s, `off` + `cfo` Hz from the centre -> [(bytes, ok)] from a GfskRx
    tuned to `off` and set by cfg (ratio as the decimation itself)"""
    rng = np.random.default_rng(seed)
    parts = [np.zeros(4000, complex)]
    for bits in air:
        parts += [gfsk_float(list(bits) + [0, 1], sps), np.zeros(6000, complex)]
    x = np.concatenate(parts)
    x = 600 * x * np.exp(2j * np.pi * (off + cfo) * np.arange(len(x)) / 60e6) + (rng.normal(size=len(x)) + 1j * rng.normal(size=len(x))) * sigma
    i = np.clip(np.round(x.real), -2048, 2047).astype(int); q = np.clip(np.round(x.imag), -2048, 2047).astype(int)
    dut = GfskRx()
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    got = []
    cfg = dict(len_value=255, len_mask=0xFF) | cfg | dict(ratio=RATIOS.index(cfg["ratio"]), inc=inc_for(off)[0])

    async def drive(ctx):
        for name, v in cfg.items(): ctx.set(getattr(dut, name), int(v))
        await ctx.tick()
        ctx.set(dut.on, 1)
        for a, b in zip(i, q):
            ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.stb_in, 1)
            await ctx.tick()
            ctx.set(dut.stb_in, 0)
            await ctx.tick()

    async def watch(ctx):
        async for _c, _r, sof, stb, data, eof, ok in ctx.tick().sample(dut.sof, dut.stb, dut.data, dut.eof, dut.ok):
            if sof: got.append([bytearray(), None])
            if stb and got: got[-1][0].append(data)
            if eof and got: got[-1][1] = bool(ok)

    sim.add_testbench(drive)
    sim.add_testbench(watch, background=True)
    sim.run()
    return [(bytes(d), ok) for d, ok in got if d]


@pytest.mark.parametrize("sps,ratio,mid,cfo,sigma", [(120, 30, False, 20e3, 12), (60, 30, True, 20e3, 12), (60, 60, False, 20e3, 12),
                                                     (60, 30, True, -110e3, 120), (120, 30, False, 60e3, 120)])
def test_cc2500_format_packets_off_centre(sps, ratio, mid, cfo, sigma):
    """Preamble, the sync word D391 twice, then PN9-whitened length, payload and CRC-16, every byte MSB first, two packets in a
    row (the receiver returns to its search after the first): 500 kbit/s at four DDC samples a symbol, 1 Mbit/s through the
    midpoints, and 1 Mbit/s on a DDC rate of 1 MS/s, which must hear nothing. With BLE's modulation index (others need their own
    thresholds: not tried here)."""
    rng = np.random.default_rng(3)
    sync = msb(bytes.fromhex("d391d391"))
    bodies, air = [], []
    for n in (4, 9):
        body = bytes([n]) + bytes(rng.integers(0, 256, n, dtype=np.uint8))
        body += crc16_cc(body)
        bodies.append(body)
        air.append(msb(b"\xaa" * 4) + sync + [b ^ w for b, w in zip(msb(body), lfsr_bits(8 * len(body), *whitening("pn9")))])
    mask, init = whitening("pn9")
    got = receive(air, sps, 1.5e6, cfo, sigma, 3, ratio=ratio, midpoints=mid, sync=word(sync), msb_first=1, wh_mask=mask, wh_init=init,
                  len_value=64, len_add=2)
    assert got == ([] if (sps, ratio, mid) == (60, 60, False) else [(b, True) for b in bodies])


def test_a_16_bit_sync_word():
    """the CC2500 family's shorter sync (D391 once, after its 1010... preamble): fixed length, no whitening, 1 Mbit/s"""
    rng = np.random.default_rng(5)
    body = bytes(rng.integers(0, 256, 12, dtype=np.uint8))
    got = receive([msb(bytes.fromhex("aaaaaaaad391") + body)], 60, -14e6, -30e3, 40, 5, ratio=30, midpoints=1, short=1,
                  sync=word(msb(bytes.fromhex("d391"))), msb_first=1, len_fixed=1, len_value=12)
    assert got == [(body, True)]


def test_eight_alternating_bits_are_preamble_enough():
    """a sender of another family: carrier, five zero bits, 71 0F 55, then its (scrambled) address and data. The 8 bits of
    the 55 are the preamble (0 first, where the other senders here have 1 first) and the first 16 bits after them the sync
    word; what follows comes out as it is on air"""
    rng = np.random.default_rng(8)
    rest = bytes(rng.integers(0, 256, 14, dtype=np.uint8))
    for first in (0x3A, 0xC5):                                    # the sync word starts with a 0, and with a 1
        addr = bytes([first, 0x9E])
        air = [0] * 5 + msb(bytes.fromhex("710f55") + addr + rest)
        got = receive([air, air], 60, 4e6, 25e3, 40, 8, ratio=30, midpoints=1, short=1, sync=word(msb(addr)), msb_first=1,
                      len_fixed=1, len_value=14)
        assert got == [(rest, True)] * 2, first


def test_the_cordic_table():
    import math
    assert CORDIC_ITERS == 12 and CORDIC_ATAN == [int(round(math.atan(2.0 ** -k) / math.pi * 32768)) for k in range(12)]
