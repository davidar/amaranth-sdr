"""GfskFramer: against its model on random bit streams and framings, against BLE's own framing, against the CC2500
family's PN9 sequence, and behind BleRx on a modulated packet in that family's format."""
import numpy as np
import pytest
from amaranth import Module
from amaranth.lib import wiring
from amaranth.sim import Simulator

from amaranth_ble import model as M
from amaranth_ble.framer import GfskFramer, frame_model, lfsr_bits, whitening
from amaranth_ble.rx import BleRx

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
    assert M.bits_bytes(ref)[:8] == bytes.fromhex("ffe11d9aed853324")
    assert lfsr_bits(len(ref), *whitening("pn9")) == ref


def test_ble_framing_gives_the_pdu_and_crc():
    rng = np.random.default_rng(5)
    frames, want = [], []
    for length, ch in ((0, 37), (6, 38), (37, 39), (255, 12)):
        pdu = M.make_pdu(rng, length)
        bits = M.frame_bits(pdu, channel_index=ch)[40:] + [1, 0, 1, 1, 0, 0, 1, 0] * 2     # bits after the end: not taken
        mask, init = whitening("ble", ch)
        frames.append((bits, dict(wh_mask=mask, wh_init=init, len_off=1, len_add=3, len_value=260)))
        want.append((pdu + M.crc24_bytes(pdu), len(bits) - 16))
    for got, (data, used) in zip(run_framer(frames), want):
        assert bytes(got["data"]) == data and got["used"] == used and not got["over"]
        assert got["sof"] == 1 and got["eof"] == 1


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


class RawRx(wiring.Component):
    """BleRx as the front, GfskFramer after it"""
    def __init__(self):
        self.rx = BleRx(); self.fr = GfskFramer()
        super().__init__({})

    def elaborate(self, platform):
        m = Module()
        m.submodules.rx = rx = self.rx
        m.submodules.fr = fr = self.fr
        m.d.comb += [rx.raw.eq(1), fr.start.eq(rx.sof), fr.bit.eq(rx.bit), fr.bit_stb.eq(rx.bit_stb), rx.abort.eq(fr.done)]
        return m


@pytest.mark.parametrize("n,cfo", [(5, 40e3), (60, -90e3)])
def test_a_cc2500_format_packet_through_the_ble_front(n, cfo):
    """Preamble, the sync word D391 twice, then PN9-whitened length, payload and CRC-16, every byte MSB first: two
    packets in a row, so the receiver is seen to return to its search after the first. GFSK at the front's four
    samples per symbol with BLE's modulation index (other indices need their own thresholds: not tried here)."""
    rng = np.random.default_rng(n)
    msb = lambda data: [(b >> (7 - k)) & 1 for b in data for k in range(8)]
    sync = msb(bytes.fromhex("d391d391"))
    aa = sum(b << k for k, b in enumerate(sync))
    bodies, x = [], []
    for k in range(2):
        payload = bytes(rng.integers(0, 256, n + k, dtype=np.uint8))
        body = bytes([len(payload)]) + payload
        body += crc16_cc(body)
        bodies.append(body)
        bits = [b ^ w for b, w in zip(msb(body), lfsr_bits(8 * len(body), *whitening("pn9")))]
        x.append(M.gfsk(M.preamble_bits(aa) + sync + bits + [0, 1], 60))
        x.append(np.zeros(60 * 50, complex))
    i, q = M.channel(np.concatenate(x), rng, ebn0_db=20, cfo_hz=cfo, level_dbfs=-12, lead=60, tail=20)
    dut = RawRx()
    sim = Simulator(dut)
    sim.add_clock(8e-9)
    got = []
    mask, init = whitening("pn9")

    async def drive(ctx):
        ctx.set(dut.rx.access_address, aa)
        for name, v in dict(wh_mask=mask, wh_init=init, msb_first=1, len_value=70, len_mask=0xFF, len_add=2).items():
            ctx.set(getattr(dut.fr, name), v)
        for a, b in zip(i, q):
            ctx.set(dut.rx.i_in, int(a)); ctx.set(dut.rx.q_in, int(b)); ctx.set(dut.rx.stb_in, 1)
            await ctx.tick()
            ctx.set(dut.rx.stb_in, 0)
            await ctx.tick().repeat(29)

    async def watch(ctx):
        async for _c, _r, stb, data, sof in ctx.tick().sample(dut.fr.stb, dut.fr.data, dut.fr.sof):
            if stb:
                if sof:
                    got.append(bytearray())
                got[-1].append(data)

    sim.add_testbench(drive)
    sim.add_testbench(watch, background=True)
    sim.run()
    assert [bytes(g) for g in got] == bodies
    for g in got:
        assert crc16_cc(g[:-2]) == bytes(g[-2:])
