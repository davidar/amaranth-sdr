"""amaranth_dsp's GfskFramer set to BLE's framing gives what the link layer says: the PDU and its CRC-24"""
import numpy as np
from amaranth.sim import Simulator

from amaranth_ble import model as M
from amaranth_dsp import gfsk_rx
from amaranth_dsp.gfsk_rx import GfskFramer, whitening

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


def test_the_cordic_constants_are_the_models():
    assert (gfsk_rx.CORDIC_ITERS, gfsk_rx.CORDIC_ATAN) == (M.CORDIC_ITERS, M.CORDIC_ATAN)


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
