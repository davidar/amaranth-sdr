"""NtbWrap in Amaranth simulation: one frame in, one single-datagram NTB out that a host's receive path takes."""
import random

import pytest
from amaranth.sim import Simulator

from amaranth_ncm import model as M
from amaranth_ncm.wrap import NtbWrap


def to_words(f):
    b = b"\0\0" + f
    b += bytes(-len(b) % 4)
    return [int.from_bytes(b[i:i + 4], "little") for i in range(0, len(b), 4)]


def run(frames, seed=1, ready_p=0.7, gaps=True):
    """One test bench drives both sides (the frame words pass through the block combinationally)."""
    dut = NtbWrap()
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    out = []

    async def bench(ctx):
        r = random.Random(seed); cur = []
        words = [(w, i == len(ws) - 1, len(f)) for f in frames for ws in [to_words(f)] for i, w in enumerate(ws)]
        k = 0; idle = 0; wait = 0
        while idle < 40:
            offer = k < len(words) and wait == 0
            if offer:
                ctx.set(dut.i_data, words[k][0]); ctx.set(dut.i_last, int(words[k][1])); ctx.set(dut.i_len, words[k][2])
            ctx.set(dut.i_valid, int(offer))
            ctx.set(dut.o_ready, int(r.random() < ready_p))
            took = ctx.get(dut.i_ready) and offer
            v, d, l, rdy = ctx.get(dut.o_valid), ctx.get(dut.o_data), ctx.get(dut.o_last), ctx.get(dut.o_ready)
            await ctx.tick()
            if wait:
                wait -= 1
            if took:
                if words[k][1] and gaps:
                    wait = r.randrange(0, 5)
                k += 1
            if v and rdy:
                cur.append(d)
                if l:
                    out.append(b"".join(w.to_bytes(4, "little") for w in cur)); cur = []
            idle = idle + 1 if k == len(words) and not v else 0

    sim.add_testbench(bench)
    sim.run()
    return out


def frame(n, seed):
    r = random.Random(seed)
    return bytes(r.randrange(256) for _ in range(n))


@pytest.mark.parametrize("n", [14, 42, 60, 86, 993, 994, 995, 996, 997, 998, 1514, 2017, 2018, 2019])
def test_one_frame_one_ntb_and_never_a_packet_multiple(n):
    f = frame(n, n)
    (ntb,) = run([f], seed=n)
    block = int.from_bytes(ntb[8:10], "little")
    assert block == len(ntb) and block % 1024 != 0 and block % 4 == 0
    assert ntb[:4] == b"NCMH" and ntb[4:6] == b"\x0c\0" and ntb[6:8] == b"\0\0" and ntb[10:12] == b"\x0c\0"
    assert ntb[12:16] == b"NCM0" and ntb[16:20] == bytes([16, 0, 0, 0])
    assert ntb[20:24] == (30).to_bytes(2, "little") + n.to_bytes(2, "little") and ntb[24:30] == bytes(6)
    assert ntb[30:30 + n] == f and not any(ntb[30 + n:])
    want = (30 + n + 3) & ~3
    assert block == (want + 4 if want % 1024 == 0 else want)


def test_a_host_receive_path_takes_them():
    fs = [frame(n, n) for n in (60, 994, 1514, 14, 2018, 300)]
    ntbs = run(fs, seed=3)
    rx = M.CdcNcmRx(rx_max=16384)
    got = []
    for ntb in ntbs:
        ok, frames = rx.rx_fixup(ntb)
        assert ok
        got += frames
    assert [bytes(g) for g in got] == fs


def test_frames_back_to_back_under_a_slow_output():
    fs = [frame(n, 100 + n) for n in (14, 15, 16, 17, 994, 60)]
    ntbs = run(fs, seed=9, ready_p=0.3, gaps=False)
    assert [n[30:30 + len(f)] for n, f in zip(ntbs, fs)] == fs and len(ntbs) == len(fs)
