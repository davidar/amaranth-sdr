import numpy as np
from amaranth.sim import Simulator

from amaranth_dsp.viterbi import Viterbi, viterbi_golden, G0, G1


def encode(bits):
    st = 0
    out = []
    for b in bits:
        reg = (int(b) << 6) | st
        out += [bin(reg & G0).count("1") & 1, bin(reg & G1).count("1") & 1]
        st = reg >> 1
    return np.array(out)


def run(soft, terminated, frames=1, stall=0):
    """soft: one frame's soft values, or a list of frames (then `frames` is ignored and terminated may be a list)."""
    if isinstance(soft, list):
        softs, terms = soft, terminated if isinstance(terminated, list) else [terminated] * len(soft)
    else:
        softs, terms = [soft] * frames, [terminated] * frames
    dut = Viterbi()
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    res = []

    async def bench(ctx):
        for soft, terminated in zip(softs, terms):
            bits = []
            ctx.set(dut.start, 1); await ctx.tick(); ctx.set(dut.start, 0)
            i = 0
            done = False
            while not done:
                if i < len(soft):
                    ctx.set(dut.a, int(soft[i])); ctx.set(dut.b, int(soft[i + 1])); ctx.set(dut.valid, 1)
                else:
                    ctx.set(dut.valid, 0)
                    if i == len(soft):
                        ctx.set(dut.finish, 1); ctx.set(dut.terminated, int(terminated)); i += 2
                    else:
                        ctx.set(dut.finish, 0)
                rdy = ctx.get(dut.ready)
                await ctx.tick()
                if ctx.get(dut.bit_stb):
                    bits.append(ctx.get(dut.bit))
                if ctx.get(dut.done):
                    done = True
                if rdy and i < len(soft) and ctx.get(dut.valid):
                    i += 2
                    if stall:
                        ctx.set(dut.valid, 0)
                        for _ in range(stall):
                            await ctx.tick()
                            if ctx.get(dut.bit_stb):
                                bits.append(ctx.get(dut.bit))
            ctx.set(dut.finish, 0)
            await ctx.tick()                # done is shown in the last OUT clock; start is taken in IDLE
            res.append(bits)
    sim.add_testbench(bench)
    sim.run()
    return res


def noisy(nbits, seed, snr_db, terminated, punct=False):
    rng = np.random.default_rng(seed)
    bits = rng.integers(0, 2, nbits)
    if terminated:
        bits[-6:] = 0
    code = encode(bits)
    s = (1 - 2 * code) * 40 + rng.normal(0, 40 * 10 ** (-snr_db / 20), len(code))
    s = np.clip(np.round(s), -127, 127).astype(int)
    if punct:
        s[3::6] = 0; s[4::6] = 0
    return bits, s


def test_short_terminated():
    bits, s = noisy(24, 1, 4, True)
    out = run(s, True)[0]
    assert out == viterbi_golden(s, True)
    assert np.array_equal(out, bits)


def test_long_sliding_unterminated_punctured():
    bits, s = noisy(400, 2, 3, False, punct=True)
    out = run(s, False, stall=2)[0]
    g = viterbi_golden(s, False)
    assert len(out) == 400 and out == g


def test_metric_wrap_long_and_two_frames():
    # full-scale soft values: the best metric grows ~254 a step, so 300 steps wrap the 16-bit metrics twice; a short
    # terminated second frame checks that start clears everything
    bits, s = noisy(300, 3, 30, False)
    s = np.clip(s * 4, -127, 127)
    bits2, s2 = noisy(30, 4, 6, True)
    out = run([s, s2], [False, True])
    g = viterbi_golden(s, False)
    assert out[0] == g and np.array_equal(g, bits)
    assert out[1] == viterbi_golden(s2, True) and np.array_equal(out[1], bits2)
