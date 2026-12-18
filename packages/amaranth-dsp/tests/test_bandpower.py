"""BankPower / BandMon against the numpy reference (`bank_model`), framing, gaps, the word format and the command.

The reports are scaled to match two receivers' RSSI conventions (see docs/BANDPOWER_NOTES.md, "Scale"):

  802.15.4: x = min((i^2 + q^2) >> 6, 2^24 - 1) per sample, mean over the interval, log-encoded. A receiver whose RSSI is
            log_encode(acc >> 6) with acc += x - (acc >> 6) settles at acc >> 6 = x, so a steady tone gives the same
            code from both. A = 1000: x = 15625, e = 13, m = (15625 >> 10) & 7 = 7, code (13 - 2) * 8 + 7 = 95.
  BLE:      the rms amplitude times round(4K * 1024) >> 10 (K = 1.64676, a 12-iteration CORDIC on a 4x input), less 8
            (an alpha-1/16 EMA's average lag), log-encoded. A = 1000: 6586 - 8 = 6578, e = 12, code 84.

Whether a given receiver really reads those codes is a check on the receiver, not on this block; the project this came
from runs it against its own receiver models.
"""
import math
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_dsp.bandpower import (BankPower, BandMon, bank_model, SRC_BAND, KIND_BAND, KIND_RAIL, CMD_BAND, RAIL_DEN,
                                  CORDIC_K, MAG_SCALE)
from amaranth_dsp.logenc import log_encode_np


def tone(A, n, f=0.013, ph=0.0):
    t = np.arange(n)
    return np.round(A * np.cos(2 * np.pi * f * t + ph)) + 1j * np.round(A * np.sin(2 * np.pi * f * t + ph))


def make_frames(amps, nframes, rng, noise_bins=(), burst=None):
    """(nframes, m) complex: a tone of amps[k] in bin k; noise bins get complex Gaussian noise of that rms;
    burst = (bin, start frame, length, amplitude) adds a tone burst."""
    m = len(amps)
    f = np.zeros((nframes, m), complex)
    for k, A in enumerate(amps):
        if k in noise_bins:
            f[:, k] = np.round(rng.normal(size=nframes) * A / math.sqrt(2)) + 1j * np.round(rng.normal(size=nframes) * A / math.sqrt(2))
        else:
            f[:, k] = tone(A, nframes, f=0.011 + 0.003 * k, ph=k)
    if burst:
        k, s, n, A = burst
        f[s:s + n, k] += tone(A, n, f=0.02)
    return np.clip(np.real(f), -32768, 32767) + 1j * np.clip(np.imag(f), -32768, 32767)


def run_bank(dut, frames, gaps=0, ready_every=1, extra=400):
    """Stream frames bin by bin (one per clock, optional idle clocks between frames) and collect payloads."""
    out = []
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)

    async def bench(ctx):
        clk = 0

        async def tick():
            nonlocal clk
            rdy = (clk % ready_every) == 0
            ctx.set(dut.ready, rdy)
            if rdy and ctx.get(dut.valid):            # taken at this edge
                out.append(ctx.get(dut.payload))
            await ctx.tick()
            clk += 1
        for fr in frames:
            for k, v in enumerate(fr):
                ctx.set(dut.i_in, int(v.real)); ctx.set(dut.q_in, int(v.imag))
                ctx.set(dut.idx_in, k); ctx.set(dut.stb_in, 1)
                await tick()
            ctx.set(dut.stb_in, 0)
            for _ in range(gaps):
                await tick()
        ctx.set(dut.stb_in, 0)
        for _ in range(extra * len(frames[0])):
            await tick()

    sim.add_testbench(bench)
    sim.run()
    return out


def decode(payloads):
    return [dict(src=p >> 18, cut=(p >> 17) & 1, partial=(p >> 16) & 1, peak=(p >> 8) & 0xFF, mean=p & 0xFF) for p in payloads]


ZAMPS = [0, 1, 3, 10, 30, 100, 300, 1000, 3000, 10000, 23000, 400]          # last bin: noise of rms 400
BAMPS = [0] + [int(round(v)) for v in np.logspace(0, math.log10(30000), 28)] + [400]


@pytest.mark.parametrize("kind", ["zigbee", "ble"])
def test_bank_matches_model(kind):
    rng = np.random.default_rng(3)
    amps = ZAMPS if kind == "zigbee" else BAMPS
    m = len(amps)
    p, L = 6, 8
    burst = (3, 256 + 100, 40, 2000)                           # a 40-frame burst in the second interval, bin 3
    frames = make_frames(amps, 3 << L, rng, noise_bins={m - 1}, burst=burst)
    slots = [(k, k) for k in range(m)]
    dut = BankPower(m, slots, short_log2=p, log2n=L, magnitude=(kind == "ble"))
    words = decode(run_bank(dut, frames))
    ref = bank_model(frames, p, L, magnitude=(kind == "ble"))
    assert len(words) == 3 * m, len(words)
    got = [[(w["mean"], w["peak"]) for w in words[r * m:(r + 1) * m]] for r in range(3)]
    assert [w["src"] for w in words] == list(range(m)) * 3
    assert [w["partial"] for w in words[::m]] == [1, 0, 0]
    assert got == ref, "gateware and numpy reference differ"
    # the burst shows in the peak of the second interval only, the mean barely moves
    assert got[1][3][1] > got[0][3][1] + 40 and got[2][3] == got[0][3] and got[1][3][0] < got[1][3][1] - (8 if kind == "zigbee" else 4)
    # noise, 802.15.4: the interval mean is the mean of x (BLE noise reads rms amplitude, see the notes)
    noise = frames[:, m - 1]
    if kind == "zigbee":
        x = np.minimum((np.real(noise).astype(np.int64) ** 2 + np.imag(noise).astype(np.int64) ** 2) >> 6, 2 ** 24 - 1)
        assert abs(got[2][m - 1][0] - log_encode_np(int(x.mean()))) <= 1


def test_gaps_and_slow_ready():
    """Idle clocks between frames and a packet path that takes a word only every 7th clock change nothing."""
    rng = np.random.default_rng(4)
    amps = ZAMPS
    m, p, L = len(amps), 6, 7
    frames = make_frames(amps, 2 << L, rng, noise_bins={m - 1})
    slots = [(k, 20 + k) for k in (3, 7, 11)]                          # a subset, relabelled
    dut = BankPower(m, slots, short_log2=p, log2n=L)
    words = decode(run_bank(dut, frames, gaps=3, ready_every=7))
    ref = bank_model(frames, p, L)
    assert [w["src"] for w in words] == [23, 27, 31] * 2
    assert [(w["mean"], w["peak"]) for w in words] == [ref[r][k] for r in range(2) for k in (3, 7, 11)]


def run_mon(dut, zframes, bframes, adc, cmds=()):
    """BandMon with both banks streaming (zigbee bins on every clock, BLE likewise) and ADC samples every second clock."""
    out = []
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    n = max(len(zframes) * zframes.shape[1], len(bframes) * bframes.shape[1], 2 * len(adc))
    zf, bf = zframes.reshape(-1), bframes.reshape(-1)
    zm_, bm_ = zframes.shape[1], bframes.shape[1]

    async def bench(ctx):
        for c in cmds:
            ctx.set(dut.cmd, c); ctx.set(dut.cmd_stb, 1); await ctx.tick()
        ctx.set(dut.cmd_stb, 0)
        ctx.set(dut.ready, 1)
        for t in range(n + 3000):
            if t < len(zf):
                ctx.set(dut.zi, int(zf[t].real)); ctx.set(dut.zq, int(zf[t].imag)); ctx.set(dut.zidx, t % zm_); ctx.set(dut.zstb, 1)
            else:
                ctx.set(dut.zstb, 0)
            if t < len(bf):
                ctx.set(dut.bi, int(bf[t].real)); ctx.set(dut.bq, int(bf[t].imag)); ctx.set(dut.bidx, t % bm_); ctx.set(dut.bstb, 1)
            else:
                ctx.set(dut.bstb, 0)
            if t % 2 == 0 and t // 2 < len(adc):
                ctx.set(dut.adc_i, int(adc[t // 2][0])); ctx.set(dut.adc_q, int(adc[t // 2][1])); ctx.set(dut.adc_stb, 1)
            else:
                ctx.set(dut.adc_stb, 0)
            await ctx.tick()
            if ctx.get(dut.valid):
                out.append(ctx.get(dut.word))

    sim.add_testbench(bench)
    sim.run()
    return out


def test_bandmon_words_rail_and_command():
    """Both banks through BandMon: source 56 words, the rail word's fraction, and CMD_BAND changing L."""
    rng = np.random.default_rng(5)
    zs = [(k, k) for k in range(3)]; bs = [(k, 11 + k) for k in range(3)]
    dut = BandMon(zs, bs, zm=4, bm=6, zcfg=dict(short_log2=6, log2n=12), bcfg=dict(short_log2=6, log2n=12))
    zL, bL = 8, 7
    nz = 2 << zL                                   # two 802.15.4 intervals of 4 bins
    zf = make_frames([100, 1000, 10000, 0], nz, rng)
    bf = make_frames([300, 3000, 30, 0, 0, 0], (nz * 4) // 6 + 1, rng)
    nadc = (nz * 4) // 2
    adc = rng.integers(-500, 500, size=(nadc, 2))
    hits = rng.choice(nadc, 300, replace=False)
    adc[hits[:200], 0] = 2047; adc[hits[200:], 1] = -2048
    words = run_mon(dut, zf, bf, adc, cmds=[(CMD_BAND << 24) | (1 << 16) | (bL << 8) | zL])
    assert all(w >> 26 == SRC_BAND for w in words)
    rails = [w & 0xFFFFFF for w in words if (w >> 24) & 3 == KIND_RAIL]
    band = decode([w & 0xFFFFFF for w in words if (w >> 24) & 3 == KIND_BAND])
    assert len(rails) == 2, rails
    assert all(r >> 19 == zL for r in rails)
    # here a frame is 4 clocks, so an interval holds 2 * 2^L input samples (6 * 2^L with the real 12-bin bank, hence
    # RAIL_DEN); the value is (count << 13) >> L either way
    span = 2 << zL
    for r, iv in zip(rails, range(2)):
        count = ((r & 0x7FFFF) << zL) >> 13
        true = sum(1 for h in hits if iv * span <= h < (iv + 1) * span)
        assert abs(count - true) <= 2, (count, true)
    z = [w for w in band if w["src"] < 11]; b = [w for w in band if w["src"] >= 11]
    assert [w["src"] for w in z] == [0, 1, 2] * 2
    assert len(b) >= 3 and [w["src"] for w in b[:3]] == [11, 12, 13]
    ref = bank_model(zf, 6, zL)
    assert [(w["mean"], w["peak"]) for w in z[3:]] == ref[1][:3]
    # switching reports off
    dut2 = BandMon(zs, bs, zm=4, bm=6, zcfg=dict(short_log2=6, log2n=12), bcfg=dict(short_log2=6, log2n=12))
    assert run_mon(dut2, zf[:300], bf[:10], adc[:10], cmds=[(CMD_BAND << 24) | (bL << 8) | zL]) == []


def test_mag_scale_constant():
    assert abs(MAG_SCALE / 1024 - 4 * CORDIC_K) < 1e-3
    # CORDIC_K is the gain of 12 vectoring iterations
    assert abs(CORDIC_K - np.prod([np.sqrt(1 + 2.0 ** (-2 * k)) for k in range(12)])) < 1e-4
