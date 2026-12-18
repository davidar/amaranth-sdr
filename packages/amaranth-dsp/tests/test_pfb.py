"""Polyphase filter bank: bit-exactness against the numpy model, framing, and channel behaviour (with a numpy
FFT standing in for amaranth_dsp.fft)."""
import numpy as np
import pytest
from scipy import signal

from amaranth import *
from amaranth.lib import wiring
from amaranth.lib.wiring import In, Out
from amaranth.sim import Simulator

from amaranth_dsp.ddc import FS_MHZ
from amaranth_dsp.premix import Premix, premix_gain
from amaranth_dsp.pfb import (Pfb, pfb_model, bank_model, design_prototype, bin_for_offset, branch_gain_bound,
                            BANKS, COEF_FRAC)

# The channel plan the banks were designed for: a 60 MS/s window with the LO at 2429 MHz (offsets in MHz from the LO,
# before the -1 MHz pre-mix). 802.15.4 channels 11-21 (2405 + 5(ch - 11) MHz) and BLE RF channels 0-28 (2402 + 2n MHz).
LO_MHZ = 2429
ZIGBEE_OFFSETS = [2405 + 5 * (ch - 11) - LO_MHZ for ch in range(11, 22)]
BLE_OFFSETS = [2402 + 2 * n - LO_MHZ for n in range(29)]

KINDS = ["zigbee", "ble"]


class Chain(wiring.Component):
    """Premix -> Pfb, as a channeliser wires them."""
    i_in: In(signed(12)); q_in: In(signed(12)); stb_in: In(1)
    i: Out(signed(16)); q: Out(signed(16)); stb: Out(1); sof: Out(1)

    def __init__(self, m, taps):
        self.m, self.taps = m, taps
        super().__init__()

    def elaborate(self, platform):
        mod = Module()
        mod.submodules.pre = pre = Premix()
        mod.submodules.pfb = pfb = Pfb(self.m, self.taps)
        mod.d.comb += [pre.i_in.eq(self.i_in), pre.q_in.eq(self.q_in), pre.stb_in.eq(self.stb_in),
                       pfb.i_in.eq(pre.i), pfb.q_in.eq(pre.q), pfb.stb_in.eq(pre.stb),
                       self.i.eq(pfb.i), self.q.eq(pfb.q), self.stb.eq(pfb.stb), self.sof.eq(pfb.sof)]
        return mod


def simulate(dut, i, q, tail=80):
    """Strobe one sample every second clock; return per-clock arrays (stb, sof, value) and the clock of
    every input strobe."""
    stb, sof, val, tin = [], [], [], []

    async def bench(ctx):
        clk = 0
        samples = [(int(a), int(b), 1) for a, b in zip(i, q)] + [(0, 0, 0)] * (tail // 2)
        for a, b, s in samples:
            for half in (0, 1):
                on = s and half == 0
                ctx.set(dut.i_in, a if on else 0); ctx.set(dut.q_in, b if on else 0); ctx.set(dut.stb_in, on)
                if on:
                    tin.append(clk)
                await ctx.tick()
                clk += 1
                stb.append(ctx.get(dut.stb)); sof.append(ctx.get(dut.sof))
                val.append(complex(ctx.get(dut.i), ctx.get(dut.q)))

    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    sim.add_testbench(bench)
    sim.run()
    return np.array(stb, bool), np.array(sof, bool), np.array(val), np.array(tin)


def frames_from(stb, sof, val, m):
    """Cut the output stream into frames, checking the framing on the way."""
    idx = np.flatnonzero(stb)
    assert len(idx) > 0
    first = idx[0]
    # one sample every clock, no gaps, from the first output to the last
    assert np.array_equal(idx, np.arange(first, first + len(idx))), "output strobe has gaps"
    assert len(idx) % m == 0, "partial frame"
    # sof exactly on every m-th strobe, starting with the first
    s = np.flatnonzero(sof)
    assert np.array_equal(s, idx[::m]), "sof misplaced"
    return val[idx].reshape(-1, m)


@pytest.mark.parametrize("kind", KINDS)
def test_design_numbers(kind):
    m, taps = design_prototype(kind)
    _, t, fp, fstop, _ = BANKS[kind]
    assert len(taps) == m * t and 8 <= t <= 16
    h = np.array(taps) / (1 << COEF_FRAC)
    w, H = signal.freqz(h, worN=1 << 15, fs=FS_MHZ)
    H = np.abs(H) / (m / 2)
    assert np.all(np.abs(20 * np.log10(H[w <= fp])) < 0.1)          # passband flat to 0.1 dB
    assert 20 * np.log10(H[w >= fstop].max()) < -75                 # stopband, after 18-bit quantisation
    # 16-bit input can never overflow a 16-bit branch output
    assert branch_gain_bound(taps, m) < (1 << COEF_FRAC)


@pytest.mark.parametrize("kind", KINDS)
def test_pfb_bit_exact_and_framing(kind):
    """Random full-scale 16-bit input: hardware frames equal the model's, framing holds over 3000 samples
    (6000 clocks, 500 or 200 frames), latency is as documented."""
    m, taps = design_prototype(kind)
    rng = np.random.default_rng(2)
    n = 3000
    i = rng.integers(-32768, 32768, n); q = rng.integers(-32768, 32768, n)
    i[:4] = [32767, -32768, 32767, -32768]; q[:4] = [-32768, 32767, 32767, -32768]
    dut = Pfb(m, taps)
    stb, sof, val, tin = simulate(dut, i, q)
    hw = frames_from(stb, sof, val, m)
    ref = pfb_model(i, q, m, taps)
    assert hw.shape == ref.shape == ((n - 1) // (m // 2) + 1, m)
    assert np.array_equal(hw, ref)
    # slot 0 of frame f leaves `latency` clocks after the strobe of input sample f*D
    first = np.flatnonzero(sof)
    assert np.array_equal(first - tin[::m // 2][:len(first)], np.full(len(first), dut.latency - 1))


def channel_tones(kind):
    """(offset from LO in MHz, bin) for every real channel of the bank."""
    m = BANKS[kind][0]
    offs = ZIGBEE_OFFSETS if kind == "zigbee" else BLE_OFFSETS
    return m, [(off, bin_for_offset(off, m)) for off in offs]


def expected(kind, f_rf, amp, phase, nframes):
    """y_k[f] for a tone at f_rf MHz from the LO: amp * gain * e^{j phase} e^{j2 pi delta f D / fs} H(delta),
    with delta the tone's distance from its bin centre after the pre-mix."""
    m, taps = design_prototype(kind)
    d = m // 2
    h = np.array(taps) / (1 << COEF_FRAC)
    fb = f_rf - 1
    delta = fb - round(fb / (FS_MHZ / m)) * (FS_MHZ / m)
    _, H = signal.freqz(h, worN=[delta], fs=FS_MHZ)
    fr = np.arange(nframes)
    return amp * premix_gain() * H[0] * np.exp(1j * phase) * np.exp(2j * np.pi * delta * fr * d / FS_MHZ)


@pytest.mark.parametrize("kind", KINDS)
def test_every_channel_lands_in_its_bin(kind):
    """Premix + Pfb in simulation, a tone near every channel centre at once (distinct offsets from the centre,
    amplitudes and phases), numpy FFT of the frames: each bin carries its tone with the predicted complex value
    (amplitude, phase and per-frame phase progression), and the one unused bin is empty."""
    m, chans = channel_tones(kind)
    n = 2400 if kind == "zigbee" else 3000
    t = np.arange(n)
    rng = np.random.default_rng(3)
    amps = rng.uniform(40, 1600 / len(chans), len(chans))
    phases = rng.uniform(0, 2 * np.pi, len(chans))
    deltas = np.linspace(-0.3, 0.3, len(chans)) * (1 if kind == "zigbee" else 0.5)
    x = sum(a * np.exp(1j * (2 * np.pi * (off + dl) * t / FS_MHZ + ph))
            for (off, _), a, ph, dl in zip(chans, amps, phases, deltas))
    xi, xq = np.round(x.real).astype(int), np.round(x.imag).astype(int)
    stb, sof, val, _ = simulate(Chain(*design_prototype(kind)), xi, xq)
    frames = frames_from(stb, sof, val, m)
    # the pre-mix delays nothing in sample count, so the hardware frames are the model's
    ref, _ = bank_model(xi, xq, kind)
    assert np.array_equal(frames, ref[:len(frames)])
    bins = np.fft.fft(frames, axis=1)
    skip = 2 * len(design_prototype(kind)[1]) // m        # filter fill
    used = set()
    for (off, k), a, ph, dl in zip(chans, amps, phases, deltas):
        want = expected(kind, off + dl, a, ph, len(frames))[skip:]
        # error in units of the 12-bit input: what is left is the input's own rounding to integers (the
        # tones are 40 to 145 units, so a wrong bin, amplitude or phase would be off by tens of units)
        err = np.abs(bins[skip:, k] - want) / (np.abs(want).max() / a)
        assert np.sqrt(np.mean(err ** 2)) < 0.15 and err.max() < 0.4, (off, k, err.max())
        used.add(k)
    for k in set(range(m)) - used:
        # the unused bin (+-30 MHz) holds only rounding noise: under 0.4 units of the 12-bit input
        assert np.abs(bins[skip:, k]).max() / (premix_gain() * m / 2) < 0.4


@pytest.mark.parametrize("kind", KINDS)
def test_neighbour_rejected(kind):
    """One strong tone at a channel centre, in simulation: its bin has it, the neighbouring bins (which
    overlap it by design: 2x oversampled) and every other bin reject it by the designed stopband."""
    m, chans = channel_tones(kind)
    off, k = chans[len(chans) // 2 + 1]
    n = 1200
    t = np.arange(n)
    x = 2000 * np.exp(2j * np.pi * off * t / FS_MHZ)
    xi, xq = np.round(x.real).astype(int), np.round(x.imag).astype(int)
    stb, sof, val, _ = simulate(Chain(*design_prototype(kind)), xi, xq)
    bins = np.fft.fft(frames_from(stb, sof, val, m), axis=1)
    skip = 2 * len(design_prototype(kind)[1]) // m
    p = np.mean(np.abs(bins[skip:]) ** 2, axis=0)
    want = (2000 * premix_gain() * m / 2) ** 2
    assert abs(10 * np.log10(p[k] / want)) < 0.05
    rej = 10 * np.log10(p[k] / np.delete(p, k))
    assert rej.min() > 75, rej.min()


@pytest.mark.parametrize("kind", KINDS)
def test_model_rejection_sweep(kind):
    """Model only (fast): a tone anywhere from the stopband edge of bin k to the far side of the window leaves
    bin k at least 75 dB below the same tone at bin k's centre."""
    m, taps = design_prototype(kind)
    fstop = BANKS[kind][3]
    k = 3
    fc = k * FS_MHZ / m + 1                             # bin centre as an offset from the LO (before pre-mix)
    t = np.arange(1500)
    ref = None
    for df in [0] + list(np.arange(fstop, FS_MHZ - fstop, 0.37)):
        x = 2000 * np.exp(2j * np.pi * (fc + df) * t / FS_MHZ)
        _, bins = bank_model(np.round(x.real), np.round(x.imag), kind)
        p = np.mean(np.abs(bins[60:, k]) ** 2)
        if ref is None:
            ref = p
        else:
            assert 10 * np.log10(ref / p) > 75, df
