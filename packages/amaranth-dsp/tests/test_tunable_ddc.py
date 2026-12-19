import numpy as np
import pytest
from scipy import signal
from amaranth.sim import Simulator

import amaranth_dsp.tunable_ddc as T
from amaranth_dsp.tunable_ddc import TunableDdc, RATIOS, MUTE, model, nco_mix, cic_fir

FS = T.FS


def run(x, inc, idx, gain=0, n_out=None, events=(), max_clocks=None):
    """Feed complex int samples x (one every second clock). events: [(input index, dict of port -> value)] applied
    before that sample. Returns (outputs complex array, list of (output index, ratio_active) at each output, epochs)."""
    dut = TunableDdc()
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    out, tags, epochs = [], [], []
    ev = dict(events)

    async def bench(ctx):
        ctx.set(dut.inc, inc); ctx.set(dut.ratio, idx); ctx.set(dut.gain, gain)
        for _ in range(4):
            await ctx.tick()
        for n, v in enumerate(x):
            if n in ev:
                for port, val in ev[n].items():
                    ctx.set(getattr(dut, port), val)
            for ph in range(2):
                if ph == 0:
                    ctx.set(dut.i_in, int(v.real)); ctx.set(dut.q_in, int(v.imag)); ctx.set(dut.stb_in, 1)
                else:
                    ctx.set(dut.stb_in, 0)
                await ctx.tick()
                if ctx.get(dut.stb):
                    out.append(complex(ctx.get(dut.i), ctx.get(dut.q))); tags.append(ctx.get(dut.ratio_active))
                if ctx.get(dut.epoch): epochs.append(n)
            if n_out is not None and len(out) >= n_out: break
        for _ in range(80):
            await ctx.tick()
            if ctx.get(dut.stb):
                out.append(complex(ctx.get(dut.i), ctx.get(dut.q))); tags.append(ctx.get(dut.ratio_active))
    sim.add_testbench(bench)
    sim.run()
    return np.array(out), tags, epochs


def as_c(a):
    return a[:, 0].astype(float) + 1j * a[:, 1].astype(float)


def tone(f_hz, n, amp, phase=0.0):
    return np.round(amp * np.exp(1j * (2 * np.pi * f_hz / FS * np.arange(n) + phase)))


def spectrum_db(y):
    Y = np.fft.fft(y * signal.windows.blackmanharris(len(y)))
    return 20 * np.log10(np.abs(Y) / np.sum(signal.windows.blackmanharris(len(y))) + 1e-12)


def test_tables_and_helpers():
    t = T.quarter_table()
    assert len(t) == 1024 and max(t) <= 65535 and min(t) > 0
    assert all(abs(c) < 1 << 17 for s in T.COEFS for c in s)
    assert T.nearest_ratio(2.048e6) == (RATIOS.index(30), 2e6)
    assert T.nearest_ratio(2.4e6) == (RATIOS.index(24), 2.5e6)
    assert T.nearest_ratio(250e3)[1] == 250e3
    assert T.nearest_ratio(20e6, max_rate=6e6) == (RATIOS.index(10), 6e6)
    inc, f = T.inc_for(-14e6)
    assert inc > 1 << 31 and abs(f + 14e6) < 0.01
    assert T.inc_for(1e6)[0] == round(1e6 / 60e6 * 2 ** 32)


def test_droop_and_alias_numbers():
    """The measurement behind the coefficient choice: per-ratio sets keep the passband (<= 0.4 fout = 80% of the output
    Nyquist) within 0.05 dB for every R; FIR+CIC stopband (aliases onto the passband in the final /2) below -80 dB; the CIC's
    own alias bands folding onto |f| <= 0.4 fout below -60 dB."""
    for k, r in enumerate(RATIOS):
        assert T.model_droop_db(k, 0.4) < 0.05, (r, T.model_droop_db(k))
        f = np.linspace(0.6, 1.0, 1000)
        assert 20 * np.log10(T.model_response(k, f).max()) < -80, r
        rc = r // 2
        # CIC alias bands: input frequencies m*fcic +- 0.2 fcic (m = 1..rc-1) fold onto |f| <= 0.2 fcic = 0.4 fout
        worst = max(T.cic_mag(mm + d, rc) for mm in range(1, rc) for d in np.linspace(-0.2, 0.2, 41))
        assert 20 * np.log10(worst) < -60, (r, 20 * np.log10(worst))


def test_gain_flat_across_ratios():
    """DC gain of the quantised CIC + FIR including the per-ratio shift and the trim in the coefficients: equal for all R."""
    g = []
    for k, r in enumerate(RATIOS):
        rc = r // 2
        g.append(rc ** T.CIC_ORDER / 2 ** T.CIC_SHIFT[k] * sum(T.full_taps(k)) / 2 ** T.COEF_SCALE_LOG2)
    g = 20 * np.log10(np.array(g))
    assert np.ptp(g) < 0.01 and abs(g).max() < 0.01, g


def test_model_tone_all_ratios():
    """Model only (fast): a tone 0.2 fout off the tuned centre comes out at that frequency with unity gain on every R."""
    for k, r in enumerate(RATIOS):
        fout = FS / r
        n_out = 256
        n = (n_out + MUTE + 4) * r
        f0 = 7.3e6
        x = tone(f0 + 0.2 * fout, n, 1500)
        inc, _ = T.inc_for(f0)
        y = as_c(model(x.real, x.imag, inc, k))[8:]
        amp = np.sqrt(np.mean(np.abs(y) ** 2)) / (1500 * 16)
        assert abs(20 * np.log10(amp)) < 0.1, (r, amp)
        ph = np.angle(y[1:] * np.conj(y[:-1]))
        assert abs(np.median(ph) / (2 * np.pi) - 0.2) < 1e-3, r


@pytest.mark.parametrize("idx,gain", [(0, 0), (1, 3), (6, 0)])
def test_bit_exact(idx, gain):
    """Gateware == model() sample for sample: noise plus two tones, an arbitrary increment, ratios 8 / 10 / 30."""
    r = RATIOS[idx]
    n_out = 40
    n = (n_out + MUTE + 3) * r
    rng = np.random.default_rng(idx)
    x = tone(-5.1e6, n, 900) + tone(2.2e6, n, 400) + np.round(rng.normal(0, 60, n) + 1j * rng.normal(0, 60, n))
    x = np.clip(x.real, -2048, 2047) + 1j * np.clip(x.imag, -2048, 2047)
    inc = 0x9ABC_DEF1
    y, tags, _ = run(x, inc, idx, gain)
    ref = as_c(model(x.real, x.imag, inc, idx, gain))
    k = min(len(y), len(ref))
    assert k >= n_out
    assert np.array_equal(y[:k], ref[:k]), np.nonzero(y[:k] != ref[:k])[0][:5]
    assert set(tags) == {idx}


def test_tone_image_and_spurs():
    """Gateware, R = 8 (7.5 MS/s): a full-scale tone 1.1 MHz above the tuned centre comes out at +1.1 MHz, amplitude
    2047 x 16 within 0.1 dB, nothing at -1.1 MHz (the image) or anywhere else above -65 dBc."""
    idx = 0; r = RATIOS[idx]; fout = FS / r
    n_out = 512
    n = (n_out + MUTE + 3) * r
    fc = -11.3e6
    inc, freal = T.inc_for(fc)
    df = 1.1e6
    x = tone(freal + df, n, 2047)
    y, _, _ = run(x, inc, idx, n_out=n_out + 4)
    y = y[4:4 + n_out]
    amp = np.sqrt(np.mean(np.abs(y) ** 2)) / (2047 * 16)
    assert abs(20 * np.log10(amp)) < 0.1, amp
    s = spectrum_db(y)
    f = np.fft.fftfreq(len(y), 1 / fout)
    k0 = np.argmax(s)
    assert abs(f[k0] - df) < 2 * fout / len(y)
    img = np.argmin(np.abs(f + df))
    assert s[img] - s[k0] < -65, s[img] - s[k0]
    mask = np.abs(f - f[k0]) > 8 * fout / len(y)
    assert s[mask].max() - s[k0] < -65, s[mask].max() - s[k0]


def test_ratio_switch_at_runtime():
    """Switch R 8 -> 16 mid-stream: ratio_active follows, an epoch strobe marks it, MUTE outputs are suppressed, and what
    comes out afterwards is exactly the model of the new ratio started from a cleared CIC at the switch."""
    n1 = 60 * 8
    n2 = (30 + MUTE + 4) * 16
    x = tone(3.3e6, n1 + n2, 1200) + tone(-0.4e6, n1 + n2, 300)
    inc, _ = T.inc_for(3.0e6)
    y, tags, epochs = run(x, inc, 0, events=[(n1, {"ratio": 3})])
    sw = tags.index(3)
    assert all(t == 0 for t in tags[:sw]) and all(t == 3 for t in tags[sw:])
    assert any(n1 <= e <= n1 + 2 for e in epochs)
    assert sw <= n1 // 8 - MUTE + 2                 # before the switch: outputs of R = 8 only
    after = y[sw:]
    mi, mq = nco_mix(x.real, x.imag, inc)
    best = None
    for start in range(n1 - 4, n1 + 8):              # where the cleared CIC took its first sample
        ref = as_c(cic_fir(mi[start:], mq[start:], 3)[MUTE:])
        k = min(len(after), len(ref))
        if k > 10 and np.array_equal(after[:k], ref[:k]):
            best = start; break
    assert best is not None


def test_retune_at_runtime():
    """A new increment takes effect at once with a continuous phase: the output tone moves by the retune."""
    idx = 0; r = RATIOS[idx]
    n = 160 * r
    x = tone(2.0e6, n, 1500)
    inc1, f1 = T.inc_for(1.5e6)
    inc2, f2 = T.inc_for(2.5e6)
    y, _, epochs = run(x, inc1, idx, events=[(n // 2, {"inc": inc2})])
    assert any(n // 2 <= e <= n // 2 + 2 for e in epochs)
    fout = FS / r
    def freq(seg):
        return np.median(np.angle(seg[1:] * np.conj(seg[:-1]))) / (2 * np.pi) * fout
    h = len(y) // 2
    assert abs(freq(y[5:h - 10]) - (2.0e6 - f1)) < 2e3
    assert abs(freq(y[h + 15:]) - (2.0e6 - f2)) < 2e3
