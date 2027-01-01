"""GfskMod in the Amaranth simulator against gfsk_model (bit-exact), and gfsk_model against floating-point GFSK
(phase trajectory, spectrum)."""
import math

import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_dsp.gfsk import GfskMod, gfsk_model, gfsk_float, gauss_pulse, inc_rom


def run(dut, frames, gap=0, max_clocks=400_000):
    """frames: list of (bits, carrier or None, rate, dev). Returns per frame [(clock, i, q)] and the take count."""
    sim = Simulator(dut)
    sim.add_clock(8e-9)
    out = [[] for _ in frames]
    takes = [0 for _ in frames]

    async def bench(ctx):
        t = 0
        for n, (bits, cw, rate, dev) in enumerate(frames):
            cw = cw or [0] * len(bits)
            if rate is not None:
                ctx.set(dut.rate, rate)
            if dev is not None:
                ctx.set(dut.dev, dev)
            k = 0

            def offer():
                kk = min(k, len(bits) - 1)
                ctx.set(dut.bit, bits[kk]); ctx.set(dut.carrier, cw[kk]); ctx.set(dut.last, int(kk == len(bits) - 1))
            offer()
            ctx.set(dut.start, 1)
            started = False
            async for _c, _r, take, stb, i, q, busy, active in ctx.tick().sample(
                    dut.take, dut.stb, dut.i, dut.q, dut.busy, dut.active):
                t += 1
                if not started:
                    ctx.set(dut.start, 0); started = True
                    continue
                if take:
                    k += 1; takes[n] += 1
                    offer()
                if stb:
                    out[n].append((t, i, q))
                if not busy or t > max_clocks:
                    break
            for _ in range(gap):
                await ctx.tick(); t += 1

    sim.add_testbench(bench)
    sim.run()
    return out, takes


def rnd_bits(seed, n):
    return [int(v) for v in np.random.default_rng(seed).integers(0, 2, n)]


def assert_exact(out, model):
    mi, mq = model
    assert [v[1] for v in out] == mi.tolist() and [v[2] for v in out] == mq.tolist()


# ---------------------------------------------------------------- gateware == model
def test_ble_defaults_bit_exact_and_timing():
    dut = GfskMod()
    bits = rnd_bits(1, 40)
    (out,), (takes,) = run(dut, [(bits, None, None, None)])
    assert takes == len(bits)
    assert len(out) == 60 * len(bits)
    assert set(np.diff([t for t, _, _ in out]).tolist()) == {2}
    assert_exact(out, dut.model(bits))


def test_carrier_symbols_hold_the_phase():
    dut = GfskMod()
    bits = [0] * 5 + rnd_bits(2, 20)
    cw = [1] * 5 + [0] * 20
    (out,), _ = run(dut, [(bits, cw, None, None)])
    assert_exact(out, dut.model(bits, cw))
    ph = np.angle(np.array([complex(i, q) for _, i, q in out[:300]]))
    assert np.all(ph == ph[0])


@pytest.mark.parametrize("n", [1, 2, 3])
def test_short_frames(n):
    dut = GfskMod(sps=8)
    bits = rnd_bits(10 + n, n)
    (out,), (takes,) = run(dut, [(bits, None, None, None)])
    assert takes == n and len(out) == 8 * n
    assert_exact(out, dut.model(bits))


def test_rectangular_2fsk_other_shape():
    """bt=None (plain 2-FSK), h = 0.75, 10 samples per symbol, a sample every third clock, 16-bit phase, 8-bit table."""
    dut = GfskMod(10, bt=None, h=0.75, acc_bits=16, phase_bits=8, amp=127, out_width=8, clocks_per_sample=3)
    bits = rnd_bits(3, 30)
    (out,), (takes,) = run(dut, [(bits, None, None, None)])
    assert takes == 30 and len(out) == 300
    assert set(np.diff([t for t, _, _ in out]).tolist()) == {3}
    assert_exact(out, dut.model(bits))
    # a rectangle: every symbol advances the phase by +-h*pi
    ph = np.unwrap(np.angle(np.array([complex(i, q) for _, i, q in out], dtype=complex)))
    adv = np.diff(np.concatenate([[0.0], ph[9::10]]))
    assert np.allclose(np.abs(adv), 0.75 * math.pi, atol=0.05)
    assert ((adv > 0).astype(int)).tolist() == bits


RATES = ((1, 1), (2, 1), (1, 2), (1, 4))


def test_rates_and_deviations_back_to_back():
    """Run-time rate and deviation, latched per frame: frames back to back with different settings."""
    dut = GfskMod(sps=12, rates=RATES, dev_bits=8, dev_unity=64)
    frames = [(rnd_bits(20, 12), None, 1, 64), (rnd_bits(21, 6), [1, 1, 0, 0, 0, 0], 3, 41),
              (rnd_bits(22, 9), None, 2, 128), (rnd_bits(23, 8), None, 0, 0)]
    outs, takes = run(dut, frames, gap=3)
    for (bits, cw, rate, dev), out, tk in zip(frames, outs, takes):
        assert tk == len(bits)
        assert len(out) == dut.samples_per_symbol(rate) * len(bits)
        assert set(np.diff([t for t, _, _ in out]).tolist()) == {2}
        assert_exact(out, dut.model(bits, cw, rate, dev))
    # dev 0: no deviation at all
    ph = [complex(i, q) for _, i, q in outs[3]]
    assert len(set(ph)) == 1


def test_rates_without_hold():
    """Several rates, none holding an entry (the hold counter has no bits)."""
    dut = GfskMod(sps=12, rates=((1, 1), (3, 1)))
    frames = [(rnd_bits(25, 7), None, 1, None), (rnd_bits(26, 5), None, 0, None)]
    outs, takes = run(dut, frames)
    for (bits, cw, rate, _), out, tk in zip(frames, outs, takes):
        assert tk == len(bits) and len(out) == dut.samples_per_symbol(rate) * len(bits)
        assert_exact(out, dut.model(bits, cw, rate))


def test_settings_are_latched_at_start():
    """rate / dev change mid-frame: the frame keeps what it started with."""
    dut = GfskMod(sps=12, rates=RATES, dev_bits=8)
    bits = rnd_bits(30, 10)
    sim = Simulator(dut); sim.add_clock(8e-9)
    out = []

    async def bench(ctx):
        k = 0
        ctx.set(dut.rate, 2); ctx.set(dut.dev, 90); ctx.set(dut.start, 1)
        ctx.set(dut.bit, bits[0]); ctx.set(dut.last, 0)
        await ctx.tick()
        ctx.set(dut.start, 0); ctx.set(dut.rate, 1); ctx.set(dut.dev, 10)
        async for _c, _r, take, stb, i, q, busy in ctx.tick().sample(dut.take, dut.stb, dut.i, dut.q, dut.busy):
            if take:
                k += 1
                kk = min(k, len(bits) - 1)
                ctx.set(dut.bit, bits[kk]); ctx.set(dut.last, int(kk == len(bits) - 1))
            if stb:
                out.append((0, i, q))
            if not busy:
                return

    sim.add_testbench(bench); sim.run()
    assert_exact(out, dut.model(bits, None, 2, 90))


# ---------------------------------------------------------------- model == floating point
@pytest.mark.parametrize("sps,bt,h", [(60, 0.5, 0.5), (16, 0.3, 0.5), (20, None, 1.0), (32, 1.0, 0.32)])
def test_model_phase_trajectory_follows_float(sps, bt, h):
    bits = rnd_bits(40, 200)
    i, q = gfsk_model(bits, sps=sps, bt=bt, h=h)
    ph = np.unwrap(np.angle(i + 1j * q))
    ref = np.unwrap(np.angle(gfsk_float(bits, sps, bt, h)))
    # 10-bit table: +-pi/1024 quantisation; the ROM rounding drifts by well under a degree over 200 symbols
    assert np.abs(ph - ref).max() < 0.02
    env = np.abs(i + 1j * q)
    assert env.min() > 2040 and env.max() < 2055


def test_model_spectrum_matches_float_and_gaussian_narrows_it():
    rng = np.random.default_rng(41)
    bits = [int(v) for v in rng.integers(0, 2, 2000)]
    sps = 16

    def psd(x, nfft=1024):
        x = x[:len(x) // nfft * nfft].reshape(-1, nfft) * np.hanning(nfft)
        p = (np.abs(np.fft.fft(x, axis=1)) ** 2).mean(axis=0)
        return np.fft.fftshift(p / p.sum())

    def obw99(p):
        c = np.cumsum(p)
        return np.searchsorted(c, 0.995) - np.searchsorted(c, 0.005)

    i, q = gfsk_model(bits, sps=sps, bt=0.5, h=0.5)
    pm = psd((i + 1j * q) / 2047.0)
    pf = psd(gfsk_float(bits, sps, 0.5, 0.5))
    assert abs(obw99(pm) - obw99(pf)) <= 2                      # bins of fs/1024
    # where there is power (above -40 dB of the peak), within 0.5 dB of the float spectrum
    band = pf > pf.max() * 1e-4
    assert np.abs(10 * np.log10(pm[band] / pf[band])).max() < 0.5
    # the same h without the Gaussian filter (plain 2-FSK, MSK) leaves far more power beyond +-1 symbol rate
    i2, q2 = gfsk_model(bits, sps=sps, bt=None, h=0.5)
    p2 = psd((i2 + 1j * q2) / 2047.0)
    far = np.abs(np.arange(1024) - 512) > 1024 // sps
    assert p2[far].sum() > 10 * pm[far].sum()


def test_rom_symbol_area():
    """Every pattern's steps over one symbol come to the h*pi the pulse gives, within the rounding."""
    for sps, h in ((60, 0.5), (8, 1.0)):
        rom = inc_rom(sps, 20, 0.5, h)
        p = gauss_pulse(sps, 0.5)
        for pat in range(8):
            a = [2 * ((pat >> b) & 1) - 1 for b in range(3)]
            want = (a[0] * p[2 * sps:].sum() + a[1] * p[sps:2 * sps].sum() + a[2] * p[:sps].sum()) * (1 << 19) * h
            assert abs(rom[pat].sum() - want) <= sps / 2


# ---------------------------------------------------------------- parameters
@pytest.mark.parametrize("kw", [
    dict(sps=1), dict(bt=0), dict(h=0), dict(h=2.5), dict(phase_bits=20), dict(amp=40000),
    dict(clocks_per_sample=1), dict(rates=()), dict(rates=((7, 1),)), dict(rates=((1, 0),)),
    dict(dev_bits=8, dev_unity=48), dict(dev_bits=6, dev_unity=64),
    dict(sps=4, h=1.9, dev_bits=8, dev_unity=1),          # a step of half a turn
])
def test_parameter_validation(kw):
    with pytest.raises(ValueError):
        GfskMod(**kw)


def test_ports_follow_the_options():
    assert not hasattr(GfskMod(), "rate") and not hasattr(GfskMod(), "dev")
    d = GfskMod(rates=RATES, dev_bits=8)
    assert len(d.rate) == 2 and len(d.dev) == 8 and d.dev.init == 64
    assert [d.samples_per_symbol(r) for r in range(4)] == [60, 30, 120, 240]


# ---------------------------------------------------------------------------------------------
# RawFramer: bytes -> symbols for GfskMod
# ---------------------------------------------------------------------------------------------

def run_raw(frames, rates=((1, 1), (1, 2)), max_clocks=600_000):
    """frames: list of (bytes, lead, rate, dev) through RawFramer + GfskMod, one after another. Returns per frame the
    (i, q) samples."""
    from amaranth import Module, Signal
    from amaranth_dsp.gfsk import RawFramer
    m = Module()
    m.submodules.mod = mod = GfskMod(8, rates=rates, dev_bits=8, dev_unity=64)
    m.submodules.fr = fr = RawFramer()
    start = Signal()
    m.d.comb += [start.eq(~mod.active & fr.pending), mod.start.eq(start), fr.begin.eq(start), fr.done.eq(mod.done),
                 mod.bit.eq(fr.sym_bit), mod.carrier.eq(fr.sym_carrier), mod.last.eq(fr.sym_last), fr.sym_take.eq(mod.take)]
    sim = Simulator(m)
    sim.add_clock(8e-9)
    out = [[] for _ in frames]

    async def bench(ctx):
        for n, (data, lead, rate, dev) in enumerate(frames):
            ctx.set(fr.lead, lead); ctx.set(mod.rate, rate); ctx.set(mod.dev, dev)
            k = 0; t = 0; seen = False
            ctx.set(fr.data, data[0]); ctx.set(fr.last, int(len(data) == 1)); ctx.set(fr.valid, 1)
            async for _c, _r, ready, stb, i, q, busy in ctx.tick().sample(fr.ready, mod.stb, mod.i, mod.q, mod.busy):
                t += 1
                if ready and k < len(data):
                    k += 1
                    if k < len(data):
                        ctx.set(fr.data, data[k]); ctx.set(fr.last, int(k == len(data) - 1))
                    else:
                        ctx.set(fr.valid, 0)
                if stb:
                    out[n].append((i, q))
                seen = seen or busy
                assert t < max_clocks
                if seen and not busy and k == len(data):
                    break

    sim.add_testbench(bench)
    sim.run()
    return out


def lsb_bits(data):
    return [(b >> k) & 1 for b in data for k in range(8)]


@pytest.mark.parametrize("lead, rate, dev", [(2, 0, 64), (5, 0, 64), (3, 1, 64), (2, 0, 40), (255, 0, 64)])
def test_raw_framer_is_lead_carrier_then_the_bytes_lsb_first(lead, rate, dev):
    data = bytes(np.random.default_rng(lead * 7 + rate).integers(0, 256, 6).tolist())
    rates = ((1, 1), (1, 2))
    (got,) = run_raw([(data, lead, rate, dev)], rates)
    bits = lsb_bits(data)
    jstep, hold = rates[rate]
    mi, mq = gfsk_model([0] * lead + bits, [1] * lead + [0] * len(bits), sps=8, jstep=jstep, hold=hold, dev=dev, dev_unity=64)
    assert len(got) == len(mi) and [g[0] for g in got] == list(mi) and [g[1] for g in got] == list(mq)


def test_raw_framer_frames_back_to_back_and_a_one_byte_frame():
    a, b, c = b"\x55\x0f\xf0", b"\xa5", b"\x00\xff"
    got = run_raw([(a, 2, 0, 64), (b, 4, 0, 64), (c, 2, 1, 64)])
    for g, (data, lead, rate) in zip(got, ((a, 2, 0), (b, 4, 0), (c, 2, 1))):
        jstep, hold = ((1, 1), (1, 2))[rate]
        mi, mq = gfsk_model([0] * lead + lsb_bits(data), [1] * lead + [0] * 8 * len(data), sps=8, jstep=jstep, hold=hold,
                            dev=64, dev_unity=64)
        assert [x[0] for x in g] == list(mi) and [x[1] for x in g] == list(mq)
