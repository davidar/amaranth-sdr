"""amaranth_dsp.splice: Combiner, RailGuard and FrameMeta against their clock-level models, the ratio tracker's
estimate and hold, the wrapper for raw samples, and the guard window on a real ChannelBank."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_dsp.splice import (Combiner, CombinerModel, RailGuard, railguard_model, SplicePre, KFRAC, KW, PIPE)

CFG_PORTS = ("mode", "freeze", "host_k_en", "host_k_re", "host_k_im", "fshift", "rb_bin", "clear_max", "kmin")
IN_PORTS = ("a_i", "a_q", "b_i", "b_q", "stb", "bin", "first", "hot") + CFG_PORTS
OUT_PORTS = ("o_i", "o_q", "o_stb", "o_bin", "o_spliced", "n_spliced", "n_entries", "n_sat", "age", "age_max",
             "rb_k_re", "rb_k_im", "rb_e")


def run_combiner(dut, clocks):
    """Drive the per-clock input dicts, return per-clock output dicts (values during each clock)."""
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    got = []

    async def bench(ctx):
        for c in clocks:
            for k, v in c.items():
                ctx.set(getattr(dut, k), v)
            got.append({k: ctx.get(getattr(dut, k)) for k in OUT_PORTS})
            await ctx.tick()
    sim.add_testbench(bench)
    sim.run()
    return got


def bin_stream(nbins, nframes, a, b, hot_frames, spacing=1, cfg=None, cfg_at=None):
    """Per-clock inputs for a bin stream: bins 0..nbins-1 back to back (spacing clocks apart), a/b (nframes, nbins)
    complex ints, hot per frame. cfg_at: {clock: dict} config changes."""
    clocks, t = [], 0
    cfg_at = cfg_at or {}
    for f in range(nframes):
        for k in range(nbins):
            for s in range(spacing):
                c = dict(a_i=0, a_q=0, b_i=0, b_q=0, stb=0, bin=0, first=0, hot=int(hot_frames[f]))
                if s == 0:
                    c.update(a_i=int(a[f, k].real), a_q=int(a[f, k].imag), b_i=int(b[f, k].real), b_q=int(b[f, k].imag),
                             stb=1, bin=k, first=int(k == 0))
                if t == 0 and cfg:
                    c.update(cfg)
                if t in cfg_at:
                    c.update(cfg_at[t])
                clocks.append(c)
                t += 1
    return clocks


def model_run(nbins, clocks, **kw):
    mdl = CombinerModel(nbins, **kw)
    return [mdl.step(**c) for c in clocks]


@pytest.mark.parametrize("nbins,spacing,iw,ow", [(12, 1, 16, 16), (3, 1, 16, 16), (1, 2, 12, 16)])
def test_combiner_bit_exact_against_model(nbins, spacing, iw, ow):
    """Random bins, a hot burst, mode/freeze/host-k changes and a forced saturation: hardware == model, clock
    for clock, on every output and status port."""
    rng = np.random.default_rng(nbins)
    nf = 160 if nbins > 1 else 900
    lim = 1 << (iw - 1)
    k_true = rng.normal(size=nbins) + 1j * rng.normal(size=nbins)
    a = (rng.normal(size=(nf, nbins)) + 1j * rng.normal(size=(nf, nbins))) * lim / 6
    b = a / (k_true * 8)
    b = b + (rng.normal(size=b.shape) + 1j * rng.normal(size=b.shape)) * 2
    big = [nf // 3 + 3, nf * 3 // 5 + 2, nf * 3 // 5 + 5, 7]
    b[big, :] = (lim - 1) * (1 + 1j)                         # B k saturates there when spliced
    clip = lambda x: np.clip(np.round(x.real), -lim, lim - 1) + 1j * np.clip(np.round(x.imag), -lim, lim - 1)
    a, b = clip(a), clip(b)
    hot = np.zeros(nf, int); hot[nf // 3: nf // 3 + 20] = 1; hot[nf // 2] = 1
    per = nbins * spacing
    cfg_at = {per * (nf * 3 // 5): dict(mode=2), per * (nf * 3 // 4): dict(mode=1),
              per * (nf * 4 // 5): dict(mode=0, freeze=1), per * (nf * 5 // 6): dict(freeze=0, host_k_en=1,
              host_k_re=-3 << KFRAC, host_k_im=77), per * (nf * 9 // 10): dict(host_k_en=0, clear_max=1),
              per * (nf * 9 // 10) + 1: dict(clear_max=0),
              per * (nf * 7 // 8): dict(kmin=4000)}             # bins with a small tracked k take the host k
    clocks = bin_stream(nbins, nf, a, b, hot, spacing=spacing, cfg=dict(fshift=4, rb_bin=nbins - 1), cfg_at=cfg_at)
    dut = Combiner(nbins, in_width=iw, out_width=ow, sel_out=False)
    hw = run_combiner(dut, clocks)
    sw = model_run(nbins, clocks, in_width=iw, out_width=ow)
    for t, (h, s) in enumerate(zip(hw, sw)):
        for k in OUT_PORTS:
            assert h[k] == s[k], (t, k, h[k], s[k])
    assert (hw[-1]["n_sat"] > 0) == (ow == iw) and hw[-1]["n_entries"] >= 2 and hw[-1]["n_spliced"] > 0
    assert hw[-1]["rb_e"] > 0


def test_tracker_estimate_and_hold():
    """Model only (exact = hardware by the test above): k_b converges to A/B per bin within the noise, holds its
    value through a hot stretch in which B changes completely, and re-converges after it."""
    rng = np.random.default_rng(3)
    nbins, nf = 12, 600
    k_true = 10 * np.exp(1j * np.linspace(0, 5, nbins)) * np.linspace(0.6, 1.5, nbins)
    s = (rng.normal(size=(nf, nbins)) + 1j * rng.normal(size=(nf, nbins))) * 300
    a = np.round(s.real) + 1j * np.round(s.imag)
    b = s / k_true + (rng.normal(size=s.shape) + 1j * rng.normal(size=s.shape)) * 0.5
    hot = np.zeros(nf, int); hot[300:400] = 1
    b[300:400] *= -5j                                          # garbage while hot: must not reach k
    b = np.round(b.real) + 1j * np.round(b.imag)
    mdl = CombinerModel(nbins)
    ks = {}
    for t, c in enumerate(bin_stream(nbins, nf, a, b, hot, cfg=dict(fshift=6))):
        mdl.step(**c)
        if t % 12 == 0:
            ks[t // 12] = [complex(*v[:2]) / (1 << KFRAC) for v in mdl.kmem[:nbins]]
    # the divider needs one round (12 bins x 20 clocks = 20 frames) to publish the last clean accumulators
    k299, k330, k399, k599 = (np.array(ks[f]) for f in (299, 330, 399, 599))
    err = np.abs(k299 / k_true - 1)
    print("relative k error per bin before the burst:", np.round(err, 4))
    assert err.max() < 0.02
    assert np.array_equal(k330, k399)                          # held exactly through the hot stretch
    assert np.abs(k599 / k_true - 1).max() < 0.02


def test_railguard_against_model():
    rng = np.random.default_rng(5)
    for lat, lead, trail in [(61, 40, 135), (121, 40, 339), (61, 0, 0), (121, 7, 3), (5, 1, 2), (1, 3, 4)]:
        n = 3000
        stb = [(t % 2 == 0) for t in range(n)]
        hot = [int(stb[t] and rng.random() < 0.004) for t in range(n)]
        dut = RailGuard(lat)
        sim = Simulator(dut)
        sim.add_clock(1e-8)
        got = []

        async def bench(ctx):
            ctx.set(dut.lead, lead); ctx.set(dut.trail, trail)
            for t in range(n):
                ctx.set(dut.stb, stb[t]); ctx.set(dut.hot, hot[t])
                got.append(ctx.get(dut.flag))
                await ctx.tick()
        sim.add_testbench(bench)
        sim.run()
        want = railguard_model(stb, hot, lat, lead, trail)
        assert got == want, (lat, lead, trail)


def test_splice_pre_window_and_ratio():
    """SplicePre: hot sample at s flags exactly the output samples s - trail .. s + lead (clamped lead), and in
    auto mode the spliced samples equal round(k B) with k the tracked ratio of a constant-ratio pair."""
    rng = np.random.default_rng(9)
    n = 1400
    k_true = 12 * np.exp(0.7j)
    s = (rng.normal(size=n) + 1j * rng.normal(size=n)) * 120
    b = s / k_true
    a = np.round(s.real) + 1j * np.round(s.imag)
    b = np.round(b.real) + 1j * np.round(b.imag)
    hot_at = [900]
    a[hot_at[0]] = 1500 + 1500j                                 # over the threshold (1450)
    dut = SplicePre(lead_max=40)
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    outs = []
    lead, trail = 30, 50

    async def bench(ctx):
        ctx.set(dut.lead, lead); ctx.set(dut.trail, trail); ctx.set(dut.fshift, 6)
        for t in range(n + 60):
            k = t
            v = (a[k], b[k]) if k < n else (0, 0)
            ctx.set(dut.a_i, int(np.real(v[0]))); ctx.set(dut.a_q, int(np.imag(v[0])))
            ctx.set(dut.b_i, int(np.real(v[1]))); ctx.set(dut.b_q, int(np.imag(v[1]))); ctx.set(dut.stb, 1)
            await ctx.tick()
            if ctx.get(dut.o_stb):
                outs.append((ctx.get(dut.o_i), ctx.get(dut.o_q), ctx.get(dut.o_spliced)))
            ctx.set(dut.stb, 0)
            await ctx.tick()
            if ctx.get(dut.o_stb):
                outs.append((ctx.get(dut.o_i), ctx.get(dut.o_q), ctx.get(dut.o_spliced)))
    sim.add_testbench(bench)
    sim.run()
    seq = outs                                                  # the first lead_max + 1 outputs are the empty line
    first_real = next(j for j, o in enumerate(seq) if (o[0], o[1]) == (int(a[0].real), int(a[0].imag)))
    seq = seq[first_real:first_real + n]
    spliced = [j for j, o in enumerate(seq) if o[2]]
    assert spliced == list(range(hot_at[0] - lead, hot_at[0] + trail + 1)), (spliced[:3], spliced[-3:])
    for j in spliced:
        if j == hot_at[0]:
            continue
        o = complex(seq[j][0], seq[j][1])
        assert abs(o - s[j]) < 0.03 * abs(s[j]) + 0.75 * abs(k_true), (j, o, s[j])   # B quantised to 1 LSB
    for j in range(len(seq)):
        if j not in spliced:
            assert complex(seq[j][0], seq[j][1]) == a[j]


@pytest.mark.parametrize("kind,lead,trail", [("zigbee", 40, 20), ("ble", 40, 50), ("ble", 7, 0)])
def test_guard_window_on_a_real_bank(kind, lead, trail):
    """Premix + ChannelBank + RailGuard(3 + bank latency) + Combiner, wired as a two-chain receiver wires them: one hot
    sample s makes exactly the frames f with f*D in [s - lead, s + trail] go out spliced (lead clamped to the bank's
    lead_max), with the flag applied from the frame's first bin to its last."""
    from amaranth import Elaboratable, Module, Signal, signed
    from amaranth_dsp.premix import Premix
    from amaranth_dsp.channelbank import ChannelBank

    class H(Elaboratable):
        def __init__(self):
            self.i = Signal(signed(12)); self.stb = Signal(); self.hot = Signal()
            self.bank = ChannelBank(kind)
            self.g = RailGuard(3 + self.bank.latency)
            self.c = Combiner(self.bank.m)

        def elaborate(self, platform):
            m = Module()
            m.submodules.pm = pm = Premix(-1)
            m.submodules.bank = b = self.bank
            m.submodules.g = g = self.g
            m.submodules.c = c = self.c
            m.d.comb += [pm.i_in.eq(self.i), pm.q_in.eq(0), pm.stb_in.eq(self.stb), b.i_in.eq(pm.i), b.q_in.eq(pm.q),
                         b.stb_in.eq(pm.stb), g.stb.eq(self.stb), g.hot.eq(self.hot), g.lead.eq(lead), g.trail.eq(trail),
                         c.a_i.eq(b.i), c.a_q.eq(b.q), c.stb.eq(b.stb), c.bin.eq(b.bin), c.first.eq(b.sel[0]),
                         c.hot.eq(g.flag)]
            return m

    h = H()
    m, D, lat = h.bank.m, h.bank.m // 2, 3 + h.bank.latency
    lead_e = min(lead, h.g.lead_max)
    s_hot = 40 * D + 3
    nsamp = s_hot + trail + lat + 12 * D
    sim = Simulator(h)
    sim.add_clock(1e-8)
    seen = []                                                   # (clock, bin, spliced) of every output strobe

    async def bench(ctx):
        t = 0
        for s in range(nsamp):
            for ph in range(2):
                ctx.set(h.stb, ph == 0); ctx.set(h.hot, int(ph == 0 and s == s_hot)); ctx.set(h.i, 5)
                if ctx.get(h.c.o_stb):
                    seen.append((t, ctx.get(h.c.o_bin), ctx.get(h.c.o_spliced)))
                await ctx.tick()
                t += 1
    sim.add_testbench(bench)
    sim.run()
    frames = {}
    for t, k, sp in seen:
        x = t - PIPE - lat - k                                  # clock of sample f*D's strobe, relative to clock 0
        assert x % (2 * D) == 0, (t, k)
        frames.setdefault(x // (2 * D), []).append(sp)
    got = sorted(f for f, v in frames.items() if any(v))
    assert all(all(v) or not any(v) for v in frames.values())   # whole frames
    want = [f for f in frames if s_hot - lead_e <= f * D <= s_hot + trail]
    assert got == sorted(want), (str(got), str(sorted(want)))


def test_framemeta_against_model():
    """FrameMeta == framemeta_model clock for clock: a bin stream with spacing, full-scale and -32768 samples,
    random splice decisions, SOF/EOF pulses of receivers (two of them on one bin), SOFs colliding with strobes."""
    from amaranth_dsp.splice import FrameMeta, framemeta_model
    rng = np.random.default_rng(11)
    nbins, bins = 6, [0, 2, 2, 5]
    steps, t = [], 0
    for f in range(220):
        for k in range(nbins):
            for s_ in range(2):
                st = dict(stb=0, bin=0, a_i=0, a_q=0, b_i=0, b_q=0, o_stb=0, o_bin=0, o_spliced=0, sof=0, eof=0)
                if s_ == 0:
                    sc = 1 << int(rng.integers(0, 16))
                    v = [int(x) for x in rng.integers(-sc, sc, 4)]
                    if rng.random() < 0.05: v[int(rng.integers(0, 4))] = -32768
                    st.update(stb=1, bin=k, a_i=v[0], a_q=v[1], b_i=v[2], b_q=v[3])
                if (t + 3) % 2 == 0:                                # the Combiner's output stream, some clocks later
                    st.update(o_stb=1, o_bin=(t // 2) % nbins, o_spliced=int(f // 20 % 3 == 1 or rng.random() < 0.1))
                if rng.random() < 0.02: st["sof"] = int(rng.integers(1, 16))
                if rng.random() < 0.02: st["eof"] = int(rng.integers(1, 16))
                steps.append(st); t += 1
    dut = FrameMeta(nbins, bins)
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    got = []

    async def bench(ctx):
        for st in steps:
            for k, v in st.items():
                ctx.set(getattr(dut, k), v)
            got.append([(ctx.get(dut.spl_any[n]), ctx.get(dut.spl_sof[n]), ctx.get(dut.peak_a[n]),
                         ctx.get(dut.peak_b[n])) for n in range(len(bins))])
            await ctx.tick()
    sim.add_testbench(bench)
    sim.run()
    want = framemeta_model(steps, nbins, bins)
    for t, (h, s) in enumerate(zip(got, want)):
        assert h == s, (t, h, s)
    assert any(r[0][2] >= 100 for r in got) and any(r[1][0] for r in got) and any(r[3][1] for r in got)


@pytest.mark.parametrize("delay", [7, 530])
def test_framemeta_delay_follows_late_receiver_events(delay):
    """FrameMeta(delay=D) for receivers whose events come a constant D clocks late (a folded receiver bank):
    fed the same bank streams and the receivers' SOF/EOF D clocks later, its outputs at t + D are what
    FrameMeta (= framemeta_model) gives at t with the events on time, so the EOF word's splice metadata is unchanged."""
    from amaranth_dsp.splice import FrameMeta, framemeta_model
    rng = np.random.default_rng(23)
    nbins, bins = 6, [0, 2, 2, 5]
    steps, t = [], 0
    for f in range(240):
        for k in range(nbins):
            for s_ in range(2):
                st = dict(stb=0, bin=0, a_i=0, a_q=0, b_i=0, b_q=0, o_stb=0, o_bin=0, o_spliced=0, sof=0, eof=0)
                if s_ == 0:
                    sc = 1 << int(rng.integers(0, 16))
                    v = [int(x) for x in rng.integers(-sc, sc, 4)]
                    st.update(stb=1, bin=k, a_i=v[0], a_q=v[1], b_i=v[2], b_q=v[3])
                if (t + 3) % 2 == 0:
                    st.update(o_stb=1, o_bin=(t // 2) % nbins, o_spliced=int(f // 20 % 3 == 1 or rng.random() < 0.1))
                if t > 40 and rng.random() < 0.02: st["sof"] = int(rng.integers(1, 16))
                if rng.random() < 0.02: st["eof"] = int(rng.integers(1, 16))
                steps.append(st); t += 1
    steps += [dict(stb=0, bin=0, a_i=0, a_q=0, b_i=0, b_q=0, o_stb=0, o_bin=0, o_spliced=0, sof=0, eof=0)
              for _ in range(delay)]
    late = [dict(st) for st in steps]                      # the same streams, SOF/EOF delay clocks later
    for t in range(len(steps)):
        late[t]["sof"] = steps[t - delay]["sof"] if t >= delay else 0
        late[t]["eof"] = steps[t - delay]["eof"] if t >= delay else 0
    dut = FrameMeta(nbins, bins, delay=delay)
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    got = []

    async def bench(ctx):
        for st in late:
            for k, v in st.items():
                ctx.set(getattr(dut, k), v)
            got.append([(ctx.get(dut.spl_any[n]), ctx.get(dut.spl_sof[n]), ctx.get(dut.peak_a[n]),
                         ctx.get(dut.peak_b[n])) for n in range(len(bins))])
            await ctx.tick()
    sim.add_testbench(bench)
    sim.run()
    want = framemeta_model(steps, nbins, bins)
    n_eof = 0
    for t in range(len(steps) - delay):
        assert got[t + delay] == want[t], (t, got[t + delay], want[t])
        n_eof += bool(steps[t]["eof"])
    assert n_eof > 20 and any(r[0][2] >= 100 for r in want) and any(r[1][0] for r in want)
