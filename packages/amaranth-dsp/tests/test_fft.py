import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_dsp.fft import Fft, fft_golden, plan, default_radices, out_width


def run_fft(dut, frames, stb=None, sof=None):
    """Stream frames (lists of (i, q)) back to back. stb: per-clock enable pattern (bools; samples
    are consumed only where it is high; padded with ones). sof: per-sample sof flags (default:
    first sample of every frame). Returns [(clock, i, q, sof_out)] for every stb_out, plus the
    clocks at which sof_in was taken."""
    x = [s for f in frames for s in f]
    n = len(frames[0])
    if sof is None:
        sof = [(k % n) == 0 for k in range(len(x))]
    flush = dut.latency + 2 * n
    out, sof_clk = [], []
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)

    async def bench(ctx):
        k, clk = 0, 0
        while k < len(x) + flush:
            en = True if stb is None or clk >= len(stb) else bool(stb[clk])
            if en:
                a, b = x[k] if k < len(x) else (0, 0)
                s = sof[k] if k < len(x) else False
                ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.sof_in, s)
                if s:
                    sof_clk.append(clk)
                k += 1
            else:   # junk on the data lines while the strobe is low
                ctx.set(dut.i_in, 12345); ctx.set(dut.q_in, -999); ctx.set(dut.sof_in, 1)
            ctx.set(dut.stb_in, en)
            await ctx.tick()
            clk += 1
            if ctx.get(dut.stb_out):
                out.append((clk, ctx.get(dut.i_out), ctx.get(dut.q_out), ctx.get(dut.sof_out)))
            elif ctx.get(dut.sof_out):
                raise AssertionError("sof_out without stb_out")

    sim.add_testbench(bench)
    sim.run()
    return out, sof_clk


def rand_frames(rng, n, count, amp=32768):
    return [list(zip(rng.integers(-amp, amp, n).tolist(), rng.integers(-amp, amp, n).tolist()))
            for _ in range(count)]


def check_frames(out, frames, n, **kw):
    assert len(out) >= n * len(frames)
    for k, f in enumerate(frames):
        blk = out[k * n:(k + 1) * n]
        assert [o[3] for o in blk] == [1] + [0] * (n - 1), f"sof_out misplaced in frame {k}"
        assert [(o[1], o[2]) for o in blk] == fft_golden(f, **kw), f"frame {k} differs from model"


# --- model -------------------------------------------------------------------------------------

@pytest.mark.parametrize("n,pfa", [(12, True), (30, True), (12, False), (30, False), (8, True),
                                   (20, True), (60, True), (16, False)])
def test_model_matches_numpy(n, pfa):
    rng = np.random.default_rng(n)
    for f in rand_frames(rng, n, 50, amp=20000):
        x = np.array([complex(*v) for v in f])
        y = np.array([complex(*v) for v in fft_golden(f, pfa=pfa)])
        err = np.abs(y - np.fft.fft(x))
        assert err.max() < 4 + n / 10, err.max()


@pytest.mark.parametrize("n", [12, 30, 8, 20, 60])
def test_plan_maps_are_permutations(n):
    for pfa in (True, False):
        p = plan(default_radices(n), pfa)
        assert sorted(p["inmap"]) == list(range(n)) and sorted(p["outmap"]) == list(range(n))
    assert all(tw is None for _, _, tw in plan(default_radices(30))["stages"])   # 2, 3, 5 coprime
    assert all(tw is None for _, _, tw in plan(default_radices(12))["stages"])   # 3, 4 coprime


# --- hardware ----------------------------------------------------------------------------------

@pytest.mark.parametrize("n", [12, 30])
def test_random_back_to_back(n):
    """Continuous strobes: bit-exact to the model frame after frame, one bin per clock with no
    holes, sof_out every n bins, latency exactly dut.latency clocks."""
    rng = np.random.default_rng(100 + n)
    dut = Fft(n, 16)
    frames = rand_frames(rng, n, 40)
    out, sof_clk = run_fft(dut, frames)
    check_frames(out, frames, n)
    clks = [o[0] for o in out]
    assert clks == list(range(clks[0], clks[0] + len(clks))), "stb_out not continuous"
    sofs = [o[0] for o in out if o[3]]
    assert all(b - a == n for a, b in zip(sofs, sofs[1:]))
    # sof_in taken during clock c is seen as sof_out after tick c + latency.
    assert [s - c for s, c in zip(sofs, sof_clk)] == [dut.latency] * len(sof_clk)
    assert out_width(n, 16) == len(dut.i_out)


@pytest.mark.parametrize("n", [12, 30])
def test_strobe_gaps(n):
    """stb_in low at random, including inside frames and on long runs: same bins, in order."""
    rng = np.random.default_rng(200 + n)
    dut = Fft(n, 16)
    frames = rand_frames(rng, n, 20)
    stb = (rng.random(4000) < 0.6).tolist()
    stb[300:340] = [False] * 40
    out, _ = run_fft(dut, frames, stb=stb)
    check_frames(out, frames, n)


@pytest.mark.parametrize("n", [12, 30])
def test_impulses_and_tones(n):
    """An impulse at position m gives amplitude A with phase -2 pi k m / n in every bin; a tone in
    bin k lands in bin k at n * A and leaves only input-rounding leakage elsewhere."""
    dut = Fft(n, 16)
    A = 10000
    t = np.arange(n)
    imp = [[(A if s == m else 0, -A if s == m else 0) for s in range(n)] for m in range(n)]
    tones = [list(zip(np.round(A * np.cos(2 * np.pi * k * t / n)).astype(int).tolist(),
                      np.round(A * np.sin(2 * np.pi * k * t / n)).astype(int).tolist())) for k in range(n)]
    frames = imp + tones
    out, _ = run_fft(dut, frames)
    check_frames(out, frames, n)
    y = np.array([complex(o[1], o[2]) for o in out[:len(frames) * n]]).reshape(len(frames), n)
    for m in range(n):
        want = complex(A, -A) * np.exp(-2j * np.pi * np.arange(n) * m / n)
        assert np.abs(y[m] - want).max() <= 2.5
    for k in range(n):
        Y = y[n + k]
        assert abs(abs(Y[k]) / (n * A) - 1) < 1e-4
        ref = np.fft.fft(np.array([complex(*v) for v in tones[k]]))
        assert np.abs(Y - ref).max() < 4                         # only rounding beyond the input's
        others = np.abs(np.delete(Y, k))
        assert others.max() < 1e-4 * n * A, (k, others.max())    # leakage > 80 dB down


def worst_case(n, k):
    """Square-corner input maximising Re X[k] (x * W^{kt} has real part i*cos + q*sin)."""
    t = np.arange(n)
    c, s = np.cos(2 * np.pi * k * t / n), np.sin(2 * np.pi * k * t / n)
    return [(32767 if cc >= 0 else -32768, 32767 if ss >= 0 else -32768) for cc, ss in zip(c, s)]


def test_12_point_cannot_overflow():
    """At n = 12 the worst case still fits width + 4 bits (no 45-degree twiddles), so 12-point
    output never saturates; at n = 30 it can (see test_saturation)."""
    lim = (1 << (out_width(12, 16) - 1)) - 1
    for k in range(12):
        g = fft_golden(worst_case(12, k))
        assert max(max(abs(a), abs(b)) for a, b in g) < lim


def test_saturation():
    """Square-corner inputs can exceed the 30-point output width; hardware and model both
    saturate and agree bit for bit."""
    n, k = 30, 1
    dut = Fft(n, 16)
    f = worst_case(n, k)
    assert fft_golden(f)[k][0] == (1 << (out_width(n, 16) - 1)) - 1, "test input should saturate"
    out, _ = run_fft(dut, [f, f, f])
    check_frames(out, [f, f, f], n)


@pytest.mark.parametrize("n", [12, 30])
def test_misplaced_sof_recovers(n):
    """A frame cut short by an early sof_in: the frames from that sof on come out exact and on
    the n-grid again. (The short frame and the two before it, whose read-out the ping-pong buffers
    cut short, are garbage; one output frame is short.)"""
    rng = np.random.default_rng(300 + n)
    dut = Fft(n, 16)
    head = rand_frames(rng, n, 3)
    stub = rand_frames(rng, n, 1)[0][:n // 2 + 1]       # an incomplete frame ...
    tail = rand_frames(rng, n, 6)                       # ... then a sof and good frames again
    frames_flat = [s for f in head for s in f] + stub + [s for f in tail for s in f]
    sof = ([(k % n) == 0 for k in range(3 * n)] + [True] + [False] * (len(stub) - 1)
           + [(k % n) == 0 for k in range(6 * n)])
    out, _ = run_fft(dut, [frames_flat], sof=sof)
    vals = [(o[1], o[2]) for o in out]
    sofs = [i for i, o in enumerate(out) if o[3]]
    assert vals[:n] == fft_golden(head[0])
    gaps = [b - a for a, b in zip(sofs, sofs[1:])]
    assert gaps.count(n) == len(gaps) - 1 and len(stub) in gaps
    i0 = next(i for i in sofs if vals[i:i + n] == fft_golden(tail[0]))
    for k, f in enumerate(tail):
        assert vals[i0 + k * n:i0 + (k + 1) * n] == fft_golden(f), k
        assert out[i0 + k * n][3] == 1
    # Spoiled: frames whose read-out was cut short.
    assert vals[n:2 * n] != fft_golden(head[1])


@pytest.mark.parametrize("n,radices,pfa", [(12, [3, 4], False), (8, [4, 2], True), (20, [5, 4], False),
                                           (30, [2, 3, 5], True)])
def test_other_plans(n, radices, pfa):
    """Twiddled (non-coprime or forced) and reordered plans are bit-exact too."""
    rng = np.random.default_rng(400 + n)
    dut = Fft(n, 16, radices=radices, pfa=pfa)
    frames = rand_frames(rng, n, 6)
    out, _ = run_fft(dut, frames)
    check_frames(out, frames, n, radices=radices, pfa=pfa)


def test_64_point_radix4_17bit():
    """The Wi-Fi CSI receiver's FFT (amaranth-wifi: Fft(64, 17), radices 4, 4, 4): back-to-back frames with full-scale
    input, then strobe gaps, bit-exact against fft_golden."""
    rng = np.random.default_rng(64)
    dut = Fft(64, 17)
    frames = rand_frames(rng, 64, 3, amp=1 << 16)
    out, _ = run_fft(dut, frames)
    check_frames(out, frames, 64, width=17)
    dut = Fft(64, 17)
    stb = (rng.random(64 * 4 * 3) < 0.4).astype(int)
    frames = rand_frames(rng, 64, 2, amp=1 << 16)
    out, _ = run_fft(dut, frames, stb=stb)
    check_frames(out, frames, 64, width=17)
