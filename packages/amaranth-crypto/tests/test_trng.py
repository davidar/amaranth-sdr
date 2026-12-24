"""RingOscTrng in Amaranth's simulator. Most tests replace the rings with signals the testbench drives (`ring=` is
the injection point), so every claim of the module docstring can be checked against a known ring pattern: the
restart timing, the raw words, the von Neumann pairs, the health tests (against sp80090b.health_tests), the bias meter
and the frequency counter. The last tests elaborate the two ring builders that ship."""
import numpy as np
import pytest
from amaranth import Signal, Fragment
from amaranth.back import rtlil
from amaranth.sim import Simulator

from amaranth_crypto.trng import RingOscTrng, model_ring, xilinx_ring
from amaranth_crypto.sp80090b import health_tests


class Driven:
    """A ring builder whose rings are testbench signals: ring g outputs drive[g] & its enable."""
    def __init__(self, n):
        self.drive = [Signal(name=f"drive{g}") for g in range(n)]

    def __call__(self, m, index, length, enable):
        return self.drive[index] & enable


def run(dut, rings, pattern, en=None, inputs=None, record=("raw_stb", "raw_bit")):
    """Tick the DUT once per row of `pattern` (n_ticks x n_rings, values set before the tick). en: per-tick enable
    (default all 1). inputs: {port: value or per-tick array}. Returns {name: array of the values after each tick}."""
    n = len(pattern)
    en = np.ones(n, dtype=int) if en is None else en
    inputs = inputs or {}
    out = {r: np.zeros(n, dtype=np.int64) for r in record}

    async def bench(ctx):
        for k in range(n):
            for g, s in enumerate(rings.drive):
                ctx.set(s, int(pattern[k][g]))
            ctx.set(dut.en, int(en[k]))
            for p, v in inputs.items():
                ctx.set(getattr(dut, p), int(v[k]) if hasattr(v, "__len__") else v)
            await ctx.tick()
            for r in record:
                out[r][k] = ctx.get(getattr(dut, r))

    sim = Simulator(dut); sim.add_clock(1e-8); sim.add_testbench(bench); sim.run()
    return out


def random_pattern(n, rings, seed):
    return np.random.default_rng(seed).integers(0, 2, (n, rings))


@pytest.mark.parametrize("dec, settle", [(0, 0), (2, 3), (3, 0), (1, 7)])
def test_restart_timing(dec, settle):
    """Disabled for 20 clocks, then enabled at tick E: sample instant n is the ring state at tick E + n * 2^dec - 1,
    instants 1..settle are dropped, and the strobe for instant n is visible after tick E + n * 2^dec + 1. A second
    disable / enable restarts the count the same way."""
    N, E, E2 = 4, 20, 400
    rings = Driven(N)
    dut = RingOscTrng(n_rings=N, ring=rings)
    n = 800
    pat = random_pattern(n, N, dec * 10 + settle)
    en = np.ones(n, dtype=int); en[:E] = 0; en[E2 - 30:E2] = 0
    o = run(dut, rings, pat, en, {"dec": dec, "settle": settle, "mask": (1 << N) - 1})
    P = 1 << dec
    for start, stop in ((E, E2 - 30), (E2, n)):
        want = {}
        k = 1
        while start + k * P - 1 < stop:                  # instants whose sample was taken enabled
            if k > settle and start + k * P + 1 < n:
                want[start + k * P + 1] = int(pat[start + k * P - 1].sum() & 1)
            k += 1
        got = {t: int(o["raw_bit"][t]) for t in range(start, min(stop + 3, n)) if o["raw_stb"][t]}
        assert got == want


def test_words_and_von_neumann():
    """raw_word = the last 32 raw bits since the enable (oldest in bit 31), strobed at every 32nd; vn_bit = the first
    bit of every unequal pair since the enable. Checked through two restarts (a restart begins a fresh word and pair)."""
    N = 3
    rings = Driven(N)
    dut = RingOscTrng(n_rings=N, ring=rings)
    n = 3000
    pat = random_pattern(n, N, 5)
    en = np.ones(n, dtype=int); en[:10] = 0; en[1300:1311] = 0
    o = run(dut, rings, pat, en, {"dec": 1, "mask": 7},
            record=("raw_stb", "raw_bit", "raw_word", "raw_word_stb", "vn_bit", "vn_stb", "settling"))
    restarts = [10, 1311]
    for a, b in ((restarts[0], 1300), (restarts[1], n)):
        raw = [int(o["raw_bit"][t]) for t in range(a, b) if o["raw_stb"][t]]
        words = [int(o["raw_word"][t]) for t in range(a, b + 3) if t < n and o["raw_word_stb"][t]]
        want_w = [int("".join(map(str, raw[i:i + 32])), 2) for i in range(0, len(raw) - 31, 32)]
        assert words[:len(want_w)] == want_w and len(words) >= len(want_w) - 1 and len(want_w) > 10
        vn = [int(o["vn_bit"][t]) for t in range(a, b + 3) if t < n and o["vn_stb"][t]]
        want_v = [raw[i] for i in range(0, len(raw) - 1, 2) if raw[i] != raw[i + 1]]
        assert vn[:len(want_v)] == want_v and len(want_v) > 50
    assert o["settling"][5] == 1 and o["settling"][100] == 0


@pytest.mark.parametrize("kind", ["stuck", "biased", "random"])
def test_health_tests_match_the_software_tests(kind):
    """rct_fail / apt_fail rise at the raw bit where sp80090b.health_tests first counts a failure (small cutoffs so
    the cases are short); `clear` drops both and restarts the tests."""
    N, RCT, W, APT = 2, 12, 64, 48
    rings = Driven(N)
    dut = RingOscTrng(n_rings=N, rct_cutoff=RCT, apt_window=W, apt_cutoff=APT, ring=rings)
    rng = np.random.default_rng({"stuck": 1, "biased": 2, "random": 3}[kind])
    n = 4000
    if kind == "stuck":
        x = rng.integers(0, 2, n); x[1500:1520] = x[1499]           # a 21+ clock stuck run inside random bits
    elif kind == "biased":
        x = (rng.random(n) < 0.85).astype(int)
    else:
        x = rng.integers(0, 2, n)
    pat = np.stack([x, np.zeros(n, dtype=int)], axis=1)            # ring 1 parked: the XOR is ring 0
    clear = np.zeros(n, dtype=int); clear[3000] = 1
    o = run(dut, rings, pat, None, {"dec": 0, "mask": 3, "clear": clear},
            record=("raw_stb", "raw_bit", "rct_fail", "apt_fail"))
    stb = np.flatnonzero(o["raw_stb"])
    raw = o["raw_bit"][stb].astype(np.uint8)
    before = stb < 3000
    sw = health_tests(raw[before], RCT, W, APT)
    for flag, key in (("rct_fail", "rct_first"), ("apt_fail", "apt_first")):
        rise = np.flatnonzero(o[flag][:3000])
        if sw[key] is None:
            assert len(rise) == 0, (flag, kind)
        else:                                                       # the flag rises the clock after that bit's strobe
            assert len(rise) and rise[0] == stb[sw[key]] + 1, (flag, kind, rise[:1], stb[sw[key]])
    assert o["rct_fail"][3001] == 0 and o["apt_fail"][3001] == 0
    if kind != "random":                                            # (random bits trip RCT 12 now and then: fine)
        assert o["rct_fail"][:3000].any() or o["apt_fail"][:3000].any()


def test_bias_meter():
    """ones_last: the ones among the last completed 65536-bit block."""
    N = 1
    rings = Driven(N)
    dut = RingOscTrng(n_rings=N, ring=rings)
    n = 65536 + 400
    x = (np.random.default_rng(9).random(n) < 0.3).astype(int)
    o = run(dut, rings, x[:, None], None, {"dec": 0, "mask": 1}, record=("raw_stb", "raw_bit", "ones_last"))
    stb = np.flatnonzero(o["raw_stb"])
    t = stb[65535]
    assert o["ones_last"][t] == 0 and o["ones_last"][t + 1] == int(o["raw_bit"][stb[:65536]].sum())


@pytest.mark.parametrize("period, fwin", [(4, 0), (6, 1)])
def test_frequency_counter(period, fwin):
    """Ring 1 driven as a square wave of `period` clocks: freq_count = rising edges / 32 over 2^(10 + fwin) clocks,
    valid only after the first full window following a change, dropped on a change of fsel."""
    N = 2
    rings = Driven(N)
    dut = RingOscTrng(n_rings=N, ring=rings)
    win = 1 << (10 + fwin)
    n = 4 * win + 100
    sq = ((np.arange(n) % period) < period // 2).astype(int)
    pat = np.stack([np.zeros(n, dtype=int), sq], axis=1)
    fsel = np.ones(n, dtype=int); fsel[n - 50:] = 0
    o = run(dut, rings, pat, None, {"mask": 3, "fen": 1, "fsel": fsel, "fwin": fwin},
            record=("freq_count", "freq_valid"))
    v = np.flatnonzero(o["freq_valid"])
    assert len(v) and v[0] > win                                    # not before a full window after the start
    expect = win / period / 32
    assert abs(int(o["freq_count"][n - 60]) - expect) <= 1, (o["freq_count"][n - 60], expect)
    assert o["freq_valid"][n - 1] == 0                              # fsel changed 50 clocks before the end


def test_model_ring_runs_and_passes_its_health_tests():
    """ring=None without a platform = model_ring(): the raw stream toggles and the default health tests stay quiet."""
    dut = RingOscTrng()
    out = {"bits": [], "rct": 0, "apt": 0}

    async def bench(ctx):
        ctx.set(dut.en, 1); ctx.set(dut.dec, 2); ctx.set(dut.mask, 0xFF)
        for _ in range(12000):
            await ctx.tick()
            if ctx.get(dut.raw_stb): out["bits"].append(ctx.get(dut.raw_bit))
        out["rct"], out["apt"] = ctx.get(dut.rct_fail), ctx.get(dut.apt_fail)

    sim = Simulator(dut); sim.add_clock(1e-8); sim.add_testbench(bench); sim.run()
    b = np.array(out["bits"])
    assert len(b) > 2900 and 0.3 < b.mean() < 0.7 and out["rct"] == 0 and out["apt"] == 0


def test_xilinx_ring_netlist():
    """xilinx_ring: per ring one LUT2 NAND + length - 1 LUT1 inverters (8 rings: 8 LUT2, 72 LUT1), all DONT_TOUCH,
    ring nets ALLOW_COMBINATORIAL_LOOPS; the synchroniser flops ASYNC_REG."""
    il = rtlil.convert(RingOscTrng(ring=xilinx_ring), name="trng")
    assert il.count("cell \\LUT2 ") == 8 and il.count("cell \\LUT1 ") == 72
    assert il.count('attribute \\ALLOW_COMBINATORIAL_LOOPS "true"') == 80
    assert il.count('attribute \\DONT_TOUCH "true"') == 160                  # 80 cells + 80 nets
    assert il.count('attribute \\ASYNC_REG "TRUE"') >= 4


def test_ring_choice_by_platform():
    """ring=None: model ring without a platform, xilinx_ring on a XilinxPlatform, an error elsewhere."""
    from amaranth.vendor import XilinxPlatform

    class Board(XilinxPlatform):
        device, package, speed = "xc7a35t", "csg324", "1"
        resources, connectors = [], []

    def cells(platform):
        f = Fragment.get(RingOscTrng(n_rings=2), platform)
        return [type(sub).__name__ + ":" + getattr(sub, "type", "") for sub, *_ in f.subfragments]
    assert not any("LUT" in c for c in cells(None))
    assert sum("LUT" in c for c in cells(Board())) == 2 + 6                      # rings of 3 and 5 stages
    with pytest.raises(NotImplementedError):
        Fragment.get(RingOscTrng(n_rings=1), object())
