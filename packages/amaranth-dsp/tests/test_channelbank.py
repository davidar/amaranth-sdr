"""ChannelBank (Pfb + Fft + demux): bit-exact against channelbank_model, exact bin spacing and latency, and a tone
landing in its channel's bin with the right rotation sign at the documented gain."""
import numpy as np
import pytest

from amaranth import *
from amaranth.sim import Simulator

from amaranth_dsp.premix import Premix
from amaranth_dsp.pfb import design_prototype
from amaranth_dsp.channelbank import ChannelBank, channelbank_model, bins_for, KIND_M, SCALE_SHIFT

KINDS = ["zigbee", "ble"]


def run_bank(dut, i16, q16):
    """Feed one sample every second clock; collect (clock, bin, i, q) for every bin strobe."""
    mm = dut.m
    got = []
    sim = Simulator(dut); sim.add_clock(1 / 120e6)

    async def bench(ctx):
        for k in range(len(i16)):
            ctx.set(dut.i_in, int(i16[k])); ctx.set(dut.q_in, int(q16[k]))
            ctx.set(dut.stb_in, 1); await ctx.tick(); ctx.set(dut.stb_in, 0); await ctx.tick()

    async def watch(ctx):
        t = 0
        async for _, _, sel, stb, b, i, q in ctx.tick().sample(dut.sel, dut.stb, dut.bin, dut.i, dut.q):
            t += 1
            if sel:
                k = (sel & -sel).bit_length() - 1
                assert sel == 1 << k, "more than one bin strobe"
                assert stb and b == k
                got.append((t, k, i, q))
            else:
                assert not stb

    sim.add_testbench(bench); sim.add_testbench(watch, background=True); sim.run()
    return got


@pytest.mark.parametrize("kind", KINDS)
def test_bit_exact_against_the_model_with_exact_spacing(kind):
    rng = np.random.default_rng(1)
    dut = ChannelBank(kind)
    mm = dut.m
    n = 40 * mm
    i16 = rng.integers(-12000, 12000, n); q16 = rng.integers(-12000, 12000, n)
    got = run_bank(dut, i16, q16)
    want = channelbank_model(i16, q16, kind)
    assert len(got) >= 10 * mm
    # bins come out in order 0..m-1, one per clock, each bin exactly m clocks after its previous strobe
    last = {}
    for t, k, _, _ in got:
        if k in last:
            assert t - last[k] == mm
        last[k] = t
    assert [k for _, k, _, _ in got[:mm]] == list(range(mm))
    for idx, (t, k, i, q) in enumerate(got):
        f = idx // mm
        assert complex(i, q) == want[f, k], (kind, f, k)


@pytest.mark.parametrize("kind", KINDS)
def test_latency(kind):
    """Bin 0 of frame f leaves `latency` clocks after the input strobe of sample f*m/2."""
    dut = ChannelBank(kind)
    got = run_bank(dut, np.zeros(8 * dut.m, int), np.zeros(8 * dut.m, int))
    t0 = got[0][0]
    # input sample s is strobed at clock 2s + 1 (counting the watch's ticks from 1); frame 0 = sample 0
    assert t0 == 1 + dut.latency, (t0, dut.latency)


@pytest.mark.parametrize("kind, off, delta", [("zigbee", -14, 0.2), ("ble", -3, -0.1)])
def test_tone_lands_in_its_bin_with_the_right_sign(kind, off, delta):
    """Premix(-1) + ChannelBank: a tone delta MHz above a channel centre comes out on that channel's bin strobe
    (bins_for), rotating at +delta (a mirrored sign convention would put it in bin m - k rotating at -delta), at
    premix gain * m/2 >> shift, with every other bin far below."""
    class Front(Elaboratable):
        def __init__(self):
            self.premix, self.bank = Premix(-1), ChannelBank(kind)

        def elaborate(self, platform):
            m = Module()
            m.submodules.premix, m.submodules.bank = self.premix, self.bank
            m.d.comb += [self.bank.i_in.eq(self.premix.i), self.bank.q_in.eq(self.premix.q),
                         self.bank.stb_in.eq(self.premix.stb)]
            return m

    dut = Front()
    mm = dut.bank.m
    want = bins_for([off], kind)[0]
    gain = 2047 / 256 * (mm / 2) / (1 << SCALE_SHIFT[kind])
    n, amp = 4000, 300.0
    x = amp * np.exp(2j * np.pi * (off + delta) * np.arange(n) / 60 + 0.7j)
    got = {k: [] for k in range(mm)}
    sim = Simulator(dut); sim.add_clock(1 / 120e6)

    async def bench(ctx):
        for k in range(n):
            ctx.set(dut.premix.i_in, int(round(x[k].real))); ctx.set(dut.premix.q_in, int(round(x[k].imag)))
            ctx.set(dut.premix.stb_in, 1); await ctx.tick(); ctx.set(dut.premix.stb_in, 0); await ctx.tick()

    async def watch(ctx):
        async for _, _, sel, i, q in ctx.tick().sample(dut.bank.sel, dut.bank.i, dut.bank.q):
            for k in range(mm):
                if (sel >> k) & 1:
                    got[k].append(complex(i, q))

    sim.add_testbench(bench); sim.add_testbench(watch, background=True); sim.run()
    pw = {k: np.mean(np.abs(np.array(v[len(v) // 2:])) ** 2) for k, v in got.items()}
    assert max(pw, key=pw.get) == want
    assert all(pw[k] < pw[want] * 1e-6 for k in range(mm) if k != want)
    v = np.array(got[want][len(got[want]) // 2:])
    rot_mhz = np.angle(np.mean(v[1:] * np.conj(v[:-1]))) / (2 * np.pi) * (120 / mm)
    assert abs(rot_mhz - delta) < 1e-3
    level = np.sqrt(pw[want]) / (amp * gain)
    assert 0.95 < level <= 1.01


@pytest.mark.filterwarnings("ignore::amaranth.hdl.UnusedElaboratable")
def test_explicit_prototype_matches_kind():
    m, taps = design_prototype("zigbee")
    a = ChannelBank("zigbee")
    b = ChannelBank(m=m, taps=taps, shift=SCALE_SHIFT["zigbee"])
    assert (a.m, a.taps, a.shift, a.latency) == (b.m, b.taps, b.shift, b.latency)
    with pytest.raises(AssertionError):
        ChannelBank(m=m, taps=taps)                       # shift is required without a kind


def test_bins_for():
    # 802.15.4 channels 11-21 and BLE RF channels 0-28 with the LO at 2429 MHz: one bin each
    assert sorted(bins_for([2405 + 5 * (c - 11) - 2429 for c in range(11, 22)], "zigbee")) == \
        sorted(set(bins_for([2405 + 5 * (c - 11) - 2429 for c in range(11, 22)], "zigbee")))
    assert len(bins_for([2402 + 2 * n - 2429 for n in range(29)], "ble")) == 29
    with pytest.raises(AssertionError):
        bins_for([-14, -14 + 60], "zigbee")               # 60 MHz apart: the same bin
    assert KIND_M == {"zigbee": 12, "ble": 30}


def test_stb_max_fanout_is_an_attribute_only():
    """stb_max_fanout puts MAX_FANOUT on the Pfb output strobe's register (the FFT's clock enable) and changes nothing
    else: the default netlist carries no attribute, and with it the Verilog differs only by the attribute lines."""
    from amaranth.back import verilog
    plain = verilog.convert(ChannelBank("ble"), name="bank", emit_src=False)
    assert "max_fanout" not in plain
    tagged = verilog.convert(ChannelBank("ble", stb_max_fanout=256), name="bank", emit_src=False)
    extra = [ln for ln in tagged.splitlines() if ln not in set(plain.splitlines())]
    assert extra and all(ln.strip() == "(* max_fanout = 256 *)" for ln in extra)
    assert [ln for ln in tagged.splitlines() if "max_fanout" not in ln] == plain.splitlines()
