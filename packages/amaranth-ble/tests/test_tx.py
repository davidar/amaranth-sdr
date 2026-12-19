"""BleTx in the Amaranth simulator against the bit-exact model and the standard's framing."""
import numpy as np
import pytest

from amaranth_ble import model as M
from amaranth_ble.simutil import run_tx


@pytest.mark.parametrize("length,aa,ch,ci,gap", [
    (0, M.AA_ADV, 37, 0x555555, 0),
    (9, M.AA_ADV, 39, 0x555555, 300),       # slow producer: a byte every ~2.6 us
    (5, 0x50654E5D, 12, 0x6B3C1A, 0),       # data channel, preamble 0x55
])
def test_tx_bit_exact(length, aa, ch, ci, gap):
    rng = np.random.default_rng(length)
    pdu = M.make_pdu(rng, length)
    i, q, dt = run_tx(pdu, aa=aa, channel_index=ch, crc_init=ci, gap=gap)
    bits = M.frame_bits(pdu, aa, ch, ci)
    mi, mq = M.tx_model(bits)
    assert len(i) == 60 * len(bits)
    assert np.array_equal(i, mi) and np.array_equal(q, mq)
    assert set(dt.tolist()) == {2}                       # 60 MS/s: one sample every second clock


def test_tx_demodulates_to_frame_bits():
    """Independent of tx_model: the phase advance over each symbol gives back the air bits."""
    rng = np.random.default_rng(3)
    pdu = M.make_pdu(rng, 6)
    i, q, _ = run_tx(pdu)
    ph = np.unwrap(np.angle(i + 1j * q))
    sym = ph[59::60]
    bits = (np.diff(np.concatenate([[0.0], sym])) > 0).astype(int).tolist()
    assert bits == M.frame_bits(pdu)
    env = np.abs(i + 1j * q)
    assert env.min() > 2040 and env.max() < 2055


def test_tx_raw_mode_sends_bare_bytes_after_carrier_lead():
    """Raw mode: `lead` symbols of carrier at the channel centre, then the bytes LSB first, no framing."""
    from amaranth.sim import Simulator
    from amaranth_ble.tx import BleTx
    rng = np.random.default_rng(5)
    payload = bytes(int(v) for v in rng.integers(0, 256, 20))
    lead = 25
    dut = BleTx()
    sim = Simulator(dut); sim.add_clock(8e-9)
    out = []
    async def feed(ctx):
        ctx.set(dut.raw, 1); ctx.set(dut.lead, lead)
        for n, b in enumerate(payload):
            ctx.set(dut.data, b); ctx.set(dut.valid, 1); ctx.set(dut.last, int(n == len(payload) - 1))
            await ctx.tick().until(dut.ready)
            ctx.set(dut.valid, 0)
    async def watch(ctx):
        t = 0; seen = False
        async for _c, _r, stb, i, q, busy in ctx.tick().sample(dut.stb, dut.i, dut.q, dut.busy):
            t += 1
            if stb: out.append(complex(i, q))
            seen |= bool(busy)
            if (seen and not busy) or t > 200000: return
    sim.add_testbench(feed, background=True); sim.add_testbench(watch); sim.run()
    x = np.array(out)
    nsym = len(x) // 60
    assert nsym == lead + 8 * len(payload)
    ph = np.unwrap(np.angle(x))
    adv = np.diff(np.concatenate([[ph[0]], ph[59::60]]))            # phase advance per symbol
    assert np.all(np.abs(adv[:lead]) < 0.05)                          # carrier: no phase advance
    bits = (adv[lead:] > 0).astype(int).tolist()
    want = [(b >> k) & 1 for b in payload for k in range(8)]
    assert bits == want
    env = np.abs(x); assert env.min() > 2040 and env.max() < 2055
