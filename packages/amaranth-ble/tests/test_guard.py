"""GuardedBleRx: BleRx behind the header rules (guard.py), one channel at a time."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_ble import model as M
from amaranth_ble.guard import GuardedBleRx, adv_len_ok, aux_type_ok, AUX_TYPES, ADV_LEN


def run(i, q, aa=M.AA_ADV, ch=37, ci=0x555555, adv=1, max_len=251, aux_only=True):
    dut = GuardedBleRx(aux_only=aux_only)
    sim = Simulator(dut); sim.add_clock(1 / 120e6)
    frames = []

    async def drive(ctx):
        ctx.set(dut.access_address, aa); ctx.set(dut.channel_index, ch); ctx.set(dut.crc_init, ci)
        ctx.set(dut.adv, adv); ctx.set(dut.max_len, max_len)
        for a, b in zip(i, q):
            ctx.set(dut.i_in, int(a)); ctx.set(dut.q_in, int(b)); ctx.set(dut.stb_in, 1)
            await ctx.tick(); ctx.set(dut.stb_in, 0); await ctx.tick().repeat(29)
        await ctx.tick().repeat(60)

    async def watch(ctx):
        cur = None
        async for v in ctx.tick().sample(dut.sof, dut.stb, dut.data, dut.eof, dut.crc_ok, dut.aborted, dut.aborted_type):
            sof, stb, data, eof, ok, ab, abt = v[2:]
            if sof: cur = bytearray()
            if stb and cur is not None: cur.append(data)
            if eof and cur is not None:
                frames.append((bytes(cur), ok, ab, abt)); cur = None

    sim.add_testbench(drive); sim.add_testbench(watch, background=True); sim.run()
    return frames


def burst(rng, pdu, aa=M.AA_ADV, ch=37, ci=0x555555):
    return M.channel(M.gfsk(M.frame_bits(pdu, aa, ch, ci), 60), rng, ebn0_db=25, cfo_hz=20e3, level_dbfs=-12,
                     lead=40, tail=30)


def test_rules_as_tables():
    assert adv_len_ok(0, 6) and adv_len_ok(0, 37) and not adv_len_ok(0, 38) and not adv_len_ok(0, 5)
    assert adv_len_ok(5, 34) and not adv_len_ok(5, 33) and adv_len_ok(7, 64) and not adv_len_ok(7, 65)
    assert not any(adv_len_ok(t, n) for t in range(8, 16) for n in range(256))
    assert [t for t in range(16) if aux_type_ok(t)] == list(AUX_TYPES) and set(ADV_LEN) == set(range(8))


def test_advertising_length_rule():
    rng = np.random.default_rng(1)
    good = M.make_pdu(rng, 12, 0x03)                       # SCAN_REQ, 12
    bad = M.make_pdu(rng, 13, 0x03)
    assert run(*burst(rng, good)) == [(good, 1, 0, 0)]
    assert run(*burst(rng, bad)) == [(bad[:2], 0, 1, 0)]   # cut after the length byte


@pytest.mark.parametrize("hdr,cut", [(0x00, True), (0x07, False), (0x09, True), (0x03, False)])
def test_type_rule_on_a_data_channel_on_the_advertising_aa(hdr, cut):
    rng = np.random.default_rng(2 + hdr)
    pdu = M.make_pdu(rng, 10, hdr)
    got = run(*burst(rng, pdu, ch=5), ch=5, adv=0)
    assert got == ([(pdu[:1], 0, 1, 1)] if cut else [(pdu, 1, 0, 0)])


def test_connection_aa_has_only_the_length_rule():
    rng = np.random.default_rng(3)
    aa, ci = 0x50654E5D, 0x6B3C1A
    ok_pdu = M.make_pdu(rng, 10, 0x00)                     # type 0 is legal on a connection
    long_pdu = M.make_pdu(rng, 31, 0x02)
    assert run(*burst(rng, ok_pdu, aa, 5, ci), aa=aa, ch=5, ci=ci, adv=0, max_len=30) == [(ok_pdu, 1, 0, 0)]
    assert run(*burst(rng, long_pdu, aa, 5, ci), aa=aa, ch=5, ci=ci, adv=0, max_len=30) == [(long_pdu[:2], 0, 1, 0)]
