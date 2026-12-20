"""DsssTx (Amaranth, pysim) against the bit-exact model dsss_fixed.golden_tx, and the model decoded by both the
float reference receivers (dsss.py / airmac.DsssRx) and the fixed receiver model; spectrum mask."""
import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_wifi import dsss_fixed as D
from amaranth_wifi import dsss_eval as E
from amaranth_wifi import dsss
from amaranth_wifi import airmac as am
from amaranth_wifi import fixed as fx
from amaranth_wifi.dssstx import DsssTx, OUT_LAT, N0
from amaranth_wifi.model import fcs


def run_tx(arm, stream=b"", period=2, nco_inc=None, max_strobes=200000, start_at=None):
    dut = DsssTx(period)
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    out = {"o": [], "status": [], "first_stb": None, "start_clk": None, "first_out_clk": None}

    async def bench(ctx):
        if nco_inc is not None:
            ctx.set(dut.nco_en, 1); ctx.set(dut.nco_inc, nco_inc)
        clk = 0
        for k, v in arm.items():
            ctx.set(getattr(dut, k), v)
        ctx.set(dut.arm, 1)
        await ctx.tick(); clk += 1
        ctx.set(dut.arm, 0)
        bi = 0
        now = 0
        nst = 0
        while nst < max_strobes:
            stb = (clk % period) == 0
            ctx.set(dut.stb, int(stb)); ctx.set(dut.now, now)
            ctx.set(dut.byte_valid, int(bi < len(stream)))
            ctx.set(dut.byte_data, stream[bi] if bi < len(stream) else 0)
            if ctx.get(dut.byte_ready) and bi < len(stream):
                bi += 1
            if ctx.get(dut.started):
                out["start_clk"] = clk
            await ctx.tick(); clk += 1
            if stb:
                now = (now + 1) & 0xFFFFFF
                nst += 1
            if ctx.get(dut.o_stb) and ctx.get(dut.tx_active):
                if out["first_out_clk"] is None:
                    out["first_out_clk"] = clk
                out["o"].append((ctx.get(dut.o_i), ctx.get(dut.o_q)))
            if ctx.get(dut.status_stb):
                out["status"].append(ctx.get(dut.status))
                break
    sim.add_testbench(bench)
    sim.run()
    o = np.array(out["o"])
    return o, out


@pytest.mark.parametrize("rate,short", [(0, False), (1, False), (1, True)])
def test_tx_bit_exact_generic(rate, short):
    rng = np.random.default_rng(rate * 2 + short)
    body = bytes(rng.integers(0, 256, 20, dtype=np.uint8))
    psdu = body + fcs(body)
    o, info = run_tx({"rate": rate, "short": int(short), "length": len(psdu), "add_fcs": 1}, stream=body)
    gi, gq = D.tx_frame(psdu, rate, short)
    assert info["status"] == [0]
    assert len(o) == len(gi) and np.array_equal(o[:, 0], gi) and np.array_equal(o[:, 1], gq)


def test_tx_ack_fast_path_nco_and_decode():
    ra = bytes.fromhex("0a294dd8b458")
    inc = fx.inc_for(18e6)
    o, info = run_tx({"ack": 1, "ack_ra": int.from_bytes(ra, "little"), "ack_dur": 0}, nco_inc=inc)
    gi, gq = D.tx_frame(D.ack_psdu(ra, 0), 0, False, inc=inc)
    assert info["status"] == [0]
    assert np.array_equal(o[:, 0], gi) and np.array_equal(o[:, 1], gq)
    # latency: arm at clock 0; the start strobe comes at the first strobe after symbol 0 is made (clock 2 here);
    # its sample is on o_i/o_q OUT_LAT clocks later
    assert info["start_clk"] <= 4
    assert info["first_out_clk"] - info["start_clk"] == OUT_LAT
    # the float reference receiver decodes it (after mixing back to the channel centre)
    x = np.concatenate([np.zeros(3000), gi + 1j * gq, np.zeros(3000)])
    y = dsss.mix(x, 18e6)
    fr = dsss.DsssReceiver().run(y.astype(np.complex64))
    assert len(fr) == 1 and fr[0].fcs_ok and fr[0].psdu == D.ack_psdu(ra, 0)


def test_tx_model_decodes_in_references_and_fixed():
    rng = np.random.default_rng(9)
    for rate, short in ((0, False), (1, False), (1, True)):
        body = bytes(rng.integers(0, 256, 60, dtype=np.uint8))
        psdu = body + fcs(body)
        gi, gq = D.tx_frame(psdu, rate, short)
        x = np.concatenate([np.zeros(3000), gi + 1j * gq, np.zeros(3000)])
        fr = am.DsssRx().run(x.astype(np.complex64))
        assert any(f.fcs_ok and f.psdu == psdu and f.preamble == ("short" if short else "long")
                   and not f.dqpsk_conj for f in fr)
        rx = D.receive60(np.round(x.real).astype(int), np.round(x.imag).astype(int), 0)
        assert [f.psdu == psdu and f.fcs_ok for f in rx.frames] == [True]


def test_tx_mask():
    rng = np.random.default_rng(0)
    psdu = bytes(rng.integers(0, 256, 600, dtype=np.uint8))
    for rate in (0, 1):
        gi, gq = D.tx_frame(psdu, rate)
        m30, m50, f, db = D.mask_check(gi, gq)
        assert m30 > 20 and m50 > 10, (m30, m50)
    gi, gq = D.tx_frame(psdu, 1)
    rms = np.sqrt(np.mean(gi[200:-200].astype(float) ** 2))
    assert 480 < rms < 545
