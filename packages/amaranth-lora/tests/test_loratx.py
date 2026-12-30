# SPDX-License-Identifier: MIT
"""LoraTx against fixed.tx_samples(model.encode(...)): every output sample equal."""

import random

import numpy as np
import pytest
from amaranth.sim import Simulator

from amaranth_lora import fixed, model
from amaranth_lora.gateware.loratx import LoraTx


def run_tx(frames, sf_max=12, os_log=1, ready_every=1):
    """frames: list of dicts (payload, sf, cr, crc, ldro, implicit, li, li_reduced, preamble, sync_word,
    signed_sync). Returns [(i, q, n_sym)] per frame."""
    dut = LoraTx(sf_max=sf_max, os_log=os_log)
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    out = []

    async def bench(ctx):
        for f in frames:
            for a, b in enumerate(f["payload"]):
                ctx.set(dut.wr_addr, a); ctx.set(dut.wr_data, b); ctx.set(dut.wr_en, 1)
                await ctx.tick()
            ctx.set(dut.wr_en, 0)
            for k in ("sf", "cr", "crc", "ldro", "implicit", "li", "li_reduced", "preamble", "sync_word",
                      "signed_sync"):
                ctx.set(getattr(dut, k), int(f[k]))
            ctx.set(dut.length, len(f["payload"]))
            ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)
            si, sq = [], []
            t = 0
            while True:
                rdy = (t % ready_every) == 0
                ctx.set(dut.ready, rdy)
                if ctx.get(dut.valid) and rdy:
                    si.append(ctx.get(dut.i_out)); sq.append(ctx.get(dut.q_out))
                if not ctx.get(dut.busy):
                    break
                await ctx.tick()
                t += 1
            out.append((np.array(si), np.array(sq), ctx.get(dut.n_sym)))
            await ctx.tick()

    sim.add_testbench(bench)
    sim.run()
    return out


def frame(payload, sf=7, cr=1, crc=True, ldro=False, implicit=False, li=False, li_reduced=True, preamble=8,
          sync_word=0x12, signed_sync=False):
    return dict(payload=bytes(payload), sf=sf, cr=cr, crc=crc, ldro=ldro, implicit=implicit, li=li,
                li_reduced=li_reduced, preamble=preamble, sync_word=sync_word, signed_sync=signed_sync)


def check(f, res, os_log=1):
    ids = model.encode(f["payload"], f["sf"], f["cr"], f["crc"], f["ldro"], f["implicit"], f["li"],
                       "reduced" if f["li_reduced"] else "full")
    ri, rq = fixed.tx_samples(ids, f["sf"], os_log, f["preamble"], f["sync_word"], f["signed_sync"])
    i, q, n = res
    assert n == len(ids)
    assert len(i) == len(ri)
    assert np.array_equal(i, ri) and np.array_equal(q, rq)


def test_spec_example_and_handshake():
    f = frame(b"Hi", sf=7, cr=1)
    for r in (1, 3):
        res = run_tx([f], ready_every=r)
        check(f, res[0])
    assert model.encode(b"Hi", 7, 1) == [97, 9, 29, 1, 29, 109, 57, 5, 22, 99, 50, 51, 41, 1, 1, 64, 1, 16]


@pytest.mark.parametrize("seed", [1, 2])
def test_random_layouts_sf7_8(seed):
    rnd = random.Random(seed)
    frames = []
    for _ in range(6):
        cr = rnd.choice((1, 2, 3, 4))
        li = cr != 3 and rnd.random() < 0.5
        implicit = rnd.random() < 0.2
        frames.append(frame(bytes(rnd.randrange(256) for _ in range(rnd.choice((1, 2, 3, rnd.randrange(4, 30))))),
                            sf=rnd.choice((7, 8)), cr=cr, crc=rnd.random() < 0.8, ldro=rnd.random() < 0.3,
                            implicit=implicit, li=li, li_reduced=rnd.random() < 0.5, preamble=rnd.choice((0, 2, 8)),
                            sync_word=rnd.randrange(256), signed_sync=rnd.random() < 0.5))
    for f, r in zip(frames, run_tx(frames)):
        check(f, r)


@pytest.mark.slow
def test_sf12_long_interleaved_ldro():
    f = frame(bytes(range(40)), sf=12, cr=4, ldro=True, li=True, preamble=2, sync_word=0x2B, signed_sync=True)
    check(f, run_tx([f])[0])


def test_oversampling_four():
    f = frame(b"\x01\x02\x03", sf=7, cr=2, preamble=1)
    check(f, run_tx([f], os_log=2)[0], os_log=2)
