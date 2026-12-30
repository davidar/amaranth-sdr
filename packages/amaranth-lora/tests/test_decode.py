# SPDX-License-Identifier: MIT
"""LoraDecode against model.decode: valid frames of every layout, corrupted frames, random ids."""

import random

import pytest
from amaranth import Module
from amaranth.lib import memory
from amaranth.sim import Simulator

from amaranth_lora import model
from amaranth_lora.gateware.decode import LoraDecode

SPEC_61 = [97, 9, 29, 1, 29, 109, 57, 5, 22, 99, 50, 51, 41, 1, 1, 64, 1, 16]
SPEC_62 = [157, 69, 33, 253, 73, 33, 13, 1, 41, 197, 225, 217, 189, 69, 133, 65, 1, 1, 125, 1, 29, 13, 1, 253]
SPEC_63 = [1309, 373, 193, 1853, 433, 193, 133, 1, 962, 270]


def run_cases(cases, sf_max=12):
    """cases: list of (ids, sf, ldro, implicit, li_reduced). One simulation per case list (RAM reloaded by the
    testbench through a write port). Returns per case dict(hdr=..., bytes, crc_ok, ...)."""
    dec = LoraDecode(sf_max=sf_max)
    top = Module()
    top.submodules.dec = dec
    top.submodules.mem = mem = memory.Memory(shape=sf_max, depth=1024, init=[])
    wp = mem.write_port()
    rp = mem.read_port(domain="sync")
    top.d.comb += [rp.addr.eq(dec.sym_addr), dec.sym_data.eq(rp.data)]
    sim = Simulator(top)
    sim.add_clock(1e-8)
    results = []

    async def bench(ctx):
        for ids, sf, ldro, implicit, li_red in cases:
            for a, k in enumerate(ids):
                ctx.set(wp.addr, a); ctx.set(wp.data, k); ctx.set(wp.en, 1)
                await ctx.tick()
            ctx.set(wp.en, 0)
            ctx.set(dec.sf, sf); ctx.set(dec.ldro, ldro); ctx.set(dec.li_reduced, li_red)
            ctx.set(dec.implicit, implicit is not None)
            if implicit is not None:
                ctx.set(dec.impl_len, implicit[0]); ctx.set(dec.impl_cr, implicit[1]); ctx.set(dec.impl_crc, implicit[2])
            ctx.set(dec.hdr_start, 1)
            await ctx.tick()
            ctx.set(dec.hdr_start, 0)
            while not ctx.get(dec.hdr_done):
                await ctx.tick()
            res = dict(valid=ctx.get(dec.hdr_valid), length=ctx.get(dec.hdr_len), cr_field=ctx.get(dec.hdr_cr_field),
                       crc=ctx.get(dec.hdr_crc), n_sym=ctx.get(dec.n_sym), herr=ctx.get(dec.hdr_errors))
            if res["valid"] and res["n_sym"] <= len(ids):
                await ctx.tick()
                ctx.set(dec.full_start, 1)
                await ctx.tick()
                ctx.set(dec.full_start, 0)
                data, sof = bytearray(), []
                while True:
                    if ctx.get(dec.stb):
                        data.append(ctx.get(dec.data))
                        sof.append(ctx.get(dec.sof))
                    if ctx.get(dec.eof):
                        res.update(bytes=bytes(data), crc_ok=ctx.get(dec.crc_ok), has_crc=ctx.get(dec.has_crc),
                                   cwe=ctx.get(dec.cw_errors), sof=sof)
                        break
                    await ctx.tick()
            results.append(res)
            await ctx.tick()

    sim.add_testbench(bench)
    sim.run()
    return results


def check(case, res):
    ids, sf, ldro, implicit, li_red = case
    ref = model.decode(ids, sf, ldro, implicit, "reduced" if li_red else "full")
    if implicit is None:
        h = ref.header
        assert res["valid"] == h.valid
        if not h.valid:
            assert ref.reason == "header"
            return
        assert (res["length"], res["cr_field"], res["crc"]) == (h.length, h.cr_field, h.crc)
    assert res["herr"] == ref.header_errors
    if ref.reason == "short":
        assert res["n_sym"] > len(ids)
        return
    assert res["n_sym"] == ref.n_symbols
    assert res["bytes"] == ref.payload
    assert res["has_crc"] == (ref.crc_ok is not None)
    assert res["crc_ok"] == (ref.ok if ref.crc_ok is not None else 1)
    assert res["cwe"] == ref.codeword_errors
    if res["bytes"]:
        assert res["sof"][0] == 1 and not any(res["sof"][1:])


def test_spec_worked_examples():
    cases = [(SPEC_61, 7, False, None, 1), (SPEC_62, 8, True, None, 1), (SPEC_63, 11, False, None, 1)]
    res = run_cases(cases)
    for c, r in zip(cases, res):
        check(c, r)
        assert r["bytes"] == b"Hi" and r["crc_ok"]


def _random_cases(seed, count):
    rnd = random.Random(seed)
    cases = []
    for _ in range(count):
        sf = rnd.randrange(7, 13)
        cr = rnd.choice((1, 2, 3, 4))
        li = cr != 3 and rnd.random() < 0.4
        ldro = rnd.random() < 0.3
        li_red = rnd.random() < 0.5
        crc = rnd.random() < 0.8
        implicit = None
        n = rnd.choice((1, 2, 3, rnd.randrange(1, 60)))
        if not li and rnd.random() < 0.15:
            implicit = (n, cr, crc)
        p = bytes(rnd.randrange(256) for _ in range(n))
        ids = model.encode(p, sf, cr, crc, ldro, implicit is not None, li, "reduced" if li_red else "full")
        kind = rnd.random()
        N = 1 << sf
        if kind < 0.25:           # a few symbol errors anywhere
            for _ in range(rnd.randrange(1, 4)):
                ids[rnd.randrange(len(ids))] = rnd.randrange(N)
        elif kind < 0.35:         # garbage
            ids = [rnd.randrange(N) for _ in range(len(ids))]
        elif kind < 0.4:          # truncated (short frame)
            ids = ids[:max(8, len(ids) - 3)]
        cases.append((ids, sf, ldro, implicit, li_red))
    return cases


@pytest.mark.parametrize("seed", [1, 2, 3])
def test_random_frames(seed):
    cases = _random_cases(seed, 25)
    for c, r in zip(cases, run_cases(cases)):
        check(c, r)


def test_long_frames():
    rnd = random.Random(9)
    cases = []
    for sf, cr, li, ldro in ((7, 4, False, False), (7, 4, True, True), (12, 1, True, False), (9, 3, False, True)):
        p = bytes(rnd.randrange(256) for _ in range(255))
        cases.append((model.encode(p, sf, cr, True, ldro, False, li, "reduced"), sf, ldro, None, 1))
    for c, r in zip(cases, run_cases(cases)):
        check(c, r)
        assert r["crc_ok"] and len(r["bytes"]) == 255
