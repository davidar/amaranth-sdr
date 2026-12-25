"""amaranth_crypto.aes: the FIPS-197 reference, and each AES-128 core in Amaranth's simulator against it (the
FIPS-197 Appendix C.1 example, then random keys and blocks back to back), with the latency each core states."""
import random

import pytest
from amaranth.sim import Simulator

from amaranth_crypto.aes import CORES, SBOX, aes128_encrypt

FIPS_KEY = bytes(range(16))
FIPS_PT = bytes.fromhex("00112233445566778899aabbccddeeff")
FIPS_CT = bytes.fromhex("69c4e0d86a7b0430d8cdb78070b4c55a")


def test_aes128_reference_fips197():
    """FIPS-197 Appendix C.1 (AES-128) and the S-box corners."""
    assert aes128_encrypt(FIPS_KEY, FIPS_PT) == FIPS_CT
    assert (SBOX[0x00], SBOX[0x01], SBOX[0x53], SBOX[0xFF]) == (0x63, 0x7C, 0xED, 0x16)


def _run_core(name, vectors):
    """Encrypt each (key, block) on core `name`; return [(dout bytes, clocks from start to done)]."""
    dut = CORES[name]()
    out = []

    async def tb(ctx):
        for key, block in vectors:
            assert ctx.get(dut.ready)
            ctx.set(dut.key, int.from_bytes(key, "little"))
            ctx.set(dut.din, int.from_bytes(block, "little"))
            ctx.set(dut.start, 1)
            await ctx.tick()
            # key and din may change once start has been seen
            ctx.set(dut.start, 0)
            ctx.set(dut.key, 0)
            ctx.set(dut.din, 0)
            n = 1
            while not ctx.get(dut.done):
                await ctx.tick()
                n += 1
                assert n < 200
            out.append((ctx.get(dut.dout).to_bytes(16, "little"), n))
            await ctx.tick()
            # dout is held until the next start
            assert ctx.get(dut.dout).to_bytes(16, "little") == out[-1][0]

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_testbench(tb)
    sim.run()
    return dut, out


@pytest.mark.parametrize("name", list(CORES))
def test_core_against_reference(name):
    rng = random.Random(name)
    vectors = [(FIPS_KEY, FIPS_PT)] + [(rng.randbytes(16), rng.randbytes(16)) for _ in range(12)]
    dut, out = _run_core(name, vectors)
    assert out[0][0] == FIPS_CT
    for (key, block), (got, clocks) in zip(vectors, out):
        assert got == aes128_encrypt(key, block), (key.hex(), block.hex())
        assert clocks == dut.LATENCY
