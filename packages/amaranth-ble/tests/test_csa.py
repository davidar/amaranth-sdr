"""Channel selection: the Python references against the Bluetooth Core Specification's sample data and hand-computed
vectors, and the Csa2 gateware against the reference, with its clock count (quoted in docs/CSA_NOTES.md)."""
import random

from amaranth.sim import Simulator

from amaranth_ble.csa import Csa2, csa1, csa2, csa2_chan_id, csa2_prn_e, used_channels

# Core v5.x Vol 6 Part C 3 (channel selection algorithm #2 sample data): access address 0x8E89BED6
SPEC_ID = 0x305F
SPEC_ALL = (1 << 37) - 1                                                  # sample data 1: all 37 channels used
SPEC_NINE = sum(1 << c for c in (9, 10, 21, 22, 23, 33, 34, 35, 36))      # sample data 2: nine channels used


def test_csa2_reference_against_the_spec_sample_data():
    assert csa2_chan_id(0x8E89BED6) == SPEC_ID
    full = used_channels(int.from_bytes(bytes([0xFF, 0xFF, 0xFF, 0xFF, 0x1F]), "little"))
    assert full == list(range(37))
    assert [csa2_prn_e(k, SPEC_ID) for k in range(4)] == [56857, 1685, 38301, 27475]
    assert [csa2(k, SPEC_ID, full) for k in range(4)] == [25, 20, 6, 21]
    nine = used_channels(int.from_bytes(bytes([0x00, 0x06, 0xE0, 0x00, 0x1E]), "little"))
    assert nine == used_channels(SPEC_NINE) == [9, 10, 21, 22, 23, 33, 34, 35, 36]
    assert [csa2(k, SPEC_ID, nine) for k in (6, 7, 8)] == [23, 9, 34]


def test_csa1_reference_hand_vectors():
    full = list(range(37))
    # all used: (k + 1) * hop mod 37
    assert [csa1(k, 7, full) for k in range(6)] == [7, 14, 21, 28, 35, 5]
    # used = [1, 5, 9, 20, 30], hop 7: unmapped 7, 14, 21, 28, 35, 42%37=5, 49%37=12
    #   7 -> 7%5=2 -> 9; 14 -> 4 -> 30; 21 -> 1 -> 5; 28 -> 3 -> 20; 35 -> 0 -> 1; 5 used -> 5; 12 -> 2 -> 9
    used = [1, 5, 9, 20, 30]
    assert [csa1(k, 7, used) for k in range(7)] == [9, 30, 5, 20, 1, 5, 9]


def run(cases):
    dut = Csa2()
    sim = Simulator(dut)
    sim.add_clock(1 / 120e6)
    out = []

    async def bench(ctx):
        for counter, cid, chm in cases:
            ctx.set(dut.counter, counter); ctx.set(dut.chan_id, cid); ctx.set(dut.chm, chm); ctx.set(dut.start, 1)
            await ctx.tick()
            ctx.set(dut.start, 0)
            n = 1
            while not ctx.get(dut.done):
                await ctx.tick(); n += 1
            out.append((ctx.get(dut.channel), n))
            await ctx.tick()

    sim.add_testbench(bench)
    sim.run()
    return out


def test_csa2_matches_the_reference_and_its_clock_count():
    rng = random.Random(5)
    maps = [SPEC_ALL, SPEC_NINE] + [rng.getrandbits(37) | (1 << rng.randrange(37)) | (1 << rng.randrange(37))
                                    for _ in range(8)]
    cases = [(rng.getrandbits(16), csa2_chan_id(0x8E89BED6 if k % 3 == 0 else rng.getrandbits(32)), chm)
             for chm in maps for k in range(12)]
    cases += [(c, SPEC_ID, SPEC_ALL) for c in range(4)] + [(c, SPEC_ID, SPEC_NINE) for c in (6, 7, 8, 9)]
    got = run(cases)
    for (counter, cid, chm), (ch, n) in zip(cases, got):
        assert ch == csa2(counter, cid, used_channels(chm)), (counter, hex(cid), hex(chm))
    used = [n for (c, i, chm), (ch, n) in zip(cases, got) if (chm >> (csa2_prn_e(c, i) % 37)) & 1]
    remap = [n for (c, i, chm), (ch, n) in zip(cases, got) if not (chm >> (csa2_prn_e(c, i) % 37)) & 1]
    print(f"Csa2 clocks from start to done: unmapped channel used {set(used)}, remapped {min(remap)}..{max(remap)}")
    assert set(used) == {17} and max(remap) <= 56
    # the spec's sample data straight from the gateware
    assert [ch for ch, _ in got[-8:-4]] == [25, 20, 6, 21]
    assert [ch for ch, _ in got[-4:-1]] == [23, 9, 34]
