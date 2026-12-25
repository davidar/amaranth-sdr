# amaranth-crypto

A ring-oscillator **true random number generator** with NIST SP 800-90B continuous health tests, in
[Amaranth HDL](https://amaranth-lang.org/), and the SP 800-90B helpers used to measure it; and three encrypt-only
**AES-128 cores** with a FIPS-197 reference.

| Module | Block | What it does |
|---|---|---|
| `amaranth_crypto.trng` | `RingOscTrng` | N free-running rings of 3, 5, 7, ... stages, two-flop synchronisers, XOR, decimation, restart discard; raw bits, 32-bit raw words, von Neumann bits; repetition count + adaptive proportion tests (sticky flags), a bias meter and a per-ring frequency counter |
| | `xilinx_ring` | Ring builder from Xilinx LUT2 / LUT1 primitives (7-series and later), DONT_TOUCH, ALLOW_COMBINATORIAL_LOOPS |
| | `model_ring()` | Ring builder for simulation: clocked toggles with pseudo-random half periods (no entropy) |
| `amaranth_crypto.sp80090b` | `rct_cutoff`, `apt_cutoff`, `health_tests` | Health-test cutoffs for a claimed min-entropy, and the tests in software exactly as the gateware runs them |
| | `mcv_entropy`, `markov_entropy`, `serial_corr`, `spectrum_peak`, `restart_test` | Quick estimates and checks on a dump (SP 800-90B 6.3.1, 6.3.3, 3.1.4.3) |
| | `write_symbols`, `write_restart_matrix` | Input files for NIST's SP800-90B_EntropyAssessment tools (`ea_non_iid`, `ea_iid`, `ea_restart`) |
| `amaranth_crypto.aes` | `AesCoreLut32`, `AesCoreLut128`, `AesCoreTbox128` | Encrypt-only AES-128, key schedule on the fly (no key memory): column-serial with 4 S-boxes in LUTs (51 clocks per block), one round per clock with 20 S-boxes in LUTs (11), or one round per clock with T-tables in block RAM (11); `CORES` maps "lut32" / "lut128" / "tbox128" to them |
| | `aes128_encrypt`, `SBOX` | FIPS-197 AES-128 reference in Python, and the S-box the gateware ROMs are built from |

The rings are the only platform-specific part: `RingOscTrng(ring=...)` takes any function that builds one ring
(`ring(m, index, length, enable) -> output`), and `ring=None` picks `model_ring()` without a platform and
`xilinx_ring` on a `XilinxPlatform`. Everything downstream of the rings is plain synchronous logic in one `sync`
domain (which must have a reset), plus a five-flop ripple divider clocked by the selected ring for the frequency
counter.

**Other FPGA families need a ring builder of their own; this package ships only the Xilinx one.** On a non-Xilinx
platform `ring=None` raises `NotImplementedError`. A ring builder for another family has to keep the synthesis tool
from optimising the loop away and stop its timing tools rejecting the combinational loop (Xilinx: primitive LUT
instances, DONT_TOUCH, ALLOW_COMBINATORIAL_LOOPS); how is vendor-specific, and the entropy of such a build has to be
measured from scratch. The Xilinx builder needs no placement constraints. Two vendor details apply to every build:
the synchroniser flops carry the Xilinx attribute ASYNC_REG, which other tools ignore (give them your vendor's
equivalent), and the frequency counter's ripple divider is clocked by a ring, so mark the path into the first flop
of its synchroniser (`f1`) as a false path (Vivado: `set_false_path -to [get_pins -hierarchical -filter
{NAME =~ *trng/f1_reg/D}]`).

Status: the logic ran on a Kintex-7 (XC7K325T, 120 MHz, 8 rings) as the equivalent Verilog it was ported from, and
was assessed with NIST's tools there: about **0.88 to 0.91 bit of min-entropy per raw bit** on the non-IID track at
decimation 6 or 8, restart sanity check passed ([docs/TRNG_NOTES.md](docs/TRNG_NOTES.md) section 3, with the
setting-by-setting tables and what the measurement does not cover). The Amaranth port matches that Verilog bit for
bit in co-simulation; the port itself has not been built for hardware yet. Version 0.1.0; install it from this
repository (below).

**This is an entropy source, not a complete RNG.** The von Neumann output removes bias but not correlation; for
keys, feed the raw or von Neumann bits into a conditioner / DRBG (SP 800-90A/C) and assess your own build: entropy
depends on placement, routing, temperature, voltage and the part.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-crypto
pip install -e ".[test]"               # amaranth (with Yosys), numpy, pytest
python -m pytest -q
```

```python
from amaranth import Module
from amaranth_crypto import RingOscTrng, xilinx_ring

m = Module()
m.submodules.trng = trng = RingOscTrng(ring=xilinx_ring)    # or ring=None and build for a XilinxPlatform
m.d.comb += [trng.en.eq(1), trng.dec.eq(6), trng.settle.eq(128), trng.mask.eq(0xFF)]
# trng.vn_bit / trng.vn_stb: debiased bits; trng.raw_word / raw_word_stb: measurement dump;
# trng.rct_fail / trng.apt_fail: sticky health flags (pulse trng.clear to restart the tests)
```

## Interface

`RingOscTrng(n_rings=8, rct_cutoff=61, apt_window=1024, apt_cutoff=810, ring=None)`, an
`amaranth.lib.wiring.Component`:

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `en` | in | 1 | rings on and the data path running; low parks every ring in one fixed state (restart) |
| `dec` | in | 4 | log2 raw-bit decimation: one raw bit per 2^dec clocks |
| `settle` | in | 12 | sample instants discarded after each enable |
| `clear` | in | 1 | pulse: clear `rct_fail` / `apt_fail` and restart both tests |
| `mask` | in | n_rings | per-ring enable (all ones in normal use; one ring alone for measurement) |
| `fsel`, `fen`, `fwin` | in | 3, 1, 4 | frequency counter: ring, on, window 2^(10 + fwin) clocks |
| `raw_bit`, `raw_stb` | out | 1, 1 | the raw bit (XOR of the synchronised rings) at each sample instant |
| `raw_word`, `raw_word_stb` | out | 32, 1 | the last 32 raw bits, oldest in bit 31, at every 32nd |
| `vn_bit`, `vn_stb` | out | 1, 1 | von Neumann bits |
| `rct_fail`, `apt_fail` | out | 1, 1 | SP 800-90B 4.4.1 / 4.4.2 failures on the raw bits, sticky |
| `ones_last` | out | 16 | ones in the last completed block of 65536 raw bits (saturates at 65535) |
| `settling` | out | 1 | disabled, or still discarding after an enable |
| `freq_count`, `freq_valid` | out | 24, 1 | rising edges of ring/32 in the last window: f_ring = count x 32 x f_clk / 2^(10 + fwin) |

Timing after a restart, with E the first clock edge at which `en` is seen high: sample instant n (n = 1, 2, ...) is
the ring state captured at edge E + n x 2^dec - 1; instants 1 to `settle` are dropped; `raw_stb` for instant n is set
at edge E + n x 2^dec + 1. The default cutoffs assume 0.5 bit of min-entropy per raw bit at a false-alarm rate of
2^-30 per test; `sp80090b.rct_cutoff(h)` / `apt_cutoff(h)` give them for another claim (docs section 2).

Resources (8 rings, Vivado, Kintex-7, as the Verilog original): 80 LUTs in the rings plus a few hundred LUTs and
flops of logic; the whole SoC grew by about 300 LUTs when it was added.

Vivado notes: check_timing lists the 8 combinational loops (broken by the timer) and the ripple divider's flops as
no_clock, and the DRC reports LUTLP-2 "Combinatorial Loop Allowed" warnings; the divider-to-`sync` crossing wants a
false path (docs section 1).

## AES-128

`amaranth_crypto.aes` has three encrypt-only AES-128 cores with one interface (`AesCoreBase`), all in one `sync`
domain. Each computes the key schedule as it goes, so the key register is the only key state and there is no
expanded-key memory. No decryption core: CTR, CCM and the Bluetooth SMP functions need none.
[amaranth-ble](../amaranth-ble)'s link-layer AES-CCM peripheral (`AesCcm`) is built on them.

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `key` | in | 128 | AES-128 key, FIPS-197 byte b in bits [8b+7:8b]; sampled at `start` |
| `din` | in | 128 | plaintext block, same byte order; sampled at `start` (both may change afterwards) |
| `start` | in | 1 | one clock: begin a block (ignored unless `ready`) |
| `ready` | out | 1 | idle |
| `done` | out | 1 | one clock, `LATENCY` clocks after `start` |
| `dout` | out | 128 | ciphertext, valid at `done` and held until the next `start` |

| Core | How | Clocks per block (`LATENCY`) | Yosys xc7 estimate |
|---|---|---|---|
| `AesCoreLut32` | 4 S-boxes in LUTs, used for the round's key word (clock 0) and then one state column per clock (clocks 1-4) | 51 | 771 LUT, 400 FF |
| `AesCoreLut128` | 16 + 4 S-boxes in LUTs, one round per clock | 11 | 1,331 LUT, 269 FF |
| `AesCoreTbox128` | T-tables Te0..3 in 8 RAMB36 (two read ports each), 4 key S-boxes in LUTs, one round per clock | 11 | 842 LUT, 269 FF, 8 RAMB36 |

The numbers are Yosys 0.72 `synth_xilinx -family xc7 -flatten` estimates, not vendor reports. Yosys builds the
T-tables from about 5,000 LUTs unless they are forced into block RAM with `setattr -set rom_style "block"`. The
cores have so far run only in simulation, and inside amaranth-ble's `AesCcm` in a simulated soft-CPU system.

```python
from amaranth_crypto.aes import AesCoreLut32, aes128_encrypt

core = AesCoreLut32()        # drive key / din / start; read dout when done
assert aes128_encrypt(bytes(range(16)), bytes.fromhex("00112233445566778899aabbccddeeff")).hex() == \
    "69c4e0d86a7b0430d8cdb78070b4c55a"
```

## Tests

`python -m pytest -q`: 23 tests, about 20 s. `tests/test_aes.py` checks the reference against FIPS-197
Appendix C.1 and each core in simulation against the reference (that example, then random keys and blocks back to
back) with its stated latency. `tests/test_trng.py` replaces the rings with testbench-driven
signals and checks the restart timing, raw words, von Neumann pairs, both health tests against
`sp80090b.health_tests` at the exact bit, the bias meter and the frequency counter, then the model ring, the Xilinx
netlist and the platform choice; `tests/test_sp80090b.py` checks the cutoffs against the binomial and the
estimators on sources of known entropy.

## Docs

- [docs/TRNG_NOTES.md](docs/TRNG_NOTES.md): design, health-test parameter derivation (with a table for other
  entropy claims), and the Kintex-7 measurement (ring frequencies, single rings, own estimators, NIST assessment).

## Licence

MIT (see LICENSE).
