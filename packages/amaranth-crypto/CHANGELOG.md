# Changelog

## 0.1.0 (unreleased)

First release.

- `RingOscTrng`: ring-oscillator TRNG (N rings of odd lengths, two-flop synchronisers, XOR, decimation, restart
  discard), raw words, von Neumann output, SP 800-90B 4.4 repetition count and adaptive proportion tests (sticky,
  cutoffs as parameters), bias meter, per-ring mask and frequency counter. Ring builders `xilinx_ring` (LUT
  primitives) and `model_ring()` (simulation), chosen by platform when `ring=None`.
- `sp80090b`: health-test cutoffs for a claimed min-entropy, the health tests in software, MCV / Markov estimates,
  serial correlation, spectrum peak, restart sanity check, and input files for NIST's assessment tools.
- docs/TRNG_NOTES.md: design, parameter derivation, and a Kintex-7 measurement with NIST's SP800-90B tools.
- `aes`: three encrypt-only AES-128 cores with the key schedule on the fly (`AesCoreLut32` 51 clocks per block,
  `AesCoreLut128` and `AesCoreTbox128` 11), the `CORES` table, and the FIPS-197 reference `aes128_encrypt` with its
  `SBOX`. Moved here from amaranth-ble's `ccm` module unchanged (same names, ports, parameters and netlists).
