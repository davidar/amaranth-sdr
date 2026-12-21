# Formal proofs over the amaranth-sdr blocks

SymbiYosys model checks of DSP, BLE and 802.15.4 blocks against their exact models. Each proof builds the block with
Amaranth, converts it to RTLIL, and checks it against a SystemVerilog property module in `props/` (`sby.py` writes
the `.sby` file). Needs `sby`, `yosys` (with `yosys-abc`) and `z3` on PATH (`HDL_BIN=dir` puts a tool prefix first);
`nco_table_prove` also needs `bitwuzla`.

```
python -m pytest -m formal formal -q      # the cheap proofs and one failing mutant per property file (22 tests, ~80 s)
python -m formal.proofs                   # list every proof
python -m formal.proofs NAME [NAME ...]   # run some (or 'all', 'cheap'); one JSON line each
```

Run from the repository root with the packages installed. `FORMAL_WORK=dir` keeps the sby work directories (default:
the temp directory). The formal tests are skipped unless selected with `-m formal`, and when the tools are missing.

**PROVED** means unbounded (PDR or k-induction). **bounded k** means BMC to depth k with no counterexample. **FAIL**
is a counterexample, expected where marked. Times are wall clock on a 16-core desktop, often with other proofs
running beside them.

| proof | block and claim | conditions | engine | time | result |
|---|---|---|---|---|---|
| logenc_w8/16/21/24 | `amaranth_dsp.logenc.log_encode` == the model's integer rule | combinational, all inputs | smtbmc z3 | 0.4 s each | PROVED |
| crc16_byte | `amaranth_ieee802154.rx.crc16_byte` (flattened XOR map) == bit-serial CRC-16 0x8408 | all states x all bytes | smtbmc z3 | 1.2 s | PROVED |
| premix_osc | `Premix(-1)`: oscillator index and input pairing == `premix_model` | any strobe pattern | abc pdr | 11 s | PROVED |
| nco_table | `TunableDdc` NCO: accumulator, quarter-table RAM, quadrant fold == `nco_mix` | any strobe, any increment | abc bmc3 | 34 s | bounded 12 |
| nco_table_prove | same, unbounded | | smtbmc bitwuzla (k-induction, depth 12) | 63 s | PROVED |
| blerx_bits | `BleRx` after sync (front end cut): dewhitening, bytes, length, CRC-24 == a golden from the spec | any bits, any timing | smtbmc z3, k=4 | 1.1 s | PROVED |
| blerx_budget27 | `BleRx` schedule: strobes >= 27 clocks apart never hit a running CORDIC, never restart the correlator, never overwrite the sample before the correlator's tag capture | any input | abc pdr | 2.8 s | PROVED (26 clocks: FAIL, the budget is exactly 27) |
| fft12_ctrl, fft30_ctrl | `Fft(N)` stb/sof pipeline == a delay-line model | any stb pattern, on-grid sof | abc pdr | 25 s / 15 min | PROVED |
| fft12_anysof43 / 44 | `Fft(12)`: sof_out right again R strobes after an off-grid sof_in | any sof | abc bmc3 | 1.6 s / 25 min | FAIL (43) / bounded 61 (44) |
| fft30_anysof102 / 103 | `Fft(30)` same | any sof | abc bmc3 | 9 s / 25 min | FAIL (102) / bounded 110 (103) |
| pfb12_ctrl, pfb30_ctrl | `Pfb` frame engine: output stb/sof == trigger model | strobes never adjacent | abc pdr | 0.6 / 2.5 s | PROVED |
| pfb12/30_ctrl_exact | same, plus "stb stays up" | strobe exactly every 2nd clock | abc pdr | 0.9 / 3.6 s | PROVED |
| halfband_b4 .. b24 | `interp.Halfband2(B)`: output == floor/clamp of the exact 48-bit tap sum (error in [0, 1) LSB); passthrough phase exact | any strobe pattern, all inputs | abc pdr | 1.4-4 s | PROVED |

Mutants that must FAIL (`test_formal.py`): Pfb latency +1, Fft latency -1, one log_encode output altered, CRC-16
polynomial 0x8409, halfband tap T2+1, BleRx CRC-24 polynomial bit 0 flipped, Premix step 59 instead of 1, one NCO
table entry +1, BleRx budget 26 clocks.

## Not proved

- **FFT data path.** Monolithic `Fft(12)` (width 4) against a golden model hits the solver wall near BMC step 50
  (latency 46, so a full frame needs about 58). Per stage block, PDR does not converge (the reorder buffers need a
  relational invariant) and z3 k-induction fails at k = 30. The stages stay tested by simulation, bit-exact against
  `fft_golden`.
- **Pfb data path** against `pfb_model`: same structure, not attempted; bounded checking at reduced width is the
  realistic target.
- **Detection performance** of the 802.15.4 and BLE front ends (sync detection, carrier tolerance, BER) is
  statistics, not theorems. Proved instead: the BLE bit layer after sync and the BLE clock budget; for 802.15.4,
  only the CRC byte map so far. Its control properties (sof/eof pairing, length bound) are the next item.
- **CIC paths** (Ddc, CicInterp, the TunableDdc CIC + FIR): exact integer arithmetic, so a bounded equivalence is
  possible, but the tests compare against float models; an integer reference has to be written first.
- **bandpower**: has an exact integer model in its tests; a good PDR candidate, not done.

amaranth-fx3 has its own formal checks (bus contract, CDC lint) under `packages/amaranth-fx3/tests/formal`.
