# Formal proofs over the amaranth-sdr blocks

SymbiYosys model checks of DSP, BLE and 802.15.4 blocks against their exact models. Each proof builds the block with
Amaranth, converts it to RTLIL, and checks it against a SystemVerilog property module in `props/` (`sby.py` writes
the `.sby` file). Needs `sby`, `yosys` (with `yosys-abc`) and `z3` on PATH (`HDL_BIN=dir` puts a tool prefix first);
The proofs against Cryptol specifications (`blerx_link`, `blerxbank_link*`, `premix`, `nco_table`, `halfband_*`,
`logenc_*`, `crc16_byte`) need `saw` ([SAW](https://github.com/GaloisInc/saw-script), whose release bundles
Cryptol); tests that need a missing tool are skipped, or fail if `FORMAL_REQUIRE_TOOLS` is set, as it is in CI.

```
python -m pytest -m formal formal -q      # the cheap proofs and one failing mutant per property file (60 tests, ~8 min; 10 without saw)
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
| logenc_w8/16/21/24 | `amaranth_dsp.logenc.log_encode` == `logEncode` of the Cryptol specification `packages/amaranth-dsp/spec/LogEncode.md` | combinational, all inputs | smtbmc z3 | 0.4 s each | PROVED |
| crc16_byte | `amaranth_ieee802154.rx.crc16_byte` (flattened XOR map) == `crcByte` of the Cryptol specification `packages/amaranth-ieee802154/spec/Fcs.md` | all states x all bytes | smtbmc z3 | 1.2 s | PROVED |
| premix | `Premix(-1)`: every output sample == `mix` of the Cryptol specification `packages/amaranth-dsp/spec/Premix.md` (table, both products, sums, floor to 16 bits), 3 clocks after its input | any samples, any strobe pattern | smtbmc yices | 0.4 s | PROVED |
| nco_table | `TunableDdc`'s oscillator (phase accumulator, quarter-wave table RAM, choice by quarter): the cosine and sine of every sample == `oscillator` of the Cryptol specification `packages/amaranth-dsp/spec/Nco.md` | any strobe pattern, any increment | smtbmc yices | 4 s | PROVED |
| blerx_link | `BleRx` after sync (front end cut): dewhitening, bytes, length, CRC-24, `abort` == the Cryptol specification `packages/amaranth-ble/spec/Link.md` (`tick`), whose invariant `valid` holds | any bits, any timing, any abort | smtbmc z3, k=4 | 0.7 s | PROVED |
| blerxbank_link | `BleRxBank` (the folded receiver, `guard=True`), its link stage for any bin: the per-bin state it writes back, and the bytes and ends (with CRC verdict) at its outputs, == the Cryptol specification `packages/amaranth-ble/spec/Link.md` (`tick`, invariant `valid`) stepped on that bin's visits, with the bank's sync commit as `start` and its guard as `abort`; sof (with the deciding sample's rssi) on the next visit, and the abort lane, exactly when they should be. Cut at clock 22; the link RAM's read data comes from a one-entry RAM model of the bin | any bits, any sync decisions, any interleaving of bins that brings a bin back >= 3 clocks later, any configuration | smtbmc z3, k=8 | 4 s | PROVED (2 clocks: FAIL) |
| blerxbank_link_noguard | same, `BleRxBank(guard=False)` | same | smtbmc z3, k=8 | 2.7 s | PROVED |
| blerxbank_sched | `BleRxBank`'s three per-bin memories (front state, correlator rows, link state), on its netlist with their read data free: reads and writes of every entry alternate, read first | any input; a bin comes back >= 3 clocks after its last strobe | abc pdr | 5 s | PROVED (2 clocks: FAIL) |
| binstate_entry | `amaranth_dsp.fold.BinState` as the bank instantiates it (LINK layout, 30 entries): every entry is a register with BinState's port timing, the model `blerxbank_link` uses | any use of the ports | abc pdr | 34 s | PROVED |
| blerx_budget27 | `BleRx` schedule: strobes >= 27 clocks apart never hit a running CORDIC, never restart the correlator, never overwrite the sample before the correlator's tag capture | any input | abc pdr | 2.8 s | PROVED (26 clocks: FAIL, the budget is exactly 27) |
| fft12_ctrl, fft30_ctrl | `Fft(N)` stb/sof pipeline == a delay-line model | any stb pattern, on-grid sof | abc pdr | 25 s / 15 min | PROVED |
| fft12_anysof43 / 44 | `Fft(12)`: sof_out right again R strobes after an off-grid sof_in | any sof | abc bmc3 | 1.6 s / 25 min | FAIL (43) / bounded 61 (44) |
| fft30_anysof102 / 103 | `Fft(30)` same | any sof | abc bmc3 | 9 s / 25 min | FAIL (102) / bounded 110 (103) |
| pfb12_ctrl, pfb30_ctrl | `Pfb` frame engine: output stb/sof == trigger model | strobes never adjacent | abc pdr | 0.6 / 2.5 s | PROVED |
| pfb12/30_ctrl_exact | same, plus "stb stays up" | strobe exactly every 2nd clock | abc pdr | 0.9 / 3.6 s | PROVED |
| halfband_b4 .. b24 | `interp.Halfband2(B)`: every output == the answer of the Cryptol specification `packages/amaranth-dsp/spec/Halfband.md` (the delayed input, or the exact weighted sum of eight samples, floored and clamped) | any samples, any request pattern | smtbmc boolector | 0.5-2.3 s | PROVED |

Mutants that must FAIL (`test_formal.py`): Pfb latency +1, Fft latency -1, the log code specification with two
mantissa bits, the FCS specification with another generator, the Halfband specification with one thing changed (a weight, the rounding, the clamp, the delay, the phase), the BLE specification with one thing
changed (CRC polynomial, whitening tap, length rule, bit order), the Premix specification with one thing changed
(two table entries, the conjugate, the scaling, the table wrap) or stepped at 59 instead of 1, the NCO specification with one thing
changed (a table entry, the backwards table index, a sign, a swap, the first angle), BleRx budget 26 clocks,
BleRxBank against the BLE specification mutants (CRC polynomial, whitening tap, length rule, bit order, abort ignored,
abort reporting an end; each at the claim it breaks), and BleRxBank with a bin coming back after 2 clocks, both for
the link stage and for the memory schedule.

## Specifications in Cryptol

Every proof of what a block computes takes its reference from a specification instead of stating it in the
property file:

| proof | specification | what is taken from it |
|---|---|---|
| blerx_link, blerxbank_link* | `packages/amaranth-ble/spec/Link.md` | the receiver's per-clock step `tick` and its invariant `valid` |
| crc16_byte | `packages/amaranth-ieee802154/spec/Fcs.md` | `crcByte` |
| halfband_b* | `packages/amaranth-dsp/spec/Halfband.md` | the per-clock step `tick`, and the two halves of `between`: `weighted` and `finish` |
| logenc_w* | `packages/amaranth-dsp/spec/LogEncode.md` | `logEncode` |
| nco_table | `packages/amaranth-dsp/spec/Nco.md` (table in `QuarterWave.cry`) | the per-clock step `tick` |
| premix | `packages/amaranth-dsp/spec/Premix.md` | the per-clock step `tick`, its invariant `inTable`, and the two halves of `mix`: `oscillator` and `rotate` |

Each specification is a literate [Cryptol](https://github.com/GaloisInc/cryptol) module: a document to read, which
also runs (`cryptol Link.md`) and states properties of its own that Cryptol proves or tests.
[CRYPTOL.md](CRYPTOL.md) is a short introduction to the language, as far as the specifications use it. The property file only
connects a reference circuit to the gateware, states that the outputs agree, and, for `blerx_link`, carries the
induction lemmas (which register of the gateware is which variable of the specification).

The reference circuit comes from `cryptol.py`: SAW exports the Cryptol function as Verilog (for a step function,
registers are added around it), and the result is then proved equal to the function for every input (and state)
by reading it back through SAW's separate Yosys import. So a proof does not rest on SAW's (experimental) Verilog
export, nor on the glue; it rests on SAW's import and export not being wrong in the same way, and, for a step
function, on the reference's registers starting at zero.

`test_formal.py` also checks each specification against the package's Python model (`amaranth_ble.model`'s
framing, which was checked on air; `crc16`; `log_encode_np`), runs the specifications' own properties, checks
mutants of each that must fail, and that the read-back check notices a tampered circuit. The `blerx_link` mutants
must also fail at the claim their change breaks (a wrong CRC polynomial at the CRC register, an ignored `abort` at
`searching`, and so on), so a free input the specification does not model cannot make them fail for the wrong
reason.

Two proofs, `premix` and `halfband_b*`, claim the output in two steps (a table lookup or a sum, then the arithmetic
on it), because no solver matched the gateware's multipliers against the specification's in one step. Two things
keep that honest. Cryptol proves that the specification's `tick` is exactly those two pieces composed
(`test_split_proofs_cover_the_whole_step`). And where the reference circuit is written in the gateware's shape
instead of being exported by SAW (`weighted_ref`: SAW turns w * (a + b) into w * a + w * b), it is proved equal to
the specification's function by the same read-back check, which refuses a circuit that differs
(`test_shaped_circuit_is_checked_against_the_spec`).

The remaining property files (`fft_ctrl`, `pfb_ctrl`, `blerx_budget`) state timing contracts, not what a block
computes, and stay in SystemVerilog.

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

## Specifications still to write

Blocks that compute something and have neither a specification nor a proof yet, in the order planned:

1. **BLE transmit and channel selection.** `Link.md` already defines `transmit`; `BleTx` is not proved against it,
   and channel selection #2 (`Csa2`) has no specification.
2. **802.15.4 framing.** Extend `Fcs.md` to the whole frame (preamble, SFD, PHR, PSDU), and prove the receiver's
   framing after sync and the control properties listed above (sof/eof pairing, length bound).
3. **Wi-Fi coding chain** (amaranth-wifi): scrambler, convolutional code, interleaver, DSSS spreading, with the
   Annex I vectors of 802.11 as tests in the specification. Nothing in amaranth-wifi is proved today.
4. **DSP blocks without a proof:** CORDIC, the CIC paths and bandpower (both under "Not proved" above), and
   `NcoMix`, which shares `Nco.md`'s oscillator.

Not planned as Cryptol specifications: bus and timing contracts (amaranth-fx3, amaranth-ad9361, the clock budgets,
MAC timing), which are SystemVerilog properties, and the float and statistical models, which stay in numpy.

amaranth-fx3 has its own formal checks (bus contract, CDC lint) under `packages/amaranth-fx3/tests/formal`.
