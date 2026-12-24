# amaranth_ieee802154: 802.15.4 O-QPSK PHY

The receiver and modulator were designed and verified in simulation first. Since then they have been compiled
with Quartus (Cyclone V) and Vivado (Kintex-7) and run on an AD9361-based board, where the receiver decoded live
Thread traffic and data frames from the modulator were acknowledged by commercial Thread devices. These notes are
the design record; the limitations at the end still apply.

## Files
- `model.py` — numpy golden model: constants, frame building, waveform generator (analytic half-sine
  O-QPSK at any rate, with timing offset, ±ppm clock error, CFO, phase, noise, a DDC-like 19-tap remez
  channel filter, int16 quantisation), `tx_golden` (bit-exact modulator output) and `rx_model`
  (bit-exact receiver: same integers, same state machine, same sample indices as the gateware).
- `rx.py` — `ZigbeeRx`. `tx.py` — `ZigbeeTx`. `simutil.py` — simulator drivers.
- `sweep.py` — sensitivity sweep on the model: `python -m amaranth_ieee802154.sweep 300`.
- `tests/test_constants.py`, `test_model.py`, `test_rx.py`, `test_tx.py` (+ `test_mac.py` for the MAC).

## Receiver structure (non-coherent, no CFO estimate, one multiplier)
1. `b[n] = sign Im(x[n]·conj(x[n−5]))`: the MSK frequency sign over one chip. Amplitude-independent;
   ±200 kHz only rotates the 90° phase step by ±36°. One 16×16 multiplier time-shared over 4 products
   per sample (the conj-multiply pair plus i², q² for RSSI).
2. The last 160 bits (one symbol) are matched against each symbol's frequency pattern **with every chip
   spread over all 5 of its sample phases** (a 155-bit Hamming match; the first chip, which depends on
   the previous symbol, is masked). This is where the design departs from a one-sample-per-chip slicer: summing all five
   phases instead of slicing one sample per chip is worth ~3 dB (symbol error rate 9 % vs 29 % at
   Ec/N0 = 0 dB, measured on the model), costs no multipliers, and makes timing much less critical.
3. Search: symbol-0 match every sample; the first hit ≥ 106/155 opens a 4-sample window whose peak sets
   symbol timing.
4. Sync: at each symbol end, the history at offsets 0, −1, +1 samples is snapshotted and 16 symbols ×
   3 offsets are matched serially, one per clock, through one pipelined popcount (~55 clocks). Best
   match = symbol; its offset moves the timing ±1 sample per symbol (tracks ±80 ppm over 127 bytes).
5. Preamble zeros (≥ 2 incl. the acquisition one, ≤ 12), SFD (7 then A, each ≥ 98/155), PHR, PSDU;
   CRC-16 in-line.

Constraint: ≥ 4 clocks between input strobes (12 behind a `Ddc` or a 12-bin channeliser at 120 MHz).

## Port notes (read before wiring)
- Sample input is **`i_in`, `q_in`, `stb_in`** (as in `amaranth_dsp.ddc`), because the byte output also
  needs the name `stb`. Byte output: `data`, `stb`.
- **`sof` pulses after the PHR, not at the SFD** (the length is not known at the SFD, and `length`
  must be valid with `sof`). It comes 2 symbols (32 µs) after the SFD ends. `rssi` and
  `length` are valid from `sof`.
- `eof` is followed by nothing; `crc_ok`, `ack_req`, `seq` valid with it and held. `crc_ok` requires
  length ≥ 5 (CRC-16 with init 0 passes all-zero short frames). Length 0 gives `sof` then `eof` with
  `crc_ok = 0`.
- Extra output `busy`: high from acquisition until abort/eof.
- `rssi`: `log_encode(acc >> 6)` where `acc += min((i²+q²) >> 6, 2^24-1) - (acc >> 6)` (an EMA with τ = 64
  samples; the log code is amaranth_dsp.logenc: the value itself below 16, then 8 codes per octave, 0.376 dB per
  code), latched at the end of the SFD's second symbol. In one hardware setup the noise floor
  read code ~10 and a full-scale tone code ~152.
- `eof` latency: ~60 clocks (0.5 µs) after the sample one past the last symbol's end, plus 3 samples of
  window centring — roughly 0.8 µs after the last chip ends at the receiver input, plus the DDC's
  group delay. Deterministic to ±1 sample (timing tracking); the top level can subtract a constant.
- TX: inputs `data`, `valid`, `last`, `gen_crc`; outputs `ready`, `i`, `q`, `stb`, `busy`. `stb` only
  while busy (no zero samples when idle), and its phase is self-timed (every 2nd clock from the start of
  the frame), not aligned to any external 60 MS/s strobe. If the top level needs it locked to the converter's
  sample phase, a `tick_in` input could be added (not done). With `gen_crc` the PHR byte must still count the FCS.
  Underrun (no byte when needed, ~3840 clocks of slack) truncates the frame cleanly.

## Sensitivity (model, bit-exact with the gateware), PER of 20-byte PSDUs, 300 frames/point
Ec/N0 = chip energy over complex noise PSD, noise white at 10 MS/s before the channel filter.

| CFO / clock | 0 dB | 1 | 2 | 3 | 4 | 5 | 6 dB |
|---|---|---|---|---|---|---|---|
| 0 | 0.99 | 0.87 | 0.39 | 0.053 | 0.013 | 0 | 0 |
| ±100 kHz | 1.00 | 0.93 | 0.49 | 0.11 | 0.013 | 0 | 0 |
| ±200 kHz | 1.00 | 1.00 | 0.86 | 0.39 | 0.077 | 0 | 0 |
| ±200 kHz, ±80 ppm | 1.00 | 1.00 | 0.84 | 0.38 | 0.043 | 0.003 | 0 |

- Lowest SNR that still decodes: **~5 dB Ec/N0 for < 1 % PER at the worst ±200 kHz** (4 dB at 0 Hz);
  frames start to get through at ~2 dB. 127-byte frames at 200 kHz/80 ppm: PER 9 % at 5 dB, 0 at 6 dB.
  For scale: with a 10 dB noise figure, Ec/N0 5 dB is about −96 dBm at the antenna, comparable to
  the CC2420's −95 dBm and well under the standard's −85 dBm.
- Largest carrier offset: ±200 kHz tested (spec limit) costs ~1 dB. Not tested beyond.
- Level: −30 dBFS and −3 dBFS both decode at 5 dB (PER 0 / 1.3 %).
- False triggers: 2 s of filtered noise (20 M samples) in the model: 0 sof. 12 k samples in the
  gateware: 0 sof. Silence and CW (0, 100 kHz, −1 MHz): no frames.

## What the tests cover
- Constants (`test_constants.py`): the chip table against the standard's symbol-to-chip table
  (IEEE 802.15.4, O-QPSK PHY, 2450 MHz band) and its rotate/invert structure; the MSK-domain patterns
  against the modulated waveform; CRC against the CRC-16/KERMIT check value 0x2189 and the standard's
  worked ACK example (02 00 6A → FCS E4 79); SFD 0xA7 sent low nibble first. During development the
  chip table, the MSK-domain patterns and the CRC were also compared with an independent open-source
  implementation (gr-ieee802-15-4) and agreed; that comparison is not shipped, the standard is the source.
- Gateware RX vs model, event for event: clean frame with AR/seq; −200 kHz/−80 ppm/−30 dBFS/7 dB;
  +200 kHz/+80 ppm/−3 dBFS/9 dB; two frames at 3 dB (symbol errors, must still agree exactly);
  back-to-back frames with a 12-clock strobe spacing (as behind a `Ddc`); noise only; noise with forced false
  acquisitions followed by a real frame (search → sync → abort → resume path).
- Gateware TX: bit-exact vs `tx_golden` with caller FCS, with `gen_crc` and a 500-clock back-pressure
  gap per byte; constant envelope; TX → 10 MS/s → 150 kHz CFO + noise → gateware RX decodes it
  (crc_ok, AR, seq).
- Model only (fast): all lengths 5–127, back-to-back frames, bad CRC flagged, RSSI ordering, the
  sensitivity bounds above, 127-byte drift, 0.5 s of noise.
- Formal (`formal/` at the repository root): `crc16_byte` against `spec/Fcs.md`; `ZigbeeRx`'s symbol
  evaluator and `ZigbeeRxBank`'s frame machine, evaluator and memory schedule against `spec/Frame.md`.
  `ZigbeeRx`'s own frame machine is not proved (its steps spread over several clocks); the bench ties it to
  the bank's, which is.

## Limitations and open questions
- No CFO estimation/correction: 200 kHz costs ~1 dB. A preamble-based slicing-axis rotation would win
  most of it back for two more multiplies; not done.
- Hard decisions per sample (sign only). Soft magnitudes would gain more but need normalisation.
- The channel filter in this package's tests is a stand-in for the DDC (same remez spec as
  `amaranth_dsp.ddc`), not the DDC itself. (In a complete design the receiver has since run behind both the
  real `Ddc` and the polyphase channeliser of `amaranth_dsp`, in simulation and on hardware.)
- Not tested in simulation: other implementations' 802.15.4 modulators; real captures; frames with
  the PHR's reserved bit set (it is ignored, as the standard says); a preamble shorter than 2 symbols after
  acquisition; adjacent-channel interference; interference from a stronger frame arriving mid-frame
  (the receiver stays locked to the first one until its length runs out).
- Long TX test (127 bytes) only in the model (`tx_golden`), gateware TX tested with 5–7-byte frames.
- Timing (Quartus 23.1.1): the first full build missed 125 MHz by 0.1 ns on `srch_cnt -> tgt1` (search
  popcount -> peak compare -> mux -> target + 160 -> + 1). Fixed: the search compares get their own register
  stage, the target is computed a clock after the window closes, `tgt1 = target + 1` a clock after that
  (snapshots are gated until it is valid), the per-symbol update adds one constant (159/160/161) instead of two
  terms, the 32-bit `p1 > p2` is split into registered 16-bit halves, and the RSSI latch reads the registered
  accumulator a clock later. Behaviour, model and `eof` latency are unchanged.
- Second pass (inside a board vendor's complete FPGA image, `ma -> prod` missed by 0.11 ns at 0 C): the shared
  multiplier is now a full DSP pipeline: operand mux -> opa/opb -> ma/mb (plain input regs) -> prod -> prod_r,
  and everything downstream moved two clocks later. sof, bytes and `eof` came **2 clocks later** than in the
  first version; behaviour and model unchanged. The current code has both changes.

## Resources (yosys 0.48 `synth_intel_alm -family cyclonev`, rough)
| block | LUTs (ALUT2–6 + arith) | FFs | DSP |
|---|---|---|---|
| `ZigbeeRx` | ~1,410 (635 of them ALUT5, mostly popcount trees) | 1,522 | 1 MUL18X18 |
| `ZigbeeTx` | ~300 | 137 | 0 |

So one receiver is very roughly 800–1,000 ALMs; 11 receivers ≈ 9–11 k ALMs (~8–10 % of a Cyclone V A9's 113.5 k)
and 11 multipliers. FFs are inflated by the two 162-bit histories (live + snapshot), the 160-bit
match register and the 5-deep i/q delay line (160 FFs, could be an MLAB); none of that is a problem at
this size.
