# AP receive path: the streaming 802.11 OFDM receiver (WifiApRx)

Status: simulation only. The fixed-point model `aprx_fixed.py` and the RTL `aprx.py` (WifiApRx) agree
word for word in every test that has been run: synthetic frames at all eight rates, AWGN down to 8 dB, carrier and
clock offset of ±25 ppm, HT frames, a 1500-byte 54 Mbit/s frame, the address table and ACK strobe, and 0.3 s of a
real air recording. These notes describe the receiver alone; `ap.py` (WifiAp) wires it to the DSSS receiver, the
transmitters and a real-time MAC for an access point.

Files:

| File | What |
|---|---|
| `aprx_fixed.py` | Bit-exact model. This is the specification. `receiver()` runs a stream; `emitted_words()` gives the words. |
| `aprx.py` | RTL. `WifiApRx` has the command decoder, the front end, the sample buffer, and `ApProc` (acquisition, symbols, Viterbi, bytes, MAC rules). |
| `aprxvit.py` | `ViterbiRt`: K=7 decoder, 64 ACS per clock (fewer with `acs=`, "Build options"), traceback runs beside the ACS. |
| `aprxrot.py` | The `rotator="mult"` units: `TableRotator`, `SerialCordic`, `MagApprox` ("Build options"). |
| `aprx_sim.py` | 60 MS/s test streams. Carrier offset and clock offset come from one ppm error, as for a real transmitter. |
| `aprxsweep.py` | AWGN sensitivity sweep of the model, all rates. |
| `aprxlat.py` | Latency from the last OFDM sample to `rx_end`, measured on the Verilated RTL. |
| `aprxair.py` | Air recordings through the model, beside `model.py`. |
| `vaprx/` | Verilator harness: `build.py`, `main.cpp` (words, rx_end events, CCA edges, debug records), `run.py`. |
| `test_aprx.py`, `test_aprxvit.py`, `test_aprxrot.py` | Tests. Without the slow mark they run the model and the pysim Viterbi (about 1.5 min). With it they run the Verilated RTL. |

The PHY behaviour comes from IEEE Std 802.11-2024 clause 17 (OFDM PHY). Timing comes from clause 18 (ERP, 18.4.5):
aSIFSTime is 10 µs and aSignalExtension is 6 µs (Table 18-5). The MAC rules come from clause 10. Clause numbers are
cited here; no text from the standard is copied.

## What it does

```
60 MS/s window --> WifiFront(thr_port): NcoMix to Wi-Fi channel, DecimFir /3, lag-16 detector, min-of-blocks floor
                      |  y (20 MS/s) -> 2048 x 32 sample buffer, rail bits per y sample, P_48 for energy detect
                      v
     candidate --> ApProc: coarse CFO (C64) -> derotated z fill + 32-lane three-level LTF correlation, chunk by
                   chunk as samples arrive -> CORDIC magnitudes, argmax of xc[i] + xc[i+64] -> fine CFO over the
                   LTF pair -> LTF FFTs (S, D) -> H, SNR, RSSI, |H|^2 weights -> acquisition gate -> L-SIG
                   (BPSK 1/2, Viterbi, parity, rate, length) -> header words -> data symbols as their last
                   sample arrives: fetch 64 -> FFT -> pilot phase (pilots first rotated by the predicted SFO
                   slope) -> rotate + equalise (W = Y conj H) -> max-log demap -> soft RAM (2 banks) ->
                   deinterleave ROM -> depuncture -> ViterbiRt -> descramble -> CRC-32 -> bytes (3 per word)
                   + FC/addr1/addr2/QoS capture -> EOF word + rx_end strobe
```

- Rates: all eight legacy rates (6, 9, 12, 18, 24, 36, 48 and 54 Mbit/s). There is no phase-1 subset. ViterbiRt does
  one trellis step per clock with concurrent traceback, so 54 Mbit/s needs 216 steps per symbol, about 432 clocks
  with the feeder, against the 480-clock budget per symbol. The other rates cost only the demapper (QPSK, 16-QAM and
  64-QAM per axis, thresholds scaled by |H18|^2) and the depuncture patterns. A subset would save almost nothing.
- HT-mixed frames: L-SIG at 6 Mbit/s followed by a QBPSK symbol (format test on data symbol 1: imaginary energy
  greater than twice the real energy) is reported as HT. The receiver sends the header words with HT set, sends no
  bytes, and holds CCA until the end time that L-SIG gives.
- Acquisition, as txsweep tuned it:
  - The metric threshold is 25|C|^2 > P^2 << 2, which is |C|/P > 0.4.
  - The power gate is 8P > 20·floor, against the floor of 1.5 × p10.
  - There is no per-symbol pilot slope fit. Instead the slope is predicted from the CFO: carrier and symbol clock share
    one reference (17.3.9.5, 17.3.9.6), so slope_s = e(7 + 5s) with e = round(−inc·sfo_k / 2^24) and
    sfo_k = round(5 MHz / f_c × 2^24). The sign was checked: 54 Mbit/s, 1500 bytes, ±25 ppm gives 10 of 10 frames
    with +sfo_k and 0 of 10 with 0 or −sfo_k.
  - An acquisition gate drops a candidate whose LTF SNR is below 1 dB, before L-SIG. Without it, noise often passes
    the L-SIG parity check and blinds the receiver for the length it claims.
- LTF timing uses a three-level (−1/0/+1 per axis) copy of conj(LTF), so the correlation needs no multiplier. It
  covers positions 32 to 319 in 9 chunks of 32 lanes, each chunk computed as soon as its samples are in the buffer.
- The Viterbi decoder stops at the tail (16 + 8·LENGTH + 6 steps) and traces back from state 0. Window and chunk are
  64. It is equivalent to amaranth_dsp `viterbi_golden(..., 64, 64)`; the fast numpy copy in the model is checked
  against it.
- Real time: each data symbol is processed when its last sample has arrived. Fetches wait sample by sample. The FFT's
  strobe is its clock enable, so its flush clocks are kept out of a partly fed 64-sample frame. The first RTL bug on
  the bench was a flush clock landing inside a waiting fetch.

## Commands (opcode 0x41 by default)

The command word is `[31:24] opcode, [23:20] field, [19:0] value`. The opcode is a constructor parameter
(`WifiApRx(opcode=0x41)`); the CSI receiver's default is 0x40.

| Field | Meaning | Reset |
|---|---|---|
| 0 | NCO increment [15:0] (held) | |
| 1 | NCO increment [31:16]: the 32-bit value takes effect | channel 1 at LO 2429 MHz (fixed.inc_for(-17 MHz)) |
| 2 | Power gate K [7:0] | 20 |
| 3 | [0] enable (0 holds the receiver in reset); [3:1] metric shift | 1, 2 |
| 4 | Acquisition gate: minimum LTF SNR, signed, 0.25 dB units | 4 (1 dB) |
| 5 | SFO constant round(5 MHz / f_c × 2^24) | 34779 (channel 1) |
| 6 | Energy detect: [7:0] mantissa, [13:8] exponent; busy while P_48 > m << e | 0 (off) |
| 7 | Address bytes 0 (low) and 1 (held) | |
| 8 | Address bytes 2 and 3 (held) | |
| 9 | [19:18] slot, [16] valid, [15:0] bytes 4 and 5: the slot takes the held address | all invalid |
| 10 | Status record now (it also comes every 2^20 y samples, 52 ms) | |
| 11 | Candidate gate, SNR half: minimum LTF SNR, signed, 0.25 dB units; 0 = off | 0 (off) |
| 12 | Candidate gate, CFO half: maximum \|CFO\| in 2.56 kHz units (128 x the 20 Hz CFO unit); 0 = off | 0 (off) |

The candidate gate (fields 11/12; in the access point, ApMac's register field 15 sub 1/2 with resets 6 dB /
125.44 kHz) sits after the acquisition gate and before L-SIG: a candidate whose LTF SNR is below
the minimum, or whose |CFO| exceeds the maximum, is dropped like a weak one (busy for 400 samples, 20 us) instead of
being decoded. Without it a narrowband burst (BLE, 802.15.4) that passed the acquisition gate could decode a
plausible garbage L-SIG and blank the detector for the garbage LENGTH, up to 5.5 ms. The FCS is unknown at this
point, so unlike the CSI receiver's record gate there is no "FCS ok always passes" exception: a real frame below the
SNR minimum is lost.

## Words (source 52 by default)

The word is `[31:26] source, [25:24] kind, [23:0] payload`; the source tag is a constructor parameter
(`WifiApRx(source=52)`). Every frame whose L-SIG passed produces:

| # | Kind | Payload |
|---|---|---|
| 0 | 0 | Start timestamp: 3(t + i1 − 192) + base, in `now` units (60 MS/s) |
| 1 | 1 | [23:20] RATE nibble, [19:8] LENGTH, [6] HT, [5] clip in the LTF or L-SIG window |
| 2 | 1 | [23:8] CFO, signed, 20 Hz steps (`aprx_fixed.cfo_hz`); [7:0] LTF SNR, signed, 0.25 dB |
| 3 | 1 | [23:16] gain tag (input `gain`); [15:0] log2 of the LTF power, 1/256 units |
| … | 1 | PSDU bytes, three per word, first byte in [7:0], zero-padded at the end; none for HT |
| n−1 | 1 | End timestamp: one sample past the last OFDM sample, from LENGTH |
| n | 2 | EOF: [23] FCS ok, [22] to us, [21] ACK due, [20] group, [19] truncated, [18] HT, [17] clip in any fetched window, [16] buffer overflow, [15:14] address slot, [12] rate above `max_rate` (not decoded, "Build options"), [11:0] bytes sent |

The status record is kind 3: 10 words, each `[23:21] index & 7, [20] bank (index >= 8), [15:0] counter`, in this
order: frames, FCS ok, L-SIG failures, weak (acquisition gate), candidate drops, truncated, overflows, HT, then bank 1:
snr_gated, cfo_gated (the candidate gate). Decoders that ignore bit 20 see the two new words as indices 0 and 1 again
(`aprx_fixed.status_index`).

Frames that fail before L-SIG produce no words. They are counted as weak or as L-SIG failures.

## Strobe and CCA for the ACK engine

- `rx_end` pulses for one clock with the EOF word. It carries:
  - `rx_fcs_ok`, `rx_to_us`, `rx_ack_req` and `rx_group`;
  - `rx_ra`, which is address 2 (the ACK's receiver address), byte 0 in [7:0];
  - `rx_rate` (the nibble) and `rx_end_ts` (the end timestamp).
- `rx_ack_req` is set when all of these hold: FCS ok, addressed to us (address 1 equals a valid slot), not group,
  length ≥ 16, and the frame type wants an ACK. Management, data and PS-Poll want one. QoS data wants one only when
  its ack policy is Normal Ack (clause 10). Control frames other than PS-Poll and all type-3 frames never get an ACK.
- `cca` is energy detect OR "frame in progress". A frame is in progress from an accepted candidate until the
  acquisition gate fails, the L-SIG fails, or the end sample from LENGTH has arrived. `cca_ed` is the energy-detect
  part on its own.
- Measured on a 24 Mbit/s frame and a 6 Mbit/s frame at 30 dB (`test_rtl_cca`):
  - CCA rises 103 to 107 clocks (0.9 µs) after the frame's first sample.
  - It falls 349 to 353 clocks (2.9 µs) after the last sample. That is the 48-sample energy window plus the
    decimator.

## Second receiver context (design; DSSS built, OFDM not)

The question: the access point has to ACK a client frame one SIFS after it ends, and has to see the ACK to its own
frame, even when the frame starts while a receiver is inside another frame. How ApMac uses the receivers decides
what a second context must deliver:

- An ACK is scheduled from a receiver's end event: `rx_end` with `rx_ack_req` (FCS good, address 1 ours, a type
  that wants an ACK) and the end timestamp, `d_ofdm` / `d_dsss` later on the sample clock. ACKWAIT ends on an OFDM
  frame with FC 0xD4, to us, FCS good, or a 14-octet DSSS frame to us with a good FCS.
- So both uses need the whole PSDU: address 1 and the FCS are in it. A header-only detector (SIGNAL / PLCP header
  and length) can tell that a frame started and when it will end, but cannot trigger an ACK, and cannot tell our ACK
  from any other short frame. It can only feed the "a frame started in the window" class of a wait outcome, which the
  OFDM receiver's `cca & ~cca_ed` and the DSSS `rx_start` already provide.

What the receivers do today: the OFDM receiver is committed from an accepted candidate to the end sample from
LENGTH; a candidate whose start lies before that is dropped (`cand_drops`). The DSSS receiver is committed from
acquisition to RXEND or loss. Both detectors keep running on every sample.

Options, cheapest first (costs are estimates from the block sizes above, not synthesis, except where stated):

| design | what it catches | cost |
|---|---|---|
| capture: abandon the current frame for a clearly stronger new preamble, decode the new one with the same datapath | a stronger ACK / client frame inside a weaker frame's tail, the common case near the AP | DSSS: built, `DsssRx(capture=True)` (DSSS_NOTES "Capture"; Yosys cost there). OFDM: ~0.3-0.6k LUT (estimate) |
| header-only second context | start + length of a frame inside another; no RA, no FCS | DSSS ~0.5k LUT (descrambler, SFD and header CRC on the shared correlator); OFDM ~4-6k (a second LTF estimate and L-SIG equaliser, a 64-point FFT pass per symbol on the shared FFT) |
| full second context | any decodable frame inside another, both decoded | DSSS ~+2k LUT (a second symbol processor and PSDU path); OFDM a second WifiApRx without the front end, ~20k LUT |

Only capture gives ACKs for little logic, so that is the one built (for DSSS, where the access point first needs
it: management frames before association, and 1 Mbit/s ACKs).

OFDM capture, as it would be built: the detector's candidates already carry the 64-sample L-STF correlation c64.
Latch |c64| of the accepted candidate; while the frame is in progress, take a new candidate (instead of dropping it)
when |c64_new| >= |c64_frame| << K (K = 1, ~6 dB, as in DSSS), end the frame with EOF bit 19 (truncated: the host
already treats such frames as incomplete; the bytes so far have gone) and start the acquisition gate on the new
candidate. The FFT and the Viterbi need no change (they restart per frame); the cost is the strength compare, the
latched |c64| and the abort path through the output FIFO. Not built: the AP receiver's frame FSM is the part with
the least slack for a mid-frame abort, and it needs a bench with overlapping OFDM frames first.

## Latency: last OFDM sample → rx_end

Measured on the Verilated RTL with `aprxlat.py`, 30 dB, CFO 0. The driver feeds sample k at clock 5 + 2k. "Last
sample" is the frame's final 60 MS/s sample, so the figures include the /3 decimator's delay. 120 clocks is 1 µs,
which is 20 samples at 20 MS/s. The ACK is due 16 µs (1920 clocks) after the last sample.

| Rate | 14 B | 28 B | 40 B | 200 B | 1500 B |
|---|---|---|---|---|---|
| 6 | 635 (5.3 µs) | 597 | 533 (4.4) | 549 | 629 (5.2) |
| 9 | 646 | 625 | 545 | 524 | 631 |
| 12 | 800 | 597 | 533 | 683 | 629 |
| 18 | 943 (7.9) | 625 | 694 | 673 | 737 |
| 24 | 932 | 810 | 715 | 779 | 629 |
| 36 | 1171 (9.8, 1 symbol) | 1028 | 811 | 673 | 737 |
| 48 | 1192 (9.9, 1 symbol) | 938 | 1134 (9.5, 2 symbols) | 747 | 811 |
| 54 | 1171 (9.8, 1 symbol) | 917 | 1113 | 833 | 877 (7.3) |

Clocks; µs in brackets for some entries. In samples at 20 MS/s, divide by 6: 89 to 199 samples.

- Frames of three or more symbols take 4.4 to 7.3 µs. That is the last symbol's fetch, FFT, phase and rotate, the
  Viterbi steps of that symbol, the final traceback of up to 127 steps, the CRC and the EOF word.
- One- and two-symbol frames at 36 to 54 Mbit/s take up to 9.9 µs, because acquisition (correlation chunks, fine
  CFO, two LTF FFTs, L-SIG) has not caught up with the air when the frame ends. An ACK or a 28-byte null-data frame at
  54 Mbit/s is in this class.
- The worst case, 9.9 µs, leaves 6.1 µs inside the 16 µs budget for the ACK transmit path (decision, arbitration,
  interpolator, DAC, analog). On one AD9361 board the radio outside the FPGA design measured 1.45 µs, so the margin
  is real but not huge.
- The spec's ~3.4 µs estimate counted only the back end. Acquisition latency on short frames is the larger term. If
  the ACK engine wants more margin, the options are: start L-SIG decoding before the correlation's last chunk, or
  decide the ACK from the header bytes and cancel on a bad FCS (ApMac in `ap.py` arms from the receiver's end strobe).

## Sensitivity (AWGN, model)

`python -m amaranth_wifi.aprxsweep --frames 40`: 1000-byte frames, a random oscillator error in ±25 ppm per frame
(CFO ±60 kHz plus the matching clock offset), the full 60 MS/s fixed-point chain, and the real floor window
(16384 × 4). A frame passes when its PSDU and FCS are right. The figure is the SNR in 20 MHz at which 90 % of frames
pass.

AWGN, CFO swept as in txsweep, 40 frames per point, 1 dB steps, 90 % FCS-ok point by interpolation (`aprxsweep`, run
on the bit-exact model):

| rate (Mbit/s) | aprx_fixed | txsweep tuned | txsweep as-is (model.py) |
|--------------:|-----------:|--------------:|-------------------------:|
|  6 | 3.7 dB  |  3.7 |  7.5 |
|  9 | 4.8     |  4.6 |  7.3 |
| 12 | 6.5     |  6.8 |  8.0 |
| 18 | 9.4     |  8.8 |  9.9 |
| 24 | 11.7    | 11.3 | 12.1 |
| 36 | 14.9    | 14.7 | 15.4 |
| 48 | 18.7    | 18.7 | 19.4 |
| 54 | 21.7    | 20.0 | 20.9 |

From 6 to 48 Mbit/s the receiver is within 0.6 dB of txsweep's tuned float figures, which is about the sweep's
resolution (1 dB steps, 40 frames). At 54 Mbit/s it is 1.7 dB worse. The likely cause is fixed-point quantisation
of the 64-QAM soft values (fixed shift per modulation, 8-bit softs) plus the missing pilot-slope fit (not measured
separately). 54M is not needed for
management frames or ACKs. The as-shipped model.py acquisition is 2.5 to 4 dB worse at 6 to 12 Mbit/s, which is why
the AP path uses the tuned detector.
txsweep's frames have no clock offset and no 60 MS/s chain.

## Air recordings

Comparison on the first 0.5 s of an air recording (a consumer access point on Wi-Fi channel 1, gain 30). Only that
segment was run: model.py takes minutes per second of air.

| decoder                                   | L-SIG ok | FCS ok | other                                     |
|-------------------------------------------|---------:|-------:|-------------------------------------------|
| aprx_fixed (tuned: det_thr 0.4, pwr_k 1.5) |       28 |     22 | 6M 21 + 24M 1; 2 HT detected; 1020 candidates, 927 weak, 65 L-SIG fail |
| model.py as shipped                       |       18 |     16 |                                           |
| model.py tuned, all data rates            |       65 |     20 |                                           |

So aprx_fixed decodes at least as many good frames as either model.py configuration (22 against 16 and 20). model.py
tuned reports more L-SIG passes: its parity-only check lets more noise through (those extra passes fail FCS).

`test_rtl_matches_model_on_air` runs the Verilated RTL over the first 0.3 s of a user-supplied recording
(`AMARANTH_WIFI_AIR_DIR`, see `airrec.py`; on the recording above it gets the model's words exactly).

## Channel-state reports (csi=True)

`WifiApRx(csi=True)` also sends the records of the CSI receiver (`WifiCsi`, WIFI_NOTES.md "CSI record as packet
words"), in the same word format, from this receiver's own LTF estimate. A design that wants both an access point
and channel-state information needs one OFDM receiver instead of two. `WifiCsi` is deprecated and goes in 0.2.0.
Files: `apcsi.py` (`CsiReport`), the model `aprx_fixed.csi_rec` / `csi_select` / `csi_words`, the comparison tool
`apcsicmp.py`, the tests `test_apcsi.py`.

### Where the estimate comes from

ApProc already computes, for every candidate, what the CSI receiver reports:

- **H**: the H RAM (64 x 46 bits) holds the FFT of LTF1 + LTF2 times the LTF sign, 23 bits per part. This is
  fixed.py's H, same formula, same FFT, same scaling. The equaliser uses it shifted to 18 bits (`eh`).
- **Exponent**: `csi_exp = max(0, nb - 11)` from the same OR-of-magnitudes bit count that gives `eh = max(0, nb - 17)`.
  The record's 12-bit values are `H >> csi_exp`, read from the H RAM.
- **SNR, CFO**: the same steps as fixed.py (log2 of S and D energies; 20 Hz CFO from the fine estimate).
- **mean |H|**: the sum of the CORDIC magnitudes of the 52 values, as in fixed.py. It is computed in the |H18|^2 pass
  (state WP), which reads the H RAM anyway. The CORDIC is idle during that pass: the symbol engine's first CORDIC
  input comes after a 64-sample fetch and the FFT. So the magnitudes cost no clock on the acquisition path.

What differs is the window the estimate is taken from, not the arithmetic:

- LTF timing comes from the three-level correlation over positions 32-319. The CSI receiver uses a full-precision
  correlation over 0-336.
- The FFT window starts BACKOFF = 4 samples before the timing peak, against 3. So on the same frame the AP's
  window is one sample earlier: H carries the linear phase of one sample (2 pi k / 64). The record's timestamp is
  this receiver's own t_ltf, so the record stays self-consistent. On multipath channels the three-level peak can
  move a few samples (on the air files: -5 to +3).
- The common phase differs. Each receiver derotates from its own detection point, and the detectors differ
  (|C|/P > 0.4 and K 20 here, 0.8 and K 52 there). The common phase was never meaningful in a CSI record.

### The record, field by field

| Word | CSI receiver (WifiCsi) | csi=True |
|---|---|---|
| 0 SOF | 3 t_ltf + base | the same, from this receiver's t_ltf (t + i1 − 4) |
| 1 CFO, SNR | fine CFO 20 Hz, LTF SNR 0.25 dB | the same steps on this receiver's window |
| 2 RATE, LENGTH | L-SIG | the same |
| 2 format | legacy / HT (HT-SIG CRC good) / HE (L-SIG repeated) | 1 if the QBPSK test on symbol 1 says HT, else 0. No HE test |
| 2 parity | 1 | 1 (L-SIG ok includes it) |
| 2 clip, LTF | rail in [t_ltf − 32, t_ltf + 128) | rail in the LTF and L-SIG FFT windows (header word bit 5) |
| 2 clip, frame | rail anywhere in [t, end) | rail in any FFT window fetched (EOF bit 17) |
| 2 label | field 3 [3:1] | the same (csi_opcode field 3) |
| 3 HT-SIG | MCS, CBW40, STBC, SGI, CRC ok | 0; with `htsig=True` the same fields of every HT start plus aggregation, FEC, not sounding, smoothing, Ness ("HT-SIG" below) |
| 4 exponent, training, mean | csi_exp, 2, mean log2 \|H\| | the same formulas |
| 5-56 H | H >> csi_exp | the same, this receiver's H |
| 57-64 PSDU 0-23 | FCS-good 6 and 9 Mbit/s frames | FCS-good frames at every legacy rate |
| EOF | FCS ok, bytes present, nbytes (LENGTH if decoded, 6/9 only) | the same; nbytes = LENGTH for every legacy frame, 0 for HT (`htsig=True`: HT-SIG LENGTH when its CRC passed) |
| status | 6 words (gated, limited, ovf, cand_drops, frames, cfo_gated) | 7 words: index 6 = `full`, records lost to a full report FIFO |

The record gate (fields 4 and 6) and the rate limiter (field 5) are fixed.py's (`gate_drop`, `Limiter`), with the
same command fields and reset values. A host decoder of the CSI receiver's records reads these unchanged. Old
status decoders ignore index 6.

The receiver's candidate gate (fields 11/12, tested before L-SIG) also applies. In the access point it resets to
6 dB / 125.44 kHz (ApMac). `csi=True` without `ap_ports` resets it to the same values, so that a receiver kept only
for its reports reports what the access point's would. Consequence: an FCS-good frame below 6 dB, which the CSI
receiver's gate lets through, is never decoded here (one frame in 4 s of the gain-30 recording).

### HT-SIG (htsig=True)

`WifiApRx(csi=True, htsig=True)` (`WifiAp(csi=True, rx_htsig=True)`) decodes the two HT-SIG symbols (IEEE Std
802.11-2024 19.3.9.4.3) of every frame the QBPSK test calls HT, for the reports only: there is still no HT data
decode, and the receiver's own words (source 52) do not change. After the test the symbol engine runs symbols 1 and 2
again with the demapper on the quadrature axis (pilots as in L-SIG: HT-SIG rotates the data subcarriers only), into
the two soft banks, and the Viterbi decoder makes one terminated pass of 48 steps at rate 1/2, as for L-SIG; the
bits fill their own 48-bit register and the CRC-8 (G(D) = D^8 + D^2 + D + 1, ones in, inverted out) is checked over
bits 0-33. The receiver is busy until the frame's end (from L-SIG) anyway, so the pass costs no frames; the header
words of an HT frame leave a few microseconds later than without the option.

Word 3 (`aprx_fixed.htsig_word`): [23:17] MCS, [16] CBW 40, [15:14] STBC, [13] short GI, [12] CRC ok (the CSI
receiver's bits), [11] aggregation, [10] FEC coding (1 = LDPC), [9] not sounding, [8] smoothing, [7:6] Ness. The
fields are reported whether or not the CRC passed (bit 12 says); a legacy frame's word 3 stays 0. HT LENGTH (16
bits) does not fit the word: it is the EOF word's byte count, which for legacy frames is already L-SIG LENGTH, and
0 when the CRC failed. Format (word 2) stays the QBPSK test's answer, not the CRC's.

Model: `aprx_fixed.Cfg(htsig=True)` (`Frame.ht_sig`, `htsig_fields`); `fixed.record_words` writes [11:6] when the
fields carry them, so WifiCsi's records are unchanged. Off: the netlist is unchanged (RTLIL of `WifiApRx()`,
`WifiApRx(csi=True)` and `WifiApRx(csi=True, rotator="mult", max_rate=24)` byte-identical, src attributes stripped).

Cost (Yosys `synth_xilinx -flatten`, `ApProc(csi=True)` against `ApProc(csi=True, htsig=True)`): +298 LUT, +117 FF,
no DSP or block RAM (the symbol engine, soft banks, deinterleaver ROM and Viterbi decoder are the L-SIG path's).

### Commands (csi_opcode, 0x40 by default)

The CSI receiver's fields, so a host written for it keeps working:

- fields 0-2 (NCO, power gate K) set this receiver's NCO and K. With `ap_ports` they are ignored: the channel is the
  access point's.
- field 3: [0] enable, [3:1] label. Without `ap_ports` the receiver runs only while this enable and its own field 3
  [0] are both set, so the host's enable holds the whole receiver, as before. With `ap_ports` it enables the
  reports only. `csi_en_reset` gives its reset value; 0 means held for a staged start-up.
- fields 4, 5, 6: record gate SNR half, rate limiter, record gate CFO half.

### Scheduling: neither path waits

- ApProc hands the frame to `CsiReport` with a one-clock `go` at its EOF state, after `rx_end`. The ACK decision and
  the source-52 words never wait for a report. The `rx_end` strobes of a csi=True build equal those of a plain build
  to the clock (`test_rtl_csi_matches_model`).
- CsiReport latches the frame's fields, applies the gate and the limiter, and takes the log of the magnitude sum
  (6 clocks). It then writes the record into its own 512-word FIFO (one RAMB18), one word per clock: about 75
  clocks after `go`.
- It reads the H RAM and a 32-byte RAM of the frame's first PSDU bytes (written by the bit sink). ApProc writes
  them again only for the next frame: the H RAM at that frame's LTF, the bytes after its L-SIG. Before the H RAM
  write come at least the next candidate's coarse CFO and nine correlation chunks (> 900 clocks). So the reads
  always finish first.
- A record starts only if the FIFO has room for 66 words. Otherwise it is dropped whole and counted (`full`), so a
  stalled consumer never makes the receiver wait and never truncates a record. A status record (7 words, every 2^20
  samples, between records) delays a record by at most 7 clocks.
- `WifiAp(csi=True)` puts the reports on its word stream after the receiver's and ApMac's words.

### Against the CSI receiver

`python -m amaranth_wifi.apcsicmp`: both bit-exact models on the same samples (the RTL equals its model word for
word: `test_rtl_csi_*`). Records are matched on t_ltf within ±6 samples. H is compared as the records carry it
(12 bits << exponent): **aligned** removes the one-sample linear phase (from the two timestamps) and the common phase,
**|H|** compares magnitudes. The NMSE figures are over matched records above 6 dB.

| Samples | CSI records | reports | matched | L-SIG identical | t_ltf offset | aligned NMSE, median / worst | \|H\| NMSE, median / worst | SNR, CFO, worst difference |
|---|---|---|---|---|---|---|---|---|
| synthetic 25 dB (16 frames, all rates + HT, multipath) | 16 | 16 | 16 | 16 | −1 | −51.2 / −46.9 dB | −54.1 / −50.2 dB | 0.25 dB, 20 Hz |
| synthetic 12 dB | 16 | 16 | 16 | 16 | −1 | −45.2 / −35.2 dB | −48.0 / −38.5 dB | 0.25 dB, 20 Hz |
| synthetic 6 dB | 16 | 16 | 16 | 16 | −1 | −38.6 / −30.7 dB | −41.6 / −33.7 dB | 0.25 dB, 20 Hz |
| air R1 (channel 1, gain 40, 2 s) | 76 | 103 | 76 | 76 | −5, −2, −1 | −46.5 / −35.0 dB | −49.2 / −38.5 dB | 1.0 dB, 660 Hz |
| air R2 (channel 1, gain 30, 4 s) | 143 | 210 | 142 | 142 | −1, +2, +3 | −51.3 / −37.3 dB | −54.5 / −40.3 dB | 0.5 dB, 360 Hz |

(The synthetic sets hit the default rate limiter, 16 records per 2^20 samples, in both receivers.) The residual
after alignment is each estimate's own noise over the one sample the two windows do not share. It falls with SNR as
the estimates' noise does and stays 20 dB or more below it. Mean |H| agrees within 3/256 (log2), the exponent within one.

The records only one side has:

- **R1.** Of the 27 reports the CSI receiver has no record for, 25 are FCS-good, mostly a 28-byte 6 Mbit/s frame at
  6-7.5 dB, 80 µs before a strong ACK. The CSI receiver's detector misses them; its gate would have passed them.
- **R2.** Of the 68 such reports, 63 are FCS-good. The one CSI record without a report is the 5 dB FCS-good frame
  stopped by the candidate gate.
- **Format.** On R1, 3 frames the CSI receiver calls HT (good HT-SIG CRC) fail the QBPSK test here and are reported
  as legacy (FCS bad).
- **FCS.** The reports carry PSDU bytes for every FCS-good legacy frame: 46 against 41 on R1 and 110 against 78 on R2,
  where the CSI receiver decodes 6 and 9 Mbit/s only.
- **Clip flags.** The definitions differ (table above). They agree on all 76 R1 frames and on 93 of 142 R2 frames:
  R2 clips often, and the CSI receiver's frame flag scans the whole frame.

### Cost

Yosys 0.72 `synth_xilinx -flatten`, xc7 (LUT counts run high against Vivado; DSP and block RAM hold):

| Design | LUT | FF | DSP48 | RAMB36 | RAMB18 | CARRY4 |
|---|---|---|---|---|---|---|
| `WifiApRx()` | 27577 | 18563 | 61 | 5 | 9 | 3835 |
| `WifiApRx(csi=True)` | 28495 | 18934 | 61 | 5 | 10 | 3910 |
| `WifiApRx(ap_ports=True)` (inside `WifiAp`) | 27687 | 18291 | 61 | 5 | 9 | 3835 |
| `WifiApRx(ap_ports=True, csi=True)` | 28532 | 18662 | 61 | 5 | 10 | 3906 |
| `WifiCsi()` (deprecated) | 21029 | 17579 | 91 | 14 | 7 | 2703 |

- **Inside an access point:** the reports cost about 0.85k LUT, 0.37k FF and one RAMB18 (the 512-word FIFO).
  The separate CSI receiver cost 21.0k LUT, 91 DSP and 14 RAMB36 + 7 RAMB18.
- **CSI only:** `WifiApRx(csi=True)` alone costs 7.5k LUT and 1.4k FF more than `WifiCsi`, and 30 DSP and about
  7.5 RAMB36-equivalents less. It is the larger receiver (all eight rates, an equaliser, a sample-clock tracker)
  kept for one record per frame. A design that never wants the AP can keep using WifiCsi while 0.1 lasts.
- `csi=False` netlists are unchanged: the RTLIL of `WifiApRx()`, `WifiApRx(ap_ports=True)` and `WifiAp()` is
  byte-identical to before the option, src attributes stripped.

## Build options: resources against rates and precision

The default receiver decodes all eight rates at the precision in "Sensitivity". Two constructor options make it
smaller where a design can give something up. Both are off by default, and with both at their defaults the netlists
(`WifiApRx()` with and without `ap_ports` and `csi`, `WifiAp()`) are byte-identical to a build without the options,
src attributes stripped. The model follows both (`aprx_fixed.Cfg(rotator=, max_rate=)`), and the RTL matches it
word for word.

- **`rotator="mult"`** (default `"cordic"`) moves the rotations onto DSP multipliers and a sine/cosine table. It saves
  LUTs and flip-flops for 6 DSP48 and one RAMB36. Sensitivity is unchanged within the sweep's resolution.
- **`max_rate=N`** (6, 9, 12, 18, 24, 36, 48 or 54, default 54) decodes rates up to N Mbit/s. The Viterbi decoder
  and the demapper shrink to match. Rates up to N decode exactly as in the default receiver. A frame above N is
  reported but not decoded, so the BSS's rate set has to stay at or below N (Supported Rates in the beacon, the
  clients' rate choice).

`WifiAp` passes them through as `rx_rotator` and `rx_max_rate`.

### Prior art

- Open designs do the same jobs with other trades:
  - OpenOFDM (on which openwifi's receiver is built) estimates phase with an arctangent lookup table and rotates
    with a lookup table, and says it chose tables over CORDIC for both (its documentation, "Verilog Hierarchy");
  - Wu et al. (2018) use dual-mode CORDICs in an FPGA WLAN receiver, as the default here does.
- Folding a K=7 Viterbi decoder's add-compare-select units over several clocks is the standard area trade:
  - one study (Southampton) found about 5/8 of the state-parallel throughput per unit at eight or more ACS;
  - US patent 7,203,718 reports ACS area down about 3x but the decoder only about 1.8x, because traceback does
    not fold;
  - 802.11a/g at 20 MHz needs 216 trellis steps per 4 µs symbol at 54 Mbit/s but only 24 at 6 Mbit/s, so a receiver
    that never sees the top rates has room to fold.
- No code was taken from any of these. The units here follow the existing model's arithmetic.

### rotator="mult"

The CORDIC (20 iterations, a 34-bit datapath, 2.6k LUT and 2.3k FF on its own, plus the multiplexers that share it)
does three kinds of job. Each moves to a smaller unit (`aprxrot.py`):

| Job (CORDIC tag) | Per frame / symbol | `rotator="mult"` |
|---|---|---|
| Rotate the 48 data values by −φ (0x40+n) and the 4 pilots by the slope (0x24-0x27) | 52 per symbol | `TableRotator`: K·(x + jy)·e^{jz} with a 1024-entry table of round(K·2^16·cos, sin) in one RAMB36 and 4 DSP products, latency 3. The table carries the CORDIC gain K, so the demapper thresholds stay as they are. The phase rounds to 10 bits: at most 0.18° of phase error, an error vector 50 dB down. |
| Angles: coarse CFO (0x20), fine CFO (0x21), pilot phase (0x22) | 3 per candidate, 1 per symbol | `SerialCordic`: vectoring, one iteration per clock, bit-exact to the pipelined CORDIC, result after the same 21 clocks. The CFO estimates and timing do not change. |
| Magnitudes: LTF correlation (0x00-0x1F, 288 per candidate for the argmax), mean \|H\| for the report (0x30, csi=True) | 288 per candidate | `MagApprox`: max(L, L − L/8 + S/2) with L, S the larger and smaller of \|x\|, \|y\|; −3.0 % to +0.8 % of \|x + jy\|, mean 0.994. The argmax rarely moves. With csi=True the report's log-mean offset follows the mean gain (`MEANLOG_OFF_MAG`). |

Units alone (Yosys, as below): the CORDIC 2581 LUT / 2284 FF; TableRotator 94 LUT / 156 FF / 8 DSP / 1 RAMB36;
SerialCordic 516 LUT / 114 FF; MagApprox 207 LUT / 88 FF. The rest of the saving comes from the multiplexers and
pipeline registers around the shared CORDIC.

### max_rate=N

- **Viterbi:** `ViterbiRt(acs=)` folds each trellis step over 64/acs clocks. Earlier groups wait in a second metric
  bank, and all 64 metrics commit together, so decisions and bits are those of the full decoder.

  | max_rate | 54 | 36, 48 | 18, 24 | 9, 12 | 6 |
  |---|---|---|---|---|---|
  | ACS per clock | 64 | 32 | 16 | 8 | 4 |
  | clocks per symbol used | 216 of 480 | 288 or 384 | 216 or 288 | 216 or 288 | 384 |
  | ViterbiRt LUT / FF | 4621 / 1203 | 3037 / 1748 | 1948 / 2021 | 1509 / 2158 | 1185 / 2227 |

  The flip-flops grow because the second metric bank is registered.

- **Demapper:** 64-QAM is dropped below 48 Mbit/s and 16-QAM below 18 Mbit/s. The soft-value RAM and the
  deinterleaver ROM shrink with them.
- **A frame above N:** after the L-SIG (rate nibble and parity) the receiver sends the header words, the end
  timestamp and an EOF with bit 12 set, no bytes, FCS bad, `to us` and `group` clear, so it never gets an ACK. It
  stays busy, with CCA held, until the frame's end from LENGTH, as it does for an HT frame, so the data symbols are
  not taken for a new frame. `rx_end` still pulses with the EOF word. With csi=True the frame still gets its report
  (L-SIG, H, SNR, CFO; no PSDU bytes).
- **Latency:** from the last sample to `rx_end` it grows with the fold on short frames, where acquisition and the
  back end overlap (`aprxlat.py --max-rate N`, clocks, the worst over 14-1500 bytes):

  | Rate | default | `max_rate=24` | `max_rate=12` | `max_rate=12, rotator="mult"` | `rotator="mult"` |
  |---|---|---|---|---|---|
  | 6 | 635 | 674 | 762 | 726 | 599 |
  | 9 | 646 | 734 | 910 | 822 | 610 |
  | 12 | 800 | 914 | 1210 (10.1 µs) | 1119 | 647 |
  | 18 | 943 | 1142 (9.5 µs) | | | 816 |
  | 24 | 932 | 1082 | | | 805 |
  | 36 | 1171 | | | | 1080 |
  | 48 | 1192 (9.9 µs) | | | | 1101 |
  | 54 | 1171 | | | | 1080 |

  The worst case of any build stays within about 0.2 µs of the default's 9.9 µs, so the ACK budget in "Latency"
  holds. `rotator="mult"` is 36 to 150 clocks faster: its rotator has latency 3 against the CORDIC's 21.

### Cost

Yosys 0.72 `synth_xilinx -flatten`, xc7, WifiApRx alone. Yosys LUT counts run about 1.5x Vivado's; DSP and block
RAM hold. LUTRAM (155) and SRL (492) do not change.

| Build | LUT | FF | DSP48 | RAMB36 | RAMB18 | CARRY4 |
|---|---|---|---|---|---|---|
| default | 27577 | 18563 | 61 | 5 | 9 | 3835 |
| `rotator="mult"` | 25482 | 16544 | 67 | 6 | 9 | 3143 |
| `max_rate=48` | 26028 | 19109 | 61 | 5 | 9 | 3418 |
| `max_rate=36` | 25156 | 19071 | 60 | 4 | 9 | 3350 |
| `max_rate=24` | 23989 | 19344 | 60 | 4 | 9 | 3142 |
| `max_rate=12` | 22822 | 19413 | 59 | 4 | 8 | 3010 |
| `rotator="mult", max_rate=24` | 21879 | 17325 | 66 | 5 | 9 | 2452 |
| `rotator="mult", max_rate=12` | 21130 | 17394 | 65 | 5 | 8 | 2322 |
| `rotator="mult", max_rate=6` | 20578 | 17381 | 65 | 5 | 8 | 2257 |
| `csi=True` | 28495 | 18934 | 61 | 5 | 10 | 3910 |
| `csi=True, rotator="mult"` | 26397 | 16915 | 67 | 6 | 10 | 3217 |
| `WifiAp()` | 40624 | 28771 | 98 | 7 | 15 | 5133 |
| `WifiAp(rx_rotator="mult", rx_max_rate=24)` | 34727 | 27533 | 103 | 7 | 15 | 3749 |

- `rotator="mult"` saves 2.1k LUT and 2.0k FF for 6 DSP48 and one RAMB36.
- `max_rate=24` saves 3.6k LUT. The FF count rises 0.8k (the second metric bank).
- Both together save 5.7k LUT (21 %) and 1.2k FF. In `WifiAp` the saving is 5.9k LUT (15 % of the access point).
- Below 24 Mbit/s the gains are small: the front end, the correlator, the FFT and the buffers do not depend on the
  rate.

### Sensitivity

A paired AWGN sweep: the "Sensitivity" conditions (1000-byte frames, ±25 ppm, the 60 MS/s chain, the real floor
window) with 100 frames per point in 1 dB steps. Each stream goes through both models, so the noise and offsets
are the same for both:

| rate (Mbit/s) | 6 | 9 | 12 | 18 | 24 | 36 | 48 | 54 |
|---|---|---|---|---|---|---|---|---|
| default, 90 % point (dB) | 3.72 | 4.82 | 6.73 | 8.94 | 11.67 | 15.10 | 18.94 | 20.96 |
| `rotator="mult"` (dB) | 3.71 | 4.82 | 6.72 | 8.94 | 11.65 | 15.10 | 18.94 | 20.96 |
| frames passed over the sweep, default / mult | 595 / 596 | 657 / 657 | 591 / 590 | 659 / 660 | 716 / 716 | 752 / 748 | 767 / 767 | 677 / 678 |

- `rotator="mult"` is within 0.02 dB of the default at every rate. The largest difference at any one point is 4 of
  100 frames, at 54 Mbit/s and 24 dB, and it goes both ways.
- `max_rate=N` costs nothing at the rates it keeps: it does not change their arithmetic, and the model's frames up to
  N are bit-exact with the default receiver's.
- The bit-exact model stands for the RTL here, as in "Sensitivity". The Verilated builds match it word for word at
  30 and 10 dB (tests).

Reproduce: `aprxsweep --rotator mult` runs the mult model through the same sweep as "Sensitivity".

## Resources (Yosys synth_xilinx, xc7, not Vivado)

WifiApRx at the default floor window, with its own WifiFront:

| | LUT (logic) | LUTRAM + SRL | FF | DSP48E1 | BRAM |
|---|---|---|---|---|---|
| WifiApRx total | 27.4k | 155 RAM32M/RAM64M + 516 SRL16E (about 1.1k LUT) | 18.6k | 61 | 5 RAMB36 + 9 RAMB18 (9.5 RAMB36) |
| of which ViterbiRt | ~4.6k | | 1.2k | 0 | 1 RAMB36 |

Treat LUT counts as ±30 %; the DSP and BRAM counts should hold.

Next to a full design of 82.8k LUT, 240 DSP and 233 BRAM (of 203.8k, 840 and 445 on the XC7K325T), the sum is
about 111k LUT (55 %), 301 DSP and 243 BRAM. That fits. The biggest parts are the CORDIC (6.6k cells, shared by
correlation, pilots, rotation and phases), the decimator (5.8k cells, a duplicate of WifiCsi's) and the correlator
lanes.

The front end is not shared with WifiCsi; WifiApRx has its own WifiFront instance. (Since `csi=True` a design
that wants both needs only this receiver: "Channel-state reports".) `wififront.py` gained a
`thr_port=False` option (settable metric shift, P_48 out for energy detect). The default WifiFront netlist is byte
for byte unchanged; this was checked by comparing RTLIL without src attributes. Sharing would save one NcoMix +
DecimFir (~6k LUT, some DSP) when both receivers sit on the same channel. `ap.py` shares one front end between this
receiver and the DSSS receiver.

## Tests

- `pytest tests/test_aprx.py -m "not slow"` (about 1 min) covers:
  - the model at all rates at ±25 ppm;
  - HT detection and skipping;
  - the depuncture patterns;
  - the fast Viterbi against the golden one;
  - the MAC rules (data, broadcast, bad FCS, QoS No-Ack);
  - the word layout.
- `test_aprxvit.py` (pysim, about 40 s) checks ViterbiRt against the model over 24 to 700 steps, with gappy input
  and back-to-back runs, and each folded decoder (`acs=32, 16, 8, 4`).
- `test_aprxrot.py` checks the `rotator="mult"` units against their models, the table rotator against the CORDIC,
  and the serial CORDIC bit for bit against the pipelined one.
- The build options:
  - fast: the model at all rates with `rotator="mult"`, and with `max_rate=24` and `max_rate=12`;
  - slow, Verilated against the model at 30 and 10 dB: `rotator="mult"`, `max_rate=24`, and both with
    `max_rate=12`;
  - slow: HT frames and a 1500-byte 54 Mbit/s frame with `rotator="mult"`, and `csi=True` with `rotator="mult"`
    alone and with `max_rate=24` (`test_apcsi.py`).
- `pytest tests/test_aprx.py -m slow` builds the Verilator model (about 2 min the first time, cached in
  `<build root>/vaprx/`, see `_vtools.py`) and compares RTL words with model words:
  - all rates at 30, 12 and 8 dB, ±20 to 25 ppm;
  - HT frames plus a 1500-byte 54 Mbit/s frame;
  - the address table through commands, checking the rx_end flags and rx_ra;
  - CCA edges;
  - 0.3 s of air (also marked `air`).
- `pytest tests/test_apcsi.py` covers the channel-state reports. The fast tests check the record layout, the gate
  and the limiter against fixed.py, and the model against the CSI receiver's model at 25 and 12 dB (offset,
  SNR/CFO/mean bounds, aligned NMSE). The slow ones run the Verilated WifiApRx(csi=True) and check:
  - report words equal to the model's, with source-52 words and rx_end strobes equal to a csi=False build;
  - the gate, the limiter and the 7-word status record through commands;
  - a stalled consumer (records dropped whole, counted as `full`) and the enable.
  HT-SIG (`htsig=True`): the fast tests decode three HT-mixed starts of known MCS / LENGTH / short GI at 30 and 10 dB
  in the model and check the CRC-8 against every single-bit flip; the slow one runs the Verilated
  WifiApRx(csi=True, htsig=True) against the model, report and source-52 words.

## Not done / open

- Not built in Vivado. Timing at 120 MHz is unknown. The likely long paths are the CORDIC input muxes, the 32-lane
  correlator adders and the EOF MAC-rule logic.
- The ACK engine is ApMac (`ap.py`), which consumes `rx_end` / `rx_ack_req` / `rx_ra` / `rx_end_ts`.
- The detector runs on the CSI receiver's arithmetic. WifiCsi and WifiApRx each have their own WifiFront; with
  `csi=True` WifiCsi is not needed.
- The output FIFO holds 512 words, about a 1500-byte frame. A caller that stalls longer than that truncates frames
  (EOF bit 19). The design's word output must drain these words promptly.
- One frame at a time. A candidate inside a frame being decoded is skipped (the model does the same, so the counts
  agree). A capture rule like the DSSS receiver's is designed, not built ("Second receiver context"). A frame that starts during the 400-sample hold after a weak candidate is lost. On the channel-1 recording 93 %
  of candidates were weak, mostly narrowband BLE and Thread bursts and noise. Check this on hardware before tuning
  K or acq_min.
- Weak-signal behaviour on air with strong interferers: clipping is flagged (EOF bit 17, header bit 5) but not acted
  on.
- DSSS (1 and 2 Mbit/s) is a separate receiver (DSSS_NOTES.md); CCK payloads are not received.
- HT is detected only; HT-SIG is decoded only with `htsig=True`, for the channel-state reports. HE frames look like legacy frames with a failing data decode
  (RL-SIG is not tested).
- The sensitivity figures come from the model (bit-exact with the RTL). The RTL has seen AWGN down to 8 dB in the
  word-match tests, not a full sweep.
