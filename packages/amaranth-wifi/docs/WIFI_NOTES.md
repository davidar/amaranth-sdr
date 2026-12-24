# OFDM: the float receive model, the CSI receiver gateware and the transmitter

`model.py` is an IEEE 802.11a/g OFDM receive front end written from IEEE Std 802.11-2024 clause 17. It produces one
channel-state (CSI) record per frame. `dsss.py` is a small clause-15 DSSS reader, added because the access point
the model was developed against sends its beacons at 1 Mbit/s DSSS, not OFDM. `air.py` runs both over a recording
(int16 I/Q at 60 MS/s, see `airrec.py`). `test_wifi_model.py` holds the fast tests (~3 s); one more test is marked
`air` and runs a slice of a user-supplied recording.

## Results on recorded air (Wi-Fi channel 1)

The recordings are 60 MS/s with the receiver's LO at 2429 MHz. The access point was on channel 1, so it sat 17 MHz
below the LO. Each file is 4 s unless noted. To reproduce on a recording:

```
OMP_NUM_THREADS=1 python -m amaranth_wifi.air AIR.npy --json out.json --frames out.npz
```

### Beacons

All of the access point's beacons (a consumer router, "AP A", about 1 m from the antenna) are 1 Mbit/s DSSS with
the long preamble. One radio sends three BSSIDs back to back, about 10 us apart, once every beacon interval
(PSDU airtimes 3064, 2912 and 2976 us; interval field 100 TU; the DS parameter field says channel 1 in every one).

| Recording | Beacons per BSSID | Median spacing | Spacing min-max | Missed | TSF vs the receiver's clock |
|---|---|---|---|---|---|
| R1 (gain 40, 2 s) | 20 | 102.401 ms | 99.7-105.1 | 0 | +5.61 ppm |
| R2a (gain 30) | 31 | 102.401 | 101.4-103.6 | 0 | +5.70 |
| R2 (gain 30) | 39 | 102.401 | 102.401-102.401 | 0 | +5.88 |
| three at gain 35 | 39 | 102.401 | 99.2-105.6 | 0 | +5.54..+5.88 |
| two at gain 40 | 39 | 102.401 | 99.2-105.6 | 0 | +5.86..+5.88 |
| one more at gain 40 | 38 | 102.401 | 101.0-204.8 | 1 | +5.73 |

Every decoded beacon has a valid PLCP header CRC and a valid FCS. Of all DSSS frames, 97-100% pass the FCS. The
spread in spacing is the access point deferring its beacon when the medium is busy, a normal behaviour. TBTT stays
on the 102.4 ms grid.

The beacon timestamps tie the transmitters together. The beacon TSF ran about +5.9 ppm against the receiver's
sample clock, which predicts a carrier offset of -14.1 kHz at 2412 MHz. The access point's OFDM frames measured
-14.0 to -14.6 kHz, a different measurement of the same crystal. So CFO clusters identify transmitters on frames
whose address the model does not decode, such as ACKs or HT payloads.

### The Barker surprise

A textbook Barker-11 matched filter does not decode this access point. The best normalised match to the symbol
waveform is 0.65, even after searching timing and a +-2 MHz frequency offset. The peak-to-mean ratio is 4.8 against
3.7 on noise. Yet every 1 us symbol is an exact copy of one waveform, |rho| > 0.99, with a sign per symbol.

That is Barker chips through a strongly frequency-selective transmit path. A plausible cause, not measured, is that
the radio sends DSSS from several antennas with delays. `dsss.py` therefore estimates the matched filter blind. At
60 MS/s one symbol is exactly 60 samples. After mixing to 2412 MHz the symbol matrix of the SYNC field is rank one,
with 94-96% of the energy in the first singular value on the air, and its principal singular vector is the matched
filter.

A second access point, on channel 6, decodes the same way with rank1 0.98. Through a synthetic two-path channel,
a plain Barker correlator fails and the blind receiver decodes (see the test).

### OFDM

| Recording | Detections | L-SIG ok | L-SIG ok, SNR > 6 dB | Parity ok | Clipped in LTF window |
|---|---|---|---|---|---|
| R1 (gain 40) | 310 | 109 | 74/74 | 199 | 68 |
| R2a (gain 30) | 460 | 175 | 136/136 | 306 | 1 |
| R2 (gain 30) | 665 | 198 | 139/139 | 398 | 0 |
| gain 35 | 2317 | 459 | 173/174 | 1228 | 119 |
| gain 40 (a) | 407 | 212 | 189/189 | 297 | 125 |
| gain 40 (b) | 349 | 214 | 195/195 | 271 | 136 |

Every detection above 6 dB SNR decodes its L-SIG. The other detections are noise or far-away transmitters at
-3..0 dB SNR, where parity passes about half the time by chance. Gain 35 produces 5-7 times more of these weak
triggers. The detector gate is a power floor of 4x the 10th percentile plus |c|/p > 0.8 held for 32 samples;
raising the floor would cut them.

What was seen on channel 1:

- **Rates.** All eight legacy rates appear. The 6 Mbit/s frames are 40-50% of the L-SIG-ok frames.
- **HT frames.** HT-mixed frames make up 5-15%; every one called HT passes the HT-SIG CRC-8. Among them is a
  recurring HT MCS 0 STBC frame of 98 bytes at about 205 ms: a unicast frame to a station (S1, an ESP32) that
  BlockAcks every one, not a secondary beacon as first guessed.
- **HE.** No HE frames were seen on channel 1.
- **Decoded 6/9 Mbit/s frames, FCS ok.**
  - The access point's ACKs, and some CTS and RTS, to station S1 every ~50 ms.
  - S1's null-data frames to the access point, power-save keep-alives every ~50-100 ms.
  - A few frames from a second station, S2.
- **Clipping.** At gain 40 every frame from the access point clips in the LTF window; that is 68-136 frames per
  file, all skipped for CSI. At gain 30 the access point's frames still touch the rails somewhere, but almost never
  in the LTF window, 0-1 per file. So their CSI is usable at gain 30.

### CSI stability (the sensing signal, quiet room)

These are amplitudes per frame normalised by the frame's mean |H|. The CV is per subcarrier, then the median over
the 52 subcarriers. Phase spread is after removing each frame's common phase and slope. Only frames unclipped in
the LTF window are counted.

| Series | Recording | Frames | Mean-|H| spread | Amplitude CV, median (max) | Phase spread | Gap |
|---|---|---|---|---|---|---|
| AP ACK to S1, 6 Mbit/s | R2a | 60 | 0.10 dB | 2.6% (11.6%) | 0.027 rad | 48 ms |
| AP ACK to S1, 6 Mbit/s | R2 | 72 | 0.11 dB | 2.6% (26%) | 0.035 rad | 56 ms |
| AP HT MCS 0 STBC frame | R2 | 16 | 0.10 dB | 2.4% (24%) | 0.035 rad | 209 ms |
| AP 24 Mbit/s 14-byte | R2a | 14 | 0.08 dB | 2.1% | 0.029 rad | 73 ms |
| AP DSSS beacons, 1 MHz bins | R2 | 38 | 0.33 dB | 2.2% | n/a | 102 ms |
| S1 null data, ~9 dB SNR | gain 40 (a) | 48 | 0.46 dB | 15.1% | 0.16 rad | 56 ms |
| same, decision-directed | gain 40 (a), 1.5 s | 28 | | 6.4% (was 15.2%) | | |

- **Floor.** A clean series sits at 2-3% amplitude CV and 0.03 rad over 4 s in a quiet room. Movement has to be
  measured against this.
- **Worst subcarriers.** The max column comes from subcarriers in deep fades, where |H| is small.
- **Do not mix classes.** Putting all of the access point's frame classes in one series gives 5-11 dB of power
  spread. The 24 Mbit/s 32-byte class alone spreads by 5-7 dB, so it holds more than one transmitter or transmit
  setting.
- **DSSS profile.** |W(f)| at 1 MHz bins of the blind matched filter is a coarse CSI that comes free with every
  DSSS beacon; see `dsss.dsss_profile`.

### With the access point off channel 1, and channel 6

Recordings made after the access point moved to channel 11 contain no channel-1 network at all: no beacon, and no
OFDM frame above 6 dB SNR. Scanning channel 6 (2437 MHz) in four recordings found one other access point. It sends
DSSS beacons at 102.4 ms, 34-36 per 4 s, rank1 0.98, and its TSF runs +6.2 ppm. It showed no OFDM frame above 6 dB
SNR in those recordings. Third-party access points are therefore weak and sparse as illuminators; a dedicated
low-power transmitter is the better illuminator.

## Validation of the model

- **Annex I anchors (IEEE 802.11-2024 Annex I.1), all matching.** (The transmitter model below is checked against
  every table of the example; these are the receiver model's own spot checks.)
  - The STF and LTF time samples: 0.046+0.046j, -0.132+0.002j, ... and LTF 0.156, GI2 -0.156, 0.012-0.098j.
  - Pilot polarity p0..p15.
  - The SIGNAL field for 36 Mbit/s, length 100: `101100010011000000000000`.
  - The 96-byte "Joy, bright spark of divinity" PSDU: its CRC-32 equals the Annex's FCS 67 33 21 B6, so the
    MAC header bytes and the 72-byte body are as in the Annex.
  - The intermediate bits and data-symbol samples are checked through `txmodel.py` (see "Verified against the
    standard"), whose waveform `model.tx_frame` matches sample for sample.
- **Synthetic frames through AWGN, random 6-tap multipath and CFO up to +-210 kHz.**
  - CSI NMSE against the applied channel stays below -25 dB at 30 dB SNR. The worst of 6 is about -30 dB, near
    the two-LTF ideal of -33 dB.
  - L-SIG decodes 48/48 frames at 10 dB SNR across all 8 rates.
  - CFO error is under 1 kHz at 25 dB SNR; the fine estimate uses GI2 plus LTF, 96 samples.
  - 6 and 9 Mbit/s beacons decode to the MAC header and SSID with FCS ok.
- **Channeliser.** A frame upsampled to 60 MS/s at -17 MHz, with a strong tone 14 MHz away, decodes. The
  decimator has 0.01 dB ripple to 8.3 MHz and -59.5 dB beyond 11.7 MHz, with its third-band zeros verified.
- **Decision-directed CSI, synthetic.**

| PSDU | Airtime | Data symbols | LTF-only NMSE at 8 / 15 / 25 dB | Decision-directed NMSE | Gain | Ideal |
|---|---|---|---|---|---|---|
| 28 B | 64 us | 11 | -13.7 / -20.6 / -30.5 dB | -21.3 / -28.3 / -38.2 dB | 7.6 dB | 8.1 dB |
| 58 B | 104 us | 21 | -13.0 / -20.0 / -29.9 dB | -21.6 / -28.6 / -38.5 dB | 8.6 dB | 10.6 dB |
| 128 B | 196 us | 44 | -12.9 / -19.9 / -29.9 dB | -23.1 / -30.5 / -40.7 dB | 10.5 dB | 13.6 dB |

The gain flattens for long frames. The likely cause is the per-symbol pilot phase and slope estimate (4 pilots)
adding its own error; this is not pursued.

On air, decision-directed estimation must be gated on the whole frame being unclipped, not just the LTF window. On
the access point's ACKs at gain 30, whose data symbols touch the rails, it made the CV worse: 2.5% became 4.7%.

## Amaranth plan

All blocks run in the 120 MHz radio clock domain on a 20 MS/s strobe, 6 clocks per sample, fed from the 60 MS/s
window. Widths assume the 12-bit ADC. The estimates are by hand from the block structure and from measured
blocks: TunableDdc is 2.6k LUT / 8 DSP / 2 RAMB18, and FFT n=30 uses 10 DSP. This table is the plan as written before the gateware; the built receiver and its measured resources are in "Gateware vs model" below.

| Block | Structure | Widths | LUT | FF | DSP | RAMB18 |
|---|---|---|---|---|---|---|
| Mixer to channel | 60-entry cos/sin table (any whole-MHz offset is periodic in 60 samples), complex x table | 12 in, 16 out | 150 | 150 | 2 | 0 |
| Decimate by 3 | polyphase third-band FIR, 67 taps, 45 non-zero, symmetric (DSP pre-adder), 6 clocks per output | 16 in, 18 coeff | 900 | 1.2k | 8 | 0 |
| STF detector | lag-16 product + power on one DSP (6 products in 6 clocks), 48-sample running sums (SRL), \|c\|^2 > thr^2 p^2 on a second DSP, hold counter | 26-bit sums | 500 | 400 | 2 | 0 |
| Sample buffer | 1024 x 32, circular: acquisition may lag the air by 51 us | 32 | 50 | 30 | 0 | 2 |
| CFO estimate + rotator | serial CORDIC vectoring on the STF/LTF sums once per frame; 24-bit NCO + TunableDdc's quarter-wave table + complex multiply | 16 | 450 | 400 | 1 | 1 |
| LTF timing | correlation with the sign-quantised LTF (adds only, ~1 dB loss) over the buffered search window, 4 positions per clock, peak of xc[i] + xc[i+64] | 22-bit acc | 600 | 500 | 0 | 0 |
| FFT64 | iterative in-place radix-2, one butterfly per clock = 192 of the 480 clocks per symbol, ping-pong RAM, twiddle ROM | 18 internal, block exponent | 900 | 700 | 4 | 2 |
| Channel estimate + equaliser | H = (Y1 + Y2) L with L = +-1 (no multiply); no divider: soft = Re{Y conj(H)}, the same \|H\|^2-weighted metric as the model; pilot phase by CORDIC + rotate; decision-directed accumulate for FCS-ok frames | 18 | 800 | 700 | 2 | 1 |
| Demap + deinterleave | 4-bit soft, 48-entry permutation ROM | | 200 | 250 | 0 | 0 |
| Viterbi | K=7, 64 states, 4 ACS per clock (16 clocks per bit; 6 Mbit/s needs <= 20), 10-bit metrics, 64-deep traceback, 3/4 depuncture | 4-bit soft | 800 | 900 | 0 | 1 |
| SIG / HT-SIG / descrambler / CRC-32 / re-encoder | parity, QBPSK test + CRC-8, seed from SERVICE bits 0-6, FCS over whole 6/9 Mbit/s frames, re-encode for decision-directed | | 450 | 350 | 0 | 0 |
| Record formatter + FIFO | words below, 128-word FIFO to the host design's word output | 32 | 300 | 200 | 0 | 1 |
| Control FSM | detect, acquire, SIG, data, emit; one frame at a time | | 400 | 300 | 0 | 0 |
| **Total** | | | **~6.5k** | **~6.1k** | **~19** | **~8** |

That is about 3% of the XC7K325T's LUTs and 2% of its DSPs.

- **The decimator.** A CIC cannot do this decimation: the band edge (8.3 MHz) is 83% of the output Nyquist, where
  a /3 CIC droops several dB and rejects aliases by only 10-20 dB. Halfbands only divide by 2. The third-band FIR is
  the /3 analogue of a halfband. 61 taps reach only -48.5 dB, so the model uses 67 taps, which give -59.5 dB and
  keep the group delay divisible by 3.
- **The FFT.** The iterative FFT has 2.5x margin for the LTF pair, SIGNAL and up to ~30 BPSK data symbols per frame.
  A streaming R2^2SDF (~1.5k LUT, 6-8 DSP) is only needed if every data symbol of every frame must be processed.
- **Deliberately left out:** payloads beyond 6/9 Mbit/s, HT-LTF/HE-LTF per-stream CSI, AGC, and DSSS. DSSS stays on
  the host for now. A gateware version would average the SYNC symbols coherently, with the signs known from the
  fixed scrambler seed, then correlate with a 60-tap complex filter: ~2 DSP, 1 RAMB18, ~1.5k LUT.

## Gateware vs model

WifiCsi is deprecated (removal in 0.2.0): `WifiApRx(csi=True)` sends the same records from the access point
receiver's estimate (APRX_NOTES.md "Channel-state reports", with the comparison against this receiver). The record
format, the record gate and the rate limiter below stay; so do `fixed.py` and the tools.

The receiver exists in Amaranth as `wifirx.py` (WifiCsi = `wififront.py` + `wifiproc.py`). Its arithmetic is
specified bit for bit by `fixed.py`, the
fixed-point model, and every width there is justified in its comments. So the acceptance has two halves:

1. **Gateware = fixed.py**, word for word, on the recorded air (the Verilated receiver, `vcsi/`, run inside a larger
   design with other receivers beside it, 0.1 s chunks from reset with 9 ms of warm-up).
2. **fixed.py = model.py** within a quantisation budget. model.py runs in "gateware mode" on the same samples:
   the NCO's exact offset, the gateware's noise-floor rule and the |H|^2-weighted format test (deviations below).

Records are matched on the LTF position, which is what a record carries, within +-2 samples (20 MS/s).

| | R1, gain 40, 2 s | R2, gain 30, 4 s |
|---|---|---|
| Gateware records identical to fixed.py | **85 / 85** (0 extra, 0 missing) | **143 / 143** (0 extra, 0 missing) |
| L-SIG-ok frames: gateware / model.py | 85 / 84 | 143 / 144 |
| Matched within +-2 samples | 81 | 142 |
| Gateware only (SNR) | 4 (-1.5, -3.0, -5.0, -2.75 dB) | 1 (31.75 dB: see the tie below) |
| model.py only (SNR) | 3 (-2.7, -8.1, -3.9 dB) | 2 (4.8 dB; 31.9 dB = the same tie) |
| LTF position identical on matched frames | 81 / 81 | 142 / 142 |
| L-SIG (rate, length) identical | 81 / 81 | 142 / 142 |
| CSI NMSE vs model.py, frames > 6 dB: median / worst | -56.5 / -53.4 dB | -56.7 / -41.9 dB |
| 12-bit CSI word quantisation floor, median | -62.7 dB | -63.0 dB |
| SNR error, worst | 0.15 dB | 0.16 dB |
| CFO error, worst | 22 Hz | 70 Hz |
| Clip flags (LTF window, frame) identical | 81 / 81, 81 / 81 (68 frames clipped) | 142 / 142, 142 / 142 (101 clipped) |
| Format identical | 81 / 81 (64 legacy, 17 HT) | 142 / 142 (110 legacy, 32 HT) |
| FCS ok: gateware / model.py; PSDU bytes 0-23 equal | 41 / 42; 41 / 41 | 78 / 78; 78 / 78 |

- **The unmatched frames** are noise that passes L-SIG parity: every one below 0 dB SNR, except the 4.8 dB frame
  model.py decodes and fixed.py does not, and one strong frame.
- **The strong frame** (R2, 31.9 dB) is a tie. Its timing metric xc[i] + xc[i + 64] has two peaks 3 samples
  apart within 0.004% of each other (a two-path channel). Which one wins depends on where the chunk's detection
  lands. Run from a different start, both models pick the same one.
- **CSI budget.** NMSE against model.py below -40 dB on every frame above 6 dB SNR. The worst frame (-41.9 dB) has
  an SNR of 7.25 dB, so its estimate's own noise is about -7 dB: the fixed-point error is 35 dB under it. The excess
  over the 12-bit word's floor (up to 29 dB on weak frames) comes from the mixer and derotator tables and the
  16-bit sample path, not from the record format.
- **The FCS disagreement** (R1, 26.75 dB) is a 14-byte ACK whose frame is clipped. fixed.py's 8-bit soft values
  lose one bit in the last FCS byte where model.py's floats do not.
- **Synthetic streams** (`test_wifirx.py`, 8 frames each: 6, 9, 24, 54 Mbit/s, HT, HE-like, at 25,
  12, 6 and 3 dB SNR and clipped): gateware = fixed.py word for word in every case, retuned by opcode 0x40 to a
  channel 5 MHz higher, and with the intermediate values (timing, CFO, SNR, every symbol's pilot phase and slope)
  equal on the debug port. fixed.py against model.py there: CSI -58 to -65 dB, SNR within 0.5 dB, CFO within 10 Hz.

### Resources

WifiCsi alone, from the same Verilog as the replay:

| | LUT | FF | DSP | BRAM | Timing |
|---|---|---|---|---|---|
| Yosys `synth_xilinx` (xc7) | 20,709 (146 LUTRAM) | 17,463 | 91 | 14 RAMB36 + 7 RAMB18 | |
| Vivado 2026.1 OOC, xc7k325t-2, placed and routed | 15,811 (517 LUTRAM) | 16,287 | 106 | 17 RAMB36 + 12 RAMB18 = 23 tiles | 120 MHz met, WNS +0.440 ns (Fmax about 127 MHz) |

That is 7.8% of the XC7K325T's LUTs, 13% of its DSPs and 5% of its BRAM.

### What deviates from the plan above, and why

- **More DSP and BRAM than estimated** (106 DSP, 23 tiles against ~19 and ~8). The plan's sign-quantised LTF
  correlator was replaced by a full-precision one: 8 lanes x 4 multipliers = 32 DSP, so that timing is bit-exact
  with model.py's argmax. A 4-lane version would take twice the clocks (about 6,100 a frame) at half the DSPs. The FFT is the existing streaming
  `amaranth_dsp.Fft(64, 17)` (radix 4, 4, 4) rather than a new iterative one: it was already
  bit-exact-modelled and tested. The sample buffer is 8192 x 32 (8 RAMB36), not 1024, so a frame can wait while the
  processor finishes the previous one. The rail RAM holds 2^17 one-bit flags (4 RAMB36) for the clip scans.
- **Noise floor**: the minimum of P over the last 8 complete 16384-sample blocks, with K = 52 (8 P > 52 floor). The
  model's 10th percentile needs a sort. On the air, p10 / min8 = 1.62, so K = 52 is the model's 4 x p10. Detection
  starts 7.4 ms after reset or enable.
- **Format test** is |H|^2-weighted (Re/Im energy of Y conj(H) after the L-SIG phase), not on Y / H, which needs a
  divider. On recording R1 it finds 17 HT-SIGs (all CRC-8-checked) where the published model, with its Y / H
  test, finds 1.
- **SNR** is signed (word 1 bits [7:0], 0.25 dB units), because noise-level L-SIG passes give negative SNRs.
- **CSI** is LTF-only (word 4 field = 2). Decision-directed training over the data symbols is not built.
- **Viterbi** uses 8-bit soft values and 16-bit wrapping metrics (8 butterflies a clock, 5 clocks a trellis step),
  where the plan had 4-bit / 10-bit. The wider soft values were chosen for margin; 4-bit was not measured.

New generic blocks in `amaranth-sdr/packages/amaranth-dsp` (branch `wifi-blocks`): `NcoMix`, `DecimFir`, `Cordic`,
`Viterbi`, each with a numpy golden model and tests.

### Not done

- Decision-directed CSI over the data symbols (field 2 + N), and data decoding beyond 6 and 9 Mbit/s.
- The TA allow-list.
- The results in this section are simulation; the receiver's behaviour on hardware is under "Record gate" below.
- A pysim-level test of the full WifiCsi is impractical (about 10^5 clocks a frame). The whole-receiver tests are
  Verilator only. Each block has its own pysim test against numpy.

## CSI record as packet words

Proposed source 53; sources 40-53 are free, 54-63 taken, 0-39 receiver slots. The word format is
`[31:26] source, [25:24] kind, [23:0] payload`. Each frame that passes L-SIG and the record gate (below) yields one
record:

| # | kind | payload |
|---|---|---|
| 0 | 0 (SOF) | timestamp of the LTF1 window start, 60 MS/s clock, low 24 bits (time base shared with the other sources) |
| 1 | 1 | [23:8] CFO, signed, 20 Hz units (+-655 kHz); [7:0] LTF SNR, 0.25 dB units |
| 2 | 1 | [23:20] RATE bits, [19:8] LENGTH, [7:6] format (legacy / HT / HE / unknown), [5] parity ok, [4] clipped in LTF window, [3] clipped anywhere in the frame, [2:0] channel index |
| 3 | 1 | HT-SIG for format 1: [23:17] MCS, [16] CBW40, [15:14] STBC, [13] SGI, [12] CRC ok; else 0 |
| 4 | 1 | [23:20] CSI block exponent, [19:16] training symbols used (2 = LTF only, else min(15, 2 + N)), [15:0] mean \|H\| as log2 in 8.8 fixed point |
| 5-56 | 1 | H[k], k = -26..26 without 0, in that order: [23:12] I, [11:0] Q, signed 12-bit after the exponent. This is the decision-directed estimate when word 4 says so |
| 57-64 | 1 | only for FCS-ok 6/9 Mbit/s frames: PSDU bytes 0-23, 3 per word (FC, duration, addr1, addr2 = TA, addr3, sequence control) |
| last | 2 (EOF) | [23] FCS ok, [22] header words present, [15:0] PSDU bytes decoded |

- **Size.** At most 66 words (264 bytes) per frame. A busy channel 1 carried ~50 L-SIG-ok frames/s, so this is
  ~3.3k words/s.
- **Telling illuminators apart.** For dedicated illuminator frames and any beacon at 6 Mbit/s, the TA in addr2 is decoded and
  FCS-checked in gateware. The host keys series on TA and sequence number. For frames without a TA (ACK, CTS,
  higher rates) it falls back to the CFO cluster: one radio's frames agree within ~200-700 Hz, while different
  radios differ by kHz (measured: an access point -14 kHz, an ESP32 station +20 kHz, an unidentified strong device -17.6 kHz).
- **Allow-list option.** If many illuminators share a channel, a cfg-loaded TA allow-list (8 entries, like
  SrcMatch) can drop records from unknown transmitters in gateware.

## Record gate, rate limiter and status record

### What the first build did at night

The first FPGA build (Wi-Fi channel 1, LO 2429 MHz, gain 40, at night with the nearby access point on channel 11) sent
330-750 records per minute and
every one was false: SNR -7.8..+1.8 dB, CFO anywhere in +-650 kHz, FCS never ok, parity always ok (L-SIG would not
have passed otherwise), RATE and LENGTH uniform over their ranges, the 52 CSI values flat at the noise level
(mean log2 |H| 8.9 +- 0.2), energy piled at subcarriers -26..-20 (the BLE 37 side). At ~66 words each this took the
host packet FIFO's high-water mark from 1-3 to 28 of 32 and caused a word overflow on the host link.

Reproduced off the hardware two ways, with fixed.py (the gateware's bit-exact model; Verilator agrees word for word,
`test_interferer_false_records_and_gate`):

| input | K 52 | K 64 | K 80 | K 120 | records >= 6 dB |
|---|---|---|---|---|---|
| recording R3 (AP off channel 1), gain 40, 3.9 s: records/min | 462 | 462 | 446 | 416 | 1 of 30 (6.0 dB, CFO -588 kHz) |
| (candidates/s, processed/s at K 52) | 179, 65 | | | | |
| synthetic (`interf.py`: noise + BLE 37, BLE 38, 802.15.4 ch 13), 2 s: records/min | 330 | 330 | 330 | 300 | 0 |

Synthetic, 8 s, K up to the 8-bit maximum: K 52 / 80 / 160 / 255 give 435 / 435 / 330 / 180 records/min (all below
3.5 dB); with the record gate at 6 dB, 0 at every K. Even K = 255 only halves the rate.

Where the candidates come from (evening air, 1 s): the dominant tone of the 400-sample window after each candidate
is at -10 MHz (BLE 37, 2402 MHz) for 52%, +10 MHz (the band edge: BLE 38 at 2426 MHz through the decimator's
transition band) for 22%, the rest scattered (802.15.4 on 2415 MHz among them). A signal much narrower than
1.25 MHz has a lag-16 autocorrelation close to its power, so the STF test |C| > 0.8 P cannot tell it from a short
training field. These bursts are strong: P over the floor at the trigger is 8.6 / 22 / 42 (5th / 50th / 95th
percentile), i.e. 8 P / floor = 69..336, while K is at most 255.

**Why raising K did not lower the rate (and cannot raise it).** The floor is the minimum of P over the last 8 blocks
of 16384 samples (6.6 ms); it does not depend on K, and nothing K does feeds back into it. K only removes candidates
whose 8 P / floor is below K, which here are the weakest few percent. The number of records is set elsewhere:
- every processed candidate blanks the detector output (`busy`): until t + 320 when L-SIG fails, until the end of
  the frame its (garbage) L-SIG describes when it passes (LENGTH up to 4095 at 6 Mbit/s = 5.5 ms). In the evening
  air 179 candidates/s give 65 processed/s; a burst gives a cluster of candidates and only its first survivor runs;
- a garbage L-SIG passes with probability ~1/8 (parity 1/2, legal RATE 1/2, reserved bit 1/2; the terminated
  Viterbi makes the tail zero): 65/s x 0.12 = 7.7 records/s = 462/min, as measured;
- record emission is not the limit: the sum of the garbage frames' blanking is 1% of the time.
So records/min = (bursts/s) x (1/8), nearly independent of K. Removing a candidate can unmask a later one inside its
blanking interval, the only way K could add a record, but on this air the net is still a small decrease. The board's
394 -> 689 -> 752 per minute at K 52 / 64 / 80 were different minutes of BLE traffic (phones and the TV advertise
in bursts), not K.

### The gate (CMD_WIFI field 4)

A frame that passed L-SIG is sent only if

    (parity ok AND RATE one of the 8 legal values AND LENGTH >= 14 AND LTF SNR >= min_snr) OR FCS ok

with min_snr signed 8-bit in the record's 0.25 dB units; reset 24 (6 dB); 0 turns the gate off (records as without it).
Parity and RATE are already part of "L-SIG ok"; LENGTH 14 is the shortest MPDU (ACK/CTS). The test sits after the
clip-flag scans, so the processor's timing and `busy` blanking are unchanged and every record above the gate is the
record the ungated build would have sent. FCS-ok frames always pass (an FCS-checked frame below 6 dB is real).
`fixed.gate_pass`, `wifiproc` state RECG.

| air file (replay chunking, 0.1 s from reset) | L-SIG ok | sent with the gate | below the gate |
|---|---|---|---|
| R1, gain 40, 2 s | 85 | 76 | 9, at -6.25, -5, -4.25, -3, -2.75, -2.5, -2, -1.5, -1 dB |
| R2, gain 30, 4 s | 143 | 143 | 0 (one 5.0 dB, 28-byte frame is kept: FCS ok) |

The nine are the "noise that passes L-SIG parity" of "Gateware vs model" above.

### The CFO gate (CMD_WIFI field 6)

The SNR-gated build overnight on hardware (gate at 6 dB): 299 records in 7 h, 8 with FCS ok; the rest were false
candidates that cleared 6 dB, e.g. the morning's last at 8.25 dB and CFO +497 kHz. A real 802.11 transmitter is
within +-20 ppm of its channel (+-48 kHz at 2.4 GHz against an exact receiver; +-97 kHz between two radios at the
limit; the access points measured were at about +-15 kHz, the receiver's own clock adds a few kHz). A false candidate
(a narrowband BLE / 802.15.4 burst, for example from a transmitter sharing the radio, through the decimator skirt) has a CFO set by where the burst's
energy sits, anywhere in the record's +-655 kHz. So the gate gained a second half:

    sent  =  (SNR half AND |CFO| <= max_cfo)  OR  FCS ok

max_cfo is unsigned 8-bit in **2.56 kHz** units, i.e. 128 of the record's 20 Hz CFO units, so the hardware test is
`|cfo20| <= max_cfo << 7` (a shift, no multiplier) and 255 = 652.8 kHz covers the whole CFO word. Reset 49 =
125.44 kHz; 0 = off. Each half has its own off value (field 4 = 0 still turns the SNR half and the LENGTH / RATE
plausibility off, as before). The CFO is the record's own (word 1, the fine estimate, the same `cfo20` with the
same sign as wifiproc state CFO20); only its magnitude is used, so the sign convention cannot matter. A frame the
SNR half stops counts as `gated`; one that passes the SNR half and is stopped only by the CFO half counts as
`cfo_gated` (status index 5), so the two are disjoint and `cfo_gated` is exactly what the CFO half removes on top of
the SNR half. FCS-ok frames always pass. The test sits in state RECG next to the SNR test, before the limiter, so
timing, `busy` blanking and every record that passes are unchanged. `fixed.gate_drop` / `snr_pass` / `cfo_pass`.

Air files (fixed.py; every L-SIG-ok record, then each gate setting applied):

| air file | L-SIG ok | gate off | SNR 6 dB only | CFO 125 kHz only | both (reset) | of which CFO-gated |
|---|---|---|---|---|---|---|
| R1, gain 40, 2 s | 85 | 85 | 76 | 80 | 76 | 0 |
| R2, gain 30, 4 s | 143 | 143 | 143 | 143 | 143 | 0 |
| R3, AP off channel 1, gain 40, 3.9 s (no Wi-Fi on ch 1) | 34 | 34 | 1 | 8 | **0** | 1 (6.0 dB, -588 kHz) |

Every record that passed the SNR gate on the first two files has |CFO| <= 20 kHz (FCS-ok ones <= 20 kHz), so the
CFO half at 125 kHz costs no real frame; the 9 noise records of R1 sit at 16-330 kHz (5 of them above
125 kHz). The gateware agrees word for word (the Verilated receiver, reset gate: 76 / 76 and 143 / 143 records
identical, 0 extra, 0 missing, 0 CFO-gated; R3 with `--min-snr 0`: 8 / 8 identical, 26 CFO-gated at
144-588 kHz). On R3, where channel 1 carries nothing real, the CFO half alone removes 26 of 34 false
records (median |CFO| 184 kHz) and with the SNR half the last one goes. A 100 kHz limit changes none of these counts.

Synthetic interferers (`python -m amaranth_wifi.interf --secs 8 --k 52 --min-snr 0,3,6 --max-cfo 0,100,125`; L-SIG-ok
false candidates per type / SNR-gated / CFO-gated / sent, over 8 s):

| gate | BLE 37 | 802.15.4 ch 13 | records/min |
|---|---|---|---|
| off | 45 / 0 / 0 / 45 | 13 / 0 / 0 / 13 | 435 |
| CFO 125 kHz only | 45 / 0 / 32 / 13 | 13 / 0 / 9 / 4 | 128 |
| CFO 100 kHz only | 45 / 0 / 39 / 6 | 13 / 0 / 9 / 4 | 75 |
| SNR 3 dB only | 45 / 45 / 0 / 0 | 13 / 11 / 0 / 2 | 15 |
| SNR 3 dB + CFO 125 kHz | 45 / 45 / 0 / 0 | 13 / 11 / 1 / 1 | 8 |
| SNR 6 dB (+ any CFO) | 45 / 45 / 0 / 0 | 13 / 13 / 0 / 0 | 0 |

(BLE 38 produced no L-SIG-ok candidate in 8 s of synthetic air.) Median |CFO| of the false candidates 216 kHz, 83%
above 100 kHz, 71% above 125 kHz. The synthetic bursts never reach 6 dB, so here the CFO half adds nothing on top
of the SNR half; on the board it does (299 records in 7 h above 6 dB, the morning's at +497 kHz). What the board's
overnight false records look like in CFO is the measurement to take on the next image: `wifi` status
`gateware.cfo_gated` against `gated`.

### The rate limiter (CMD_WIFI field 5)

At most N records per window of 2^W samples (20 MS/s), N = [7:0] (0 = off), W = [12:8] (max 23); reset N 16,
W 20: 16 per 52.4 ms = 305 records/s = ~20k words/s at most, whatever the gate lets through. The window is taken from
the record's own LTF position (t_ltf, 24-bit, `t_ltf >> W`), not from when the record leaves, so the limiter is
deterministic and in fixed.py (`fixed.Limiter`); records past N in a window are dropped and counted. The busiest
2^20 window on the two air files held 12 records, so the reset value never cuts real traffic seen so far; dedicated
illuminators at 100/s plus access points fit. (64 per 65536 samples would be 19.5k records/s; for ~20/s use N 1,
W 20.)

### Status record

The record stream is WifiCsi's only output and WifiCsi had no stat path (its ovf / cand_drops / frames counters were
not wired anywhere), so the counters travel in-band: every 2^20 samples (52.4 ms) the processor, when idle (never
inside a record), writes six kind-3 words, [23:21] index, [15:0] a 16-bit counter from reset (wrapping):
0 gated (SNR half), 1 limited, 2 ovf (frames lost to the 8192-sample buffer), 3 candidates dropped by a full
candidate FIFO, 4 L-SIG decodes, 5 cfo_gated (CFO half, added with field 6; builds before it send 0-4 only).
114 words/s. Kind 3 was unused on source 53 and old host code ignores it outside a record.
A host decoder should hold a record complete at index 4 until the next word shows whether index 5 follows, so both
layouts decode. Status timing is not
modelled in fixed.py (it depends on the processor's latency); the tests check the counters, not the position.

### Cost

Yosys `synth_xilinx` of WifiCsi alone, before / after: LUT 20,744 / 20,946 (+202), FF 17,463 / 17,555 (+92),
DSP 91 / 91, BRAM 14 RAMB36 + 7 RAMB18 unchanged. Tests: `pytest tests -q` (Verilator: reset-value gate on the
synthetic streams, gate off on the 3 and 6 dB ones, `test_record_gate_limiter_and_status`,
`test_interferer_false_records_and_gate`). The air replays were not re-run on the gateware; the counts above are
fixed.py.

CFO gate (field 6), same synthesis before / after (Yosys 0.72): LUT 21,071 / 21,149 (+78), FF 17,613 / 17,637
(+24: the 8-bit limit and the 16-bit cfo_gated counter), DSP 91 and BRAM unchanged. Tests: `test_cfo_gate_and_status`
(field 6 between the frames' CFOs: CFO-gated frames, FCS-ok override, status index 5, field 6 = 0) and the CFO step
of `test_interferer_false_records_and_gate`; the reset-value tests now run with the CFO half at 125.44 kHz.

## Transmitter model

`txmodel.py` is a numpy OFDM transmitter for all eight legacy rates, written from clause 17, with the MPDU
builders an access point needs (clause 9): beacon, probe response, authentication (open system,
transaction 2), association response, ACK, plus null data, data and a generic management header. `test_txmodel.py`
holds 33 tests (~3 s). `ofdmdemod.py` is an all-rate decoder for loopback (model.Receiver's acquisition plus a
max-log QAM demapper). `txsweep.py` is the AWGN packet-error sweep below.

- **API.** `ofdm_frame(psdu, rate_mbps, fs=20e6 | 60e6, scrambler_init=0x5D, window=False)` returns complex64,
  400 + 80 N_SYM samples at 20 MS/s (+1 when windowed). The stages are separate functions (`signal_bits`,
  `data_bits`, `scramble_data`, `encode_data`, `map_symbols`, `ofdm_symbol`, `assemble`), which is how the tests
  check each Annex table. `txtime_us`, `ack_duration_us`, `to_60msps`, `psd_dbr`, `mask_margin_db`.
- **Scale.** x = ifft(X) with numpy's 1/64, the Annex's own scale: RMS 0.1128 (per axis 0.0798) for every field
  (STF, LTF, SIGNAL and DATA have equal mean power).
- **Windowing** (`window=True`) is the Annex's: T_TR = 100 ns at 20 MS/s means each field is extended by one
  sample of its periodic waveform, its first and last samples weigh 0.5, and fields overlap by one sample.
  Default off. At 60 MS/s it changes the spectrum by under 2 dB (the x3 filter dominates).

### Verified against the standard

The Annex example frame (36 Mbit/s, 100 octets, scrambler state 1011101) is IEEE Std 802.11-2024 Annex I.1
(Example 1, BCC encoding; the same frame first appeared as 802.11a-1999 Annex G). The numbers of its Tables I-1
to I-30 are in `annex_i1.json`, regenerated from the 2024 Annex I text by `annex_extract.py`. The transmitter
reproduces every one of them:

| Table | Content | Result |
|---|---|---|
| I-1 | the 100-octet PSDU; its last four octets are the CRC-32 of the first 96 (67 33 21 B6) | exact; `fcs()` agrees |
| I-2, I-5 | STF and LTF spectra | within table rounding (<= 0.0005 per axis) |
| I-3, I-4, I-6 | STF one period; STF and LTF fields, windowed (161 samples each) | within rounding |
| I-7, I-8, I-9 | SIGNAL bits; coded; interleaved | bit exact |
| I-11, I-12 | SIGNAL spectrum with pilots; SIGNAL time samples (81) | exact; within rounding |
| I-13 | all 864 DATA bits (SERVICE, LSB-first octets, tail, 42 pad bits) | bit exact |
| I-14 | the 127-bit scrambling sequence | bit exact |
| I-15 | all 864 scrambled bits (tail re-zeroed) | bit exact |
| I-16 | all 1152 coded bits (rate 3/4 puncturing) | bit exact |
| I-17, I-18 | the interleaver's two permutations (N_CBPS 192) | exact |
| I-19 | interleaved bits of the first DATA symbol (16-QAM) | bit exact |
| I-20 | first DATA symbol spectrum with pilots | within rounding |
| I-21 | pilot polarity of the SIGNAL symbol and six DATA symbols | exact |
| I-22 to I-30 | the entire PPDU, all 881 samples | within rounding |

The checks are in the `test_annex_*` tests. Also checked: scrambler output from the all-ones state against clause
17.3.5.5 (0000 1110 1111 0010 ...), unit energy and Gray neighbours for all four constellations, and sample-exact
agreement with `model.tx_frame` (the receiver's older test encoder) at all eight rates.

**Scrambler naming.** The 2024 text gives the example's TXVECTOR SCRAMBLER_INITIAL_VALUE as 54: that is the
first seven bits of the scrambling sequence (0110110, Table I-14), produced from the register state 1011101
(x7..x1 = 0x5D) that the model takes as `scrambler_init`.

**The Annex frame's FCS.** The 1999 Annex G PSDU ended in da 57 99 ed, which is not the CRC-32 of its first 96
octets. The 2024 Table I-1 prints the correct CRC, 67 33 21 B6, and the later tables (I-13 to I-16, and the
last DATA symbol in I-30) follow from it. The modulator sends any PSDU as given; the MPDU builders compute the CRC.

**Earlier draft.** IEEE 802.11-99/107 (April 1999, "Annex E proposed text", public on ieee802.org) is the draft
of this example. It differs from the final standard in three places: octets serialised MSB first, the SIGNAL
field with LENGTH before RATE, and other STF values. Its later stages (scrambler, coder, interleaver, 16-QAM)
agree with ours when fed its own bits. Use the final tables, not the draft.

### MPDU builders (access point)

- **Beacon** (clause 9.3.3.3). Timestamp, beacon interval 100 TU, then Capability: ESS, short slot, no privacy.
  Elements in the order of the body table:
  - SSID (element ID 0).
  - Supported Rates (1): the eight OFDM rates, with 6 Mbit/s basic. The octets are 8C 12 18 24 30 48 60 6C.
  - DSSS Parameter Set (3): the channel, which is an argument.
  - TIM (5): minimal, `05 04 00 01 00 00`.
  - ERP (42): flags 0. An ERP AP in 2.4 GHz sends this element.
  - Extended Supported Rates (50) is added only when more than 8 rates are given.
- **Probe response.** The beacon body without the TIM, which the probe response body does not carry.
- **Authentication.** Open system (algorithm 0), transaction 2, status 0.
- **Association response.** Capability, status, the AID with both MSBs set (AID 1 is sent as 0xC001),
  Supported Rates, ERP.
- **Duration.** Unicast frames carry SIFS + ACK: 10 + 44 + 6 = 60 us for ERP-OFDM in 2.4 GHz. That is aSIFSTime
  10 us, the ACK at 6 Mbit/s, and the 6 us signal extension.
- **Tests.** The test suite parses a built beacon field by field with its own parser. A beacon sent through the
  PHY at 6 Mbit/s also decodes in model.Receiver to the SSID, channel, interval, timestamp and sequence number.
- **Rates in 2.4 GHz.** Advertising OFDM rates only (no 1/2/5.5/11) makes the network "g-only". Current clients
  join such networks, but a station that cannot do OFDM is shut out. The DSSS receive and ACK path
  (DSSS_NOTES.md) lets an AP answer DSSS management frames anyway.

### Loopback and AWGN sensitivity

The loopback chain is ofdm_frame, then delay, CFO, multipath and noise, then model.Receiver's acquisition (STF
detection, CFO, LTF timing, channel estimate, L-SIG), then the data path. model.Receiver decodes DATA itself only
at 6 and 9 Mbit/s (BPSK soft values). For 12-54 Mbit/s, `ofdmdemod.py` adds a max-log demapper in front of the
receiver's own deinterleaver, Viterbi and descrambler. All eight rates return the PSDU with a correct FCS (the
`test_loopback_*` tests: 4-tap channel, -80 kHz CFO, 32 dB). The same holds at 60 MS/s through
`model.channelise` with the frame at -17 MHz (Wi-Fi channel 1 seen from LO 2429).

The packet-error sweep (`python -m amaranth_wifi.txsweep`) used these settings:

- 1000-octet PSDUs and 200 frames per 1 dB step, with the 90% point interpolated.
- Random CFO within +-100 kHz, random scrambler seed and random start.
- SNR is frame power over noise power in the whole 20 MS/s band. The SNR over the 52 used subcarriers is 0.9 dB
  higher.

| Rate | Receiver as is: 90% FCS pass | Receiver with det_thr 0.4, pwr_k 1.5, no slope fit | Standard-implied (Table 17-18 sensitivity + 174 - 73 - NF 10 - margin 5) |
|---|---|---|---|
| 6 Mbit/s | 7.5 dB | 3.7 dB | 4 dB |
| 9 Mbit/s | 7.3 dB | 4.6 dB | 5 dB |
| 12 Mbit/s | 8.0 dB | 6.8 dB | 7 dB |
| 18 Mbit/s | 9.9 dB | 8.8 dB | 9 dB |
| 24 Mbit/s | 12.1 dB | 11.3 dB | 12 dB |
| 36 Mbit/s | 15.4 dB | 14.7 dB | 16 dB |
| 48 Mbit/s | 19.4 dB | 18.7 dB | 20 dB |
| 54 Mbit/s | 20.9 dB | 20.0 dB | 21 dB |

- **The middle column is the data path's own limit.** At 6 and 9 Mbit/s model.Receiver as published is limited
  by acquisition, not by decoding, for three reasons:
  - Its STF threshold |c|/p > 0.8 needs about 6 dB SNR by itself, since |c|/p is about SNR/(SNR+1).
  - Its power gate (4 x floor) needs 4.8 dB.
  - Its per-symbol pilot slope fit, with only four pilots, costs about 1.5 dB at 4-5 dB SNR (6 Mbit/s at 4 dB:
    33% pass with the fit, 98% without).

  The slope fit also costs 0.7-1.1 dB at every higher rate. A frame with no timing drift does not need it; a
  real one does (two +-20 ppm clocks drift by up to 1.6 samples over a 1500-octet 6 Mbit/s frame), so
  the cure is averaging the slope over symbols, not dropping it.
- **Against the standard.** The middle column sits 0.3-1.3 dB below the SNR that the standard's minimum
  sensitivity implies at every rate. The implied figure assumes a 10 dB noise figure and keeps 5 dB of
  implementation margin, so this model leaves little of that margin for real impairments (phase noise, I/Q
  imbalance, multipath). The rate-to-rate steps are 0.9, 2.1, 2.1, 2.5, 3.4, 4.0 and 1.3 dB from 6 up to 54. They
  have the expected shape for soft-decision BCC over BPSK...64-QAM. No published AWGN table was at hand to
  quote exact textbook values.
- **Reproduce.** `python -m amaranth_wifi.txsweep --frames 200` gives the first column. Add
  `--det-thr 0.4 --pwr-k 1.5 --no-slope` for the second. Each run takes about 6 minutes on 16 cores.

### 60 MS/s and the spectral mask

`to_60msps` zero-stuffs by 3 and filters with a 67-tap third-band Kaiser lowpass (`INTERP_H`, gain 3). The centre
tap is 1 and every third tap from it is 0, so output sample 3m equals input sample m exactly. Ripple to 8.3 MHz is
0.014 dB and rejection beyond 11.7 MHz (the first image edge) is 59.5 dB. RMS is unchanged and the peak grows by
0.3 dB.

Mask check (clause 17.3.9.3): 0 dBr to +-9 MHz, -20 dBr at 11, -28 at 20, -40 at 30 MHz and beyond, 100 kHz
resolution bandwidth, relative to the peak density.

- **Method.** `psd_dbr` uses a Hann periodogram with 100 kHz noise bandwidth, averaged. A mix of 6/24/54 Mbit/s
  frames at 60 MS/s passes with 16.4 dB margin (rectangular) and 18.1 dB (windowed).
- **Measured levels.** -26.5 dBr at 10 MHz, -42 at 11, -66 at 12, -87 at 20 MHz. The tightest point is 10 MHz,
  where the mask is -10 dBr.
- **What this does not cover.** It is the digital signal only. On hardware the DAC, the TX filters and the PA
  decide the real mask. The PA's compression of OFDM peaks is the likely failure, not the digital spectrum. The
  real check is a capture of the transmission with a second receiver.

### For the gateware step

- **Scale and DAC words.** The AD9361 takes 12-bit samples. Per-axis peak-to-RMS at 60 MS/s is 3.9 at the 99.99th
  percentile (54 Mbit/s, 20 x 1000-octet frames); complex crest is 6.5 / 8.3 / 9.6 dB at p99 / p99.9 / p99.99.
  Quantised to 12 bits and clipped at full scale, setting the per-axis RMS gives:

  | Per-axis RMS (codes) | Back-off | Signal-to-distortion | Clipped samples |
  |---|---|---|---|
  | 819 | 8 dB | 26.7 dB | 2.3% |
  | 682 | 9.5 dB | 34.4 dB | 0.5% |
  | **512** | **12 dB** | **54.6 dB** | **1.3e-4** |
  | 455 | 13 dB | 63.8 dB | 5e-6 |
  | 341 | 15.6 dB | 61.4 dB | 0 |

  Recommendation: per-axis RMS of about 512 codes (12 dB back-off). It is 30 dB clear of the 54 Mbit/s EVM limit
  (-25 dB, clause 17.3.9.7) and costs almost nothing in output power. In Annex units that is x 6431 (about
  2^12.65). With an unnormalised 64-point IFFT (no 1/64), a constellation unit of about 100 codes per carrier gives
  the same level: 512 / sqrt(26).
- **IFFT and preamble.** The constellation points are at most 7 sqrt(2)/sqrt(42) = 1.53 (64-QAM corner) and the
  STF carriers sqrt(13/6) sqrt(2) = 2.08. The STF is the largest frequency-domain value, but the fields have equal
  time-domain power, so one scale fits all. No separate preamble gain is needed: per axis, the STF peaks at 1.8x
  its RMS and the LTF at 2.0x, against 3.9x for the data symbols. Widths: a 12-bit-in, 16-bit-internal streaming
  IFFT gives far more than the 55 dB above. A ROM for STF and LTF (or an IFFT of fixed spectra) is simplest.
- **20 to 60 MS/s.** `amaranth_dsp.interp.Interp` (ratios 1/4/8/16/30/60) has no x3, and a /3 CIC droops several dB at the 8.3 MHz edge. A third-band FIR, the transmit twin of `DecimFir` /
  `model.DECIM_H` with the same 67 taps, 45 non-zero and symmetric, is the matching block. Interpolating needs
  roughly the same DSP count as the decimator (about 8).
- **Timing.** ERP-OFDM aSIFSTime is 10 us plus the 6 us signal extension, so an ACK must start 16 us after the
  last OFDM symbol of the frame it answers. A host round trip (about 100 us over USB) cannot meet that.
  The ACK, and CTS if used, must be generated in gateware from the received frame's TA. The ACK's FCS depends
  only on the RA (and a zero Duration), so it can be computed on the fly with a CRC-32 over 10 octets, or the
  whole ACK waveform can come from a 14-octet encoder.
  Beacons and management responses can come from the host as PSDUs to a gateware modulator. The beacon
  timestamp must then be written at transmit time (TSF counter in gateware, inserted at octets 24-31 with
  the FCS recomputed), or the beacon must be built late.
- **Scrambler seed.** Clause 17.3.5.5 asks for a pseudorandom nonzero initial state per frame. A free-running
  7-bit LFSR is enough.

### Receiver-model findings (model.py not changed)

1. **Sensitivity limits.** The detection settings (0.8 metric, 4x power gate) and the four-pilot slope fit cost
   3.8 dB at 6 Mbit/s and 2.7 dB at 9; the slope fit alone costs 0.7-1.1 dB at 12-54 (above). The gateware copies these choices (fixed.py, K = 52), so the same
   holds in gateware. That is fine for sensing, but an AP should hear a weak client at 6 Mbit/s down to about
   4 dB.
2. **Noise floor.** `Receiver.detect` takes its noise floor from the 10th percentile of the window's power. When
   a frame covers more than about 90% of the buffer (a 1000-octet frame at 6 Mbit/s with a few hundred samples
   of margin), the floor lands inside the frame and nothing is detected. Found in the sweep; `ofdmdemod.decode`
   takes `noise_var` to work around it.
3. **No disagreement on conventions.** Scrambler state, puncturing patterns, interleaver, Gray maps, pilot
   polarity and their indexing (p0 for SIGNAL, p(n+1) for DATA symbol n), SIGNAL bit order, LSB-first octets and
   the IFFT scale in model.py all agree with the Annex tables and with txmodel.
4. **The FCS claim** in "Validation of the model" (Annex FCS = 67 33 21 b6) is unverified; see above.

## Transmitter gateware

`wifitx.py` is the gateware transmitter: `WifiTx`, all eight legacy rates, 20 MS/s OFDM interpolated to the
60 MS/s DAC rate. `test_wifitx.py` holds 35 tests (pysim, about 100 s). `wifitx_sim.py` is the simulation driver,
and `python -m amaranth_wifi.wifitx OUTDIR 1 2` runs the Yosys estimate. How it is wired into a design (DAC mux, arbitration
with other transmitters, host interface) is up to that design; `ap.py` shows one way.

### Structure

| Stage | What it does | Notes |
|---|---|---|
| Arm | Latches rate, LENGTH, mode (generic / add FCS / beacon TSF / ACK), and immediate or `start_at` T | Arming window: T - now in [8, 2^23) samples, else LATE |
| A | One data bit per clock: SIGNAL bits, or SERVICE + PSDU + FCS + tail + pad. Then the scrambler, the K=7 encoder, puncturing (1-2 coded bits per clock) and writes into an interleaver bank (2 banks) | 216 bits per symbol at 54 Mbit/s fits the 240 clocks of a 60 MHz clock |
| B | Reads the 64 bins in natural order on the Fft's 64-clock grid. Data: Gray PAM x K_MOD. Pilots: base sign x p_n. Feeds the Fft as an IFFT (re/im swapped in and out) | 3 pipeline stages |
| C | Fft(64, 16) output (unnormalised, 22 bits) goes to a symbol RAM | 4 banks |
| Generator | STF (16-sample ROM period, 160) and LTF (64-sample ROM, 160) from a ROM, then CP + 64 for each symbol from the RAM. Scales by `scale`, rounds and saturates to 14 bits, into an 8-deep FIFO | |
| Interp3 | x3 third-band interpolator, pulled every third strobe | |
| NcoMix | Optional shift to the AP channel; otherwise bypassed through an equal 5-clock delay | |
| Output | 12-bit I/Q, `o_stb`, `tx_active` | |

Details:

- **Interleaver.** The interleaver bank is a 16 x 18-bit array: row = k mod 16, column = k div 16. A subcarrier's
  bits are then one row, at column offset (d mod 3) x N_BPSC, rotated by row mod s inside each s-group. The
  derivation is in the code; it is clause 17.3.5.7 inverted. Encoding never needs a division: the last symbol is
  the one whose bits reach 22 + 8 LENGTH.
- **Interp3.** out[3m] = x[m]. out[3m+1] and out[3m+2] use the phase-1 and phase-2 taps, which are the same set
  reversed. They are computed as S = out1 + out2 and D = out1 - out2, with 11 symmetric products each, so 22
  multiplies per input per axis instead of 44. The MAC follows DecimFir's pattern: lanes = ceil(11 / 3P) per sum
  per axis, so 8 DSP at 120 MHz and 16 at 60 MHz. A result queue absorbs the MAC latency whatever the strobe
  spacing.
- **Nothing is prepared before the start strobe.** The preamble comes from ROM, and stages A-C run during its 16 us.
  The data path starts at the start strobe, which is also when the seed and the TSF are latched.

### What matches the model, and how exactly

1. **Integer model vs txmodel.** `golden_s20` / `golden_s60` are the bit-exact integer models.
   - They take their bits from txmodel's own `signal_coded`, `scramble_data` and `encode_data`.
   - The constellation is quantised at U = 2^13 (BPSK +-8192, QPSK +-5793, 16-QAM {1, 3}/sqrt10, 64-QAM
     {1, 3, 5, 7}/sqrt42), and the IFFT is `fft_golden`.
   - Against round(txmodel.ofdm_frame x gain), every sample of the 20 MS/s stream is within 1 LSB at all eight
     rates. Between 0.5% and 4% of samples differ by one, depending on rate.
   - The integer interpolator is within 1 LSB of `txmodel.to_60msps`.
2. **Gateware vs integer model.** These are bit exact, sample for sample:
   - The gateware's 20 MS/s stream (`s20_*`) equals `golden_s20`, and its 60 MS/s output equals `golden_s60`.
   - Checked at all eight rates with a 60 MHz clock (period 1), at 6 and 36 Mbit/s with a 120 MHz clock (period 2),
     with the NCO bypassed and on (-17 MHz), and for a 700-octet 54 Mbit/s frame at period 1 (the throughput worst
     case: no underrun).
   - Also checked: a 1-octet PSDU, the free-running seed (reported in `seed_used`), and the generic path with the
     FCS added in gateware.
   - `tx_active` is high on every non-zero output sample.
3. **Decode.** The 60 MS/s output, shifted to Wi-Fi channel 1 by WifiTx's own NCO, goes through
   `model.channelise(-17 MHz)` and `ofdmdemod.decode`. At 6, 24 and 54 Mbit/s it returns the same PSDU with a
   good FCS.
4. **ACK path.** The ACK is built from `ack_ra` (48 bits, first octet in bits 7:0) and `ack_dur`, with the FCS
   computed in gateware and no byte stream. It is bit exact against `txmodel.ack_frame(ra, dur)` at 6 Mbit/s, and
   it decodes with a good FCS.
5. **Beacon timestamp.** The stream carries the MPDU without its FCS, including 8 placeholder octets.
   - WifiTx replaces octets 24-31 with tsf + TSF_SYM_US[rate] + tsf_adj, latched at the start strobe, and
     computes the CRC-32 over the modified octets.
   - TSF_SYM_US is the air time of the DATA symbol that carries the first Timestamp bit: 52, 40, 36, 28, 28, 24,
     24, 20 us for 6..54 Mbit/s.
   - The result is bit exact against `with_fcs(insert_tsf(...))` at 6 and 54 Mbit/s. model.Receiver reads back the
     inserted timestamp and the SSID with a good FCS.
6. **Timing and control.** Tested:
   - A timed start fires exactly at now == T.
   - Late arming gives LATE, and cancel before the start gives CANCELLED.
   - An arm during a frame is REFUSED and the frame stays intact.
   - A byte stream too slow for 54 Mbit/s gives UNDERRUN.

Not implemented, on purpose:

- **Symbol windowing** (T_TR = 100 ns). It is off by default in txmodel, and the digital mask passes with 16 dB of
  margin without it.
- **The 6 us signal extension.** The transmitter is silent then, so this is MAC timing.

### Latency

Measured in pysim. Clocks are counted from the `arm` pulse of an immediate ACK; "x[0]" is the output sample equal to
the frame's first 20 MS/s sample.

| Clock | arm -> start strobe | arm -> first frame-carrying output (`tx_active`) | arm -> x[0] on o_i/o_q |
|---|---|---|---|
| 60 MHz (period 1) | 6 clocks | 24 clocks (0.40 us) | 57 clocks (0.95 us) |
| 120 MHz (period 2) | 6 clocks | 30 clocks (0.25 us) | 96 clocks (0.80 us) |

- **Constant part.** For a timed start (the SIFS timer's use), x[0] leaves 3 (K + 11) strobes + 6 clocks after the
  start strobe. K = 4 at period 1 and 3 at period 2, so that is 45 samples + 6 clocks, or 42 samples + 6 clocks.
  `WifiTx.lat_x0` and `OUT_LAT` hold these numbers.
- **Where the time goes.** Almost all of it is the third-band filter's group delay: 11 input samples = 33 output
  samples = 0.55 us.
- **Against the budget.** The rest of the radio (AD9361 TX path) is outside these figures; on one AD9361 board
  the whole radio round trip measured 1.45 us. Against the 16 us SIFS + extension budget this is small.
- **Making it shorter.** A shorter interpolator would cut the delay, at the cost of mask margin (the 67-tap filter
  rejects the images by 59.5 dB, and the mask needs about 40).

### Resources (Yosys synth_xilinx, xc7, out of context; LUT +-30%, DSP and RAMB should hold)

| Block | LUT | FF | SRL | DSP48 | RAMB36 / 18 |
|---|---|---|---|---|---|
| WifiTx at 120 MHz (period 2), total | 7.9k | 6.3k | 492 | 22 | 2 / 1 |
| of which Fft(64, 16) | 1.9k | 1.9k | 492 | 8 | 1 / 0 |
| of which Interp3 (period 2) | 2.4k | 2.2k | 0 | 8 | 0 / 0 |
| of which stages A-C, generator, FIFO | 3.1k | 1.7k | 0 | 2 | 1 / 0 |
| of which NcoMix | 0.2k | 0.1k | 0 | 4 | 0 / 1 |
| of which top FSM, TSF adder, bypass delay | 0.3k | 0.35k | 0 | 0 | 0 / 0 |
| WifiTx at 60 MHz (period 1), total | 8.3k | 6.6k | 492 | 30 | 2 / 1 |

- **What it costs.** A full design at 82.8k LUT / 240 DSP / 233 BRAM of the XC7K325T's 203.8k / 840 / 445 had room for it.
- **Easy savings, if needed:**
  - Interp3's result queue is 8 x 72 bits of FFs (576 FF plus their muxes); K + 1 entries in LUTRAM would do.
  - The interleaver banks are 576 FFs with decoded writes.
  - The NCO could be dropped if the AP channel is placed with the AD9361's TX LO instead. The TX LO is
    independent of the RX LO, but other transmitters on the same radio share it.

### Timing risk at 120 MHz

- **Proven blocks.** The arithmetic blocks are the same kind as the receiver's, which closed at 120 MHz in full FPGA builds:
  - Fft(64) is the receiver's streaming FFT.
  - Interp3 uses DecimFir's MAC pattern, with registered mux, pre-add, multiply and accumulate.
  - NcoMix is used unchanged.
- **New paths**, ranked by risk:
  1. Stage A `step` fans out to all 576 interleaver write enables. Its inputs are the byte-stream valid, the region
     compares of the 16-bit bit counter and the puncture phase. Register `need_byte`/`src_avail` one clock ahead if
     it fails.
  2. Stage B's interleaver read: a 16:1 row mux of 18-bit words, then a variable bit select whose column comes from
     field, rotation and t. The bin table is registered one stage earlier so that only the two muxes remain;
     about 5 LUT levels.
  3. The 64-bit TSF + offset + adj adder at the start strobe, as one carry chain.
  4. The generator's 39-bit round and saturate after the scale multiply. Its input mux is registered before the DSP.
- **Running at 60 MHz.** At 60 MHz (period 1) every path has twice the time, and the design does not care about the
  clock rate (all 35 tests run at period 1 or both). If WifiTx sat in its own 60 MHz domain, its 60 MS/s output
  would need a CDC FIFO into a 120 MHz design, which costs determinism of the start time. The recommendation is to
  stay in the 120 MHz domain and let the next Vivado build report.

### Open questions

1. The DAC level: 512 codes RMS per axis against the AD9361's full scale and the PA's compression. This needs a
   capture of the transmission (a second receiver); the PA, not the digital spectrum, is the
   expected mask failure.
2. The AD9361 TX path delay, to complete the turnaround number. It should come from a loopback measurement on the
   target radio.
3. TSF semantics. The inserted value is the TSF at the start strobe plus the symbol time plus `tsf_adj`. Whether
   clients care about the PHY-delay part (`tsf_adj`) is for interoperability tests. (`ap.py` adds a TSF
   counter.)
4. tx_active rises 3K strobes after the start, with pre-ringing of 1.4e-4 x[0] (rounds to 0 at the default level). A design that keys
   its PA from tx_active should allow for it.
5. Windowing, if the measured mask needs it: one more adder per sample in the generator and a 1-sample overlap.

## Open questions

1. Motion sensitivity is unmeasured. Record CSI with someone walking between an illuminator and the receiver,
   and compare with the 2-3% floor.
2. Why the access point's DSSS is so frequency-selective. A two-antenna transmit with delay fits but is a guess; the
   blind receiver does not care.
3. HT STBC secondary beacon: decoding it needs HT-LTF x2 plus Alamouti. It is not needed while no access point in the
   receiver's window sends one.
