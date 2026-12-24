# DSSS receive and ACK path for the access point (802.11 clause 15/16: 1 and 2 Mbit/s, CCK 5.5 and 11 Mbit/s)

Status: simulation only (pysim + numpy). Nothing here has run on hardware or been through Vivado.

Why it exists: phones send probe, authentication and association frames as DSSS (1 Mbit/s, or 5.5/11 CCK behind a
long preamble) even to an OFDM-only AP. The AP must receive DSSS 1/2 Mbit/s, read CCK PLCP headers (so it knows
how long the medium is busy), and answer a DSSS frame with a 1 Mbit/s DSSS ACK one SIFS (10 us) later. A consumer access
point measured on air answered DSSS frames 11.6 us after their end.

Files:

| file | what |
|---|---|
| `dsss_fixed.py` | bit-exact model: `DsssRxModel` (streaming receiver) and the transmitter golden (`golden_tx`, `tx_frame`, `symbols`, `ack_psdu`, `mask_check`) |
| `dsssrx.py` | `DsssRx`, Amaranth, bit-exact to `DsssRxModel` (same events, same sample indices, same counters) |
| `dssstx.py` | `DsssTx`, Amaranth, bit-exact to `golden_tx` (generic 1/2 Mbit/s PSDU path plus an ACK fast path) |
| `dsss_eval.py` | studies: `resampler`, `sweep`, `sens1024`, `cfo`, `mask` (CLI) |
| `cckswep.py` | CCK sensitivity: the model against a float decoder given the true timing and carrier offset (CLI) |
| `dsss_air.py` | runs the model on an air recording and compares it with airmac's float DSSS receiver (`--cck`) |
| `test_dsss_fixed.py`, `test_dsssrx.py`, `test_dssstx.py` | tests (the `air` marker needs user recordings, `AMARANTH_WIFI_AIR_DIR`) |

Clause numbers are from IEEE 802.11-2024. No text from it is in these files.

## Receiver

### Front end: shared 20 MS/s, no resampler

The DSSS receiver takes the same 20 MS/s stream the OFDM receiver uses (`fixed.mix` NCO to the channel, then
`fixed.decimate`, the 67-tap third-band /3 FIR). At 20 MS/s one 1 us symbol is exactly 20 samples, so all the
receiver needs is symbol timing (which of 20 phases). There is no chip-rate resampler and no fractional clock.

How much that costs (`dsss_eval resampler`; DBPSK BER against SNR in 11 MHz, AWGN, random timing, float):

| SNR dB | 60 MS/s matched | 22 MS/s polyphase | 20 MS/s single phase | 20 MS/s rake | theory |
|---|---|---|---|---|---|
| -4 | 6.6e-3 | 8.9e-3 | 1.5e-2 | 1.0e-2 | 6.3e-3 |
| -3 | 2.2e-3 | 2.9e-3 | 6.1e-3 | 4.2e-3 | 2.0e-3 |
| -2 | 5.0e-4 | 5.7e-4 | 1.7e-3 | 9.7e-4 | 4.9e-4 |

At BER 1e-3: 60 MS/s matched filter ~-2.5 dB, 22 MS/s ~-2.2 dB, 20 MS/s with the rake ~-2.0 dB, 20 MS/s with
the best single phase ~-1.5 dB. The rake (below) brings the shared 20 MS/s front end to about 0.5 dB from the
matched filter and within 0.2-0.4 dB of a 22 MS/s resampler. Decision: share the OFDM front end.

### Pipeline (per 20 MS/s sample)

1. Barker correlator over 20 samples: coefficient j is the Barker chip under the centre of sample j
   (`COEF[j] = BARKER[(2j+1)*11//40]`), so it is adds and subtracts only. z = sum >> 3, 18 bits.
2. a = |zr| + |zi|. Per-phase boxcar E over 16 symbols (a 512-deep history in one RAMB18). S = the sum of E over
   the last 20 phases.
3. Idle detection: a hit is `160 E >= DET_R S` (that phase holds at least 2x the mean energy), `S >= S_MIN`, and the
   boxcar is full (320 samples after reset). Blocks of 20 samples are evaluated on the absolute index; 3 blocks in
   a row with a hit acquire at the block's argmax phase.
4. Frame mode, one window of 20 samples per symbol around the tracked peak t, window `(t-13, t+7]`.
   - Differential rake: d = sum over the window of z[n] conj(z[n-20]), only for phases whose energy is in the
     upper half of the window's range (the mask uses the previous window's E min/max), >> sh. sh is set at
     acquisition from the peak energy.
   - Timing: the window's argmax becomes the new t. The move is clamped to [-12, +7] before the SFD and to ±1
     after it.
   - Decision-directed phase reference: R <- R - R/16 + d conj(a_hat), starting at R_INIT (real, angle 0). The
     decision is made on u = d conj(R >> 8): DBPSK is the sign of Re u, DQPSK the quadrant (15.4.4.5, 16.3.6.5).
     Starting R real matters: the true reference angle is the carrier rotation per symbol (under 45 degrees up to
     125 kHz), whereas a reference taken from the first, often garbled, symbol can lock DBPSK upside down. That
     happened in 1 of 8 frames at 6 dB before the fix.
5. Bits: descrambler d = r ^ r[-4] ^ r[-7] (15.3.4 / 16.2.4, self-synchronising). SYNC/SFD search over the last 24
   descrambled bits: 8 ones + 0xF3A0 (long, 15.3.3.3 / 16.2.3.3) or 8 zeros + 0x05CF (short, 16.2.3.10). After a short SFD the
   header is DQPSK.
6. Header: 48 bits, CRC-16 (preset ones, polynomial 0x1021, complemented, 15.3.3.7 / 16.2.3.7). SIGNAL 0x0A/0x14/0x37/0x6E;
   the PSDU byte count comes from LENGTH (us), with the 11 Mbit/s length-extension bit of SERVICE (16.2.3.5).
7. PSDU at 1 Mbit/s (DBPSK) or 2 Mbit/s (DQPSK): bytes stream out with their sample index. CRC-32 residue
   0xDEBB20E3. RA match is octets 4..9 against the `mac` register.
8. CCK (5.5/11): header only. The receiver reports rx_start, then holds the medium for LENGTH and emits rx_end(cck)
   without decoding the payload.
9. ACK decision (`ack_req`): FCS ok, RA match, type management or data, and for QoS data the Ack Policy is Normal
   Ack. ack_ra = the TA (octets 10..15). ack_dur = Duration − (SIFS + ACK time) when More Fragments is set, else 0
   (Duration rules in clause 10).

Abort rules (all counted):
- `no_sync`: no run of 16 equal descrambled bits within 48 symbols of acquisition (real SYNC fields are all ones or
  all zeros).
- `sync_timeout`: no SFD within 170 symbols.
- `hdr_crc` / `hdr_bad`: header CRC fails, or the header is invalid (unknown SIGNAL, length out of range).
- `lost`: after the SFD, 8 symbols in a row with |d| < |R| / 2^7 (18 dB under the running reference). This frees
  the receiver after a false header or a frame that stops early. A lost PSDU ends with rx_end(lost=1).
- After every frame or abort the receiver idles 16 us (one boxcar length). That stops the boxcar's memory of the
  frame from re-acquiring it.

Interface (`DsssRx`): `y_i/y_q/y_stb` (20 MS/s, 16-bit, from the shared front end), `blank` (hold off, e.g. during the
AP's own TX), `mac`, `det_r`, `det_run`, `s_min`, `dq_conj`. Outputs are single-clock pulses carrying `ev_n` (20 MS/s
sample index, 24 bits):
- `rx_start(rate, short, length_us, nbytes, service)`
- `byte_stb/byte`
- `rx_end(fcs_ok, ra_match, ack, cck, lost)`
- `ack_req(ack_ra, ack_dur)`
- 16-bit counters `cnt_acq … cnt_ack_req`

### What is proven (numbers)

- Bit-exact: `test_dsssrx.py`, 4 benches (1 and 2 Mbit/s, long and short preamble, a frame not for us, a CCK 11 Mbit/s
  header, a broken header CRC, blanking, a carrier lost mid-PSDU). DsssRx emits the same event list (kind, sample
  index, every field) and the same counters as `DsssRxModel` (~90 s pysim).
- Loopback (`test_dsss_fixed.py`): 1 Mbit/s long, 2 Mbit/s long and 2 Mbit/s short, at carrier offsets of ±150, ±46
  and 0 kHz, random timing, SNR 8 dB. All frames FCS ok, the ACK request carries the right RA, and the CFO estimate
  is within 8 kHz.
- CFO sweep (`dsss_eval cfo`, 20 frames per point, SNR 6 dB): 100 % from −150 to +150 kHz at 1 Mbit/s, 95-100 % at
  2 Mbit/s. The requirement is ±25 ppm each end, i.e. ±122 kHz at 2.447 GHz, plus the offsets measured on air from a phone
  (−4.6 kHz) and an ESP32 (+46 kHz).
- Sensitivity (`dsss_eval sweep`, 40 frames per point, 104-octet PSDU, AWGN, SNR in 11 MHz). 90 % FCS needs:
  - 1 Mbit/s: ≈ 0 dB (0 dB 90 %, +1 dB 100 %)
  - 2 Mbit/s long: ≈ +4 dB (4 dB 92.5 %)
  - 2 Mbit/s short: ≈ +4 dB (4 dB 90 %)
- Clause 15.4.6.2 test point (`dsss_eval sens1024`): 1024 octets at 2 Mbit/s with PER ≤ 8 % needs SNR ≈ 6 dB (96 %
  at 6 dB, 84 % at 5 dB). The standard's −80 dBm, with kTB over 11 MHz = −103.6 dBm, leaves 23.6 dB for NF plus
  SNR. This receiver meets it for a front-end NF up to ~17 dB. With an effective front-end NF of ~42 dB (one measured AD9361 board at RX gain 40) it would reach about −56 dBm (2 Mbit/s, 1024 B) and about −62 dBm
  (1 Mbit/s, short frames). That is a gain-plan question, not a demodulator one.
- False alarms: 0 frames and 0 header-CRC passes on 10 ms of noise at three levels, and 0 acquisitions on OFDM
  frames at 6/24/54 Mbit/s.
- Air (`dsss_air.py`; the reference is airmac's float blind channel-matched DSSS receiver):

| recording | reference hdr-valid | found by the model | ref FCS ok | both FCS ok | model hdr-valid / FCS ok (total) |
|---|---|---|---|---|---|
| channel 1, consumer AP, gain 40, 2 s | 116 | 116 | 115 | 115 | 132 / 124 |
| channel 1, gain 30, 4 s (a) | 155 | 155 | 151 | 151 | 164 / 159 |
| channel 1, gain 30, 4 s (b) | 211 | 211 | 207 | 207 | 214 / 210 |
| channel 1, gain 35, 4 s | 267 | 267 | 262 | 262 | 292 / 285 |
| channel 8, test AP, a phone joining (1) | 2 | 1 | 0 | 0 | 9 / 0 |
| channel 8 (2) | 3 | 2 | 0 | 0 | 6 / 0 |
| channel 8 (3, the association) | 29 | 26 | 1 | 1 | 58 / 8 |

  On the channel-1 recordings the model finds every frame the reference finds, plus 3-25 more FCS-good frames. On the
  channel-8 files it misses 5 of 34:
  - two at SNR about −3 dB (below this receiver's 0 dB point; the reference is a near-ideal matched filter);
  - one 5.5 Mbit/s header overlapped by an OFDM frame from the test AP (an ESP32) 115 us in;
  - two test-AP ACKs that start while the receiver is still inside a phone frame (see open issues).

  It finds 7 more FCS-good frames than the reference, including the test AP's ACK to the phone's association.
  The channel-8 captures have ~31 % holes (dropped sample blocks in the capture path); `dsss_air` runs straight
  through them.

### Latency (RXEND)

Times from the end of the last PSDU symbol at the ADC input:

| stage | time |
|---|---|
| decimator look-ahead (y[m] needs x[3m+33]) | 0.55 us |
| model: the last symbol's window closes 0.30-0.33 us after the symbol ends (measured over 9 timing offsets, both rates) | 0.30-0.33 us |
| DsssRx: strobe of that sample -> rx_end / ack_req registered | 15 clocks = 0.125 us |
| mix + FIR pipeline clocks (WifiFront) | a few clocks, ~0.05 us |
| total | ≈ 1.05 us |

The end event's `ev_n` is deterministic (±1 sample against the true end), so the ACK can be scheduled on the
sample clock: T(60 MS/s) = 3·ev_n + constant.

## CCK decode (`DsssRx(cck=True)`, clause 16.3.6.6)

A build option. Off (the default), the receiver is the header-only one above and its netlist is unchanged
(`test_cck_off_netlist_unchanged`); CCK frames end with `rx_end` cck=1 after the LENGTH hold. On, the PSDU of a
5.5 or 11 Mbit/s frame (long or short preamble) comes out on the same byte stream as the Barker rates', with the
FCS check, RA match and ACK request, and the frame ends with cck=0, so a MAC that already takes 1/2 Mbit/s frames
(ApMac) takes CCK frames unchanged. `cck` = 1 at `rx_end` keeps meaning "header only, PSDU not decoded".

### Chip clock

The header is 1 Mchip/s Barker on the 20 MS/s grid the rest of the receiver uses; CCK chips are 11 Mchip/s with
no symbol-rate structure to window on, so the option adds a chip clock that starts at the SFD and runs to the
frame's end:

- tau, the time of the next chip in 20 MS/s samples with 20 fraction bits, steps by 20/11. It starts on header chip
  0, 1.5 samples after the SFD symbol's window end (measured: chip 0's centre lies 1.57 ± 0.33 samples after it
  over timing offsets).
- Each chip is an 8-tap polyphase interpolation of y (16 phases, tau rounded to 1/16 sample). The taps are a chip
  matched filter (the sinc interpolant of y averaged over one chip), Kaiser-windowed (beta 5) over ±4 samples.
  Against plain sinc interpolation the matched filter halves the 11 Mbit/s codeword error rate at 2-6 dB (float,
  genie timing). Chips saturate to 18 bits.
- Timing: a bang-bang early-late detector, Re(conj(C) D) with D = sum (conj(c_(k-1)) r_k - conj(c_k) r_(k-1)) over
  the symbol (Barker chips on the header, the decided codeword on the PSDU), moves tau by 1/32 sample per header
  symbol and 1/256 per CCK symbol, applied two symbols later. The header symbols train it (48 long, 24 short); with
  ±60 ppm of clock offset alone, 1000-octet frames still decode.
- Carrier offset: the receiver's differential decoding tolerates a constant phase step per symbol, but at 11
  Mchip/s the rotation inside one CCK symbol costs correlation (11 Mbit/s byte errors appeared above ~100 kHz). The
  header gives the step per chip, phi = arg sum b_k b_(k-1) r_k conj(r_(k-1)) (all header symbols but the last,
  small-angle Im/Re by a sequential division during the last one), and every CCK chip k is multiplied by
  (1 - j (k - 3.5) phi), a rotation about the symbol's centre. |phi| is clamped at 0.125 rad per chip (~219 kHz).

### Symbols

- Codeword: the eight chips are correlated with all 64 (11 Mbit/s) or 4 (5.5 Mbit/s) codewords of Equation 16-1
  with phi1 = 0, one candidate per clock; the largest max(|Re|, |Im|) + min/2 wins (the first on a tie).
- phi1: the winning correlation times the conjugate of the previous symbol's (for the first PSDU symbol, the last
  header symbol's Barker correlation: a +1 Barker chip and a +1 CCK chip are the same carrier phase) goes into the
  existing DQPSK decision against the decision-directed reference R, which the first CCK symbol re-seeds on its
  own scale. Table 16-9's extra pi on odd symbols is taken off before the dibit map.
- Bits: phi1's dibit, then the codeword's (d2..d7 at 11 Mbit/s binary-coded, Table 16-11; d2 from phi2 and d3 from
  phi4 at 5.5 Mbit/s, Table 16-10), through the descrambler, as at 1/2 Mbit/s. The octet count is LENGTH with the
  length-extension bit (16.2.3.6); the frame ends after the last octet, or as "lost" by the same weak-symbol rule
  as the Barker rates.
- Events: a CCK symbol's sample index is the y index of its last chip's last tap plus 4, so a CCK frame's end
  event lies 0.5 sample later against the true end than a Barker frame's (6.9 against 6.3 samples, measured over
  timing offsets): the ACK is timed by the same constant. `blank` covering a symbol's last tap ends the frame.

### Clocks (120 MHz, 20 MS/s in)

A chip takes 9 clocks of the 10.9 available (8 taps on two multipliers, one clock to issue). A CCK symbol's search,
early-late and differential product take about 80 clocks of the 87 per 11 Mbit/s symbol; while the symbol stage is
busy the chip engine holds the next symbol's first chip and catches up afterwards (a 32-sample ring of y and of the
blank flags). Slower clocks per sample than 6 do not keep up at 11 Mbit/s.

### Numbers

Sensitivity, `python -m amaranth_wifi.cckswep --rates 2,3 --frames 40 [--short | --cfo]` (paired AWGN against the
genie decoder, SNR for 90 % of frames FCS-good; exits 1 above the 1.5 dB loss limit):

| preamble | rate | model | genie | loss |
|---|---|---|---|---|
| long | 5.5 Mbit/s | 5.78 dB | 5.43 dB | 0.35 dB |
| long | 11 Mbit/s | 9.92 dB | 9.00 dB | 0.92 dB |
| short | 5.5 Mbit/s | 6.33 dB | 5.63 dB | 0.71 dB |
| short | 11 Mbit/s | 9.94 dB | 8.91 dB | 1.03 dB |

`--cfo` (30 frames per point, SNR near the 90 % point, carrier offset 0 to 146 kHz = 60 ppm at 2437 MHz): 14-21 of 30
at 5.5 Mbit/s and 16-25 of 30 at 11 Mbit/s with no trend over the offset, i.e. flat across the range.

Cost, `python -m amaranth_wifi.dsssrx OUT --cck` (Yosys `synth_xilinx`, 7-series; FF = FDRE + FDSE):

| configuration | LUT | FF | DSP48 | CARRY4 | RAM32M | RAMB18 |
|---|---|---|---|---|---|---|
| default | 3348 | 2543 | 11 | 372 | 9 | 1 |
| `cck=True` | 6753 | 4322 | 20 | 784 | 16 | 1 |

On recorded air (`dsss_air --cck`) every 1 Mbit/s frame decodes as without the option. The recordings at hand hold
only a few 5.5 Mbit/s headers, at levels where 1 Mbit/s frames in the same files mostly fail their FCS too, so no CCK
PSDU from real hardware has been checked yet.

### Limits

- CCK only (PBCC is not decoded; its frames end header-only).
- The ACK to a CCK frame goes out like the ACK to a 1/2 Mbit/s frame: DSSS 1 Mbit/s, long preamble (DsssTx has no
  CCK transmitter). 10.6.6.5 derives the response rate from the BSS's basic rates and the received rate, so in a
  BSS whose basic rates are OFDM a strict reading asks for another rate; clients receive any DSSS rate, and access
  points measured on air ACK DSSS frames at 1 Mbit/s, but this is not checked against a CCK-only client.
- One frame at a time, as for the Barker rates.

## Capture (`DsssRx(capture=True)`)

The receiver handles one frame at a time. A frame that starts while it is inside another is lost, and an access point
cannot afford that for two kinds of frame: the ACK it is waiting for, and a client frame that it must ACK one SIFS
after its end. Both often start inside the tail of something else (a weak frame from another BSS, a frame the
receiver mistook for longer than it was, the "lost 25 octets early" phone frames under open issues).

A second complete receiver would double DsssRx. Instead the option reuses the correlator and boxcar, which run on
every sample anyway, and moves the one receiver to the newer frame when that frame is clearly stronger (the
"message in message" capture of commercial chipsets):

- After the SFD the window peak of the per-phase boxcar E stays within a sample of the tracked timing. A peak
  CAP_D = 5 or more samples off it is another transmitter: the timing holds there (instead of creeping towards it at
  1 sample per symbol).
- A window maximum of E at least twice (CAP_JUMP = 1) the one at the SFD is a stronger frame at the same timing.
- CAP_N = 8 symbols in a row with either rule end the frame (in the PSDU: `rx_end` with lost = 1, counted as lost)
  and acquire the new peak at once, as an acquisition from idle would (counted as acq). The new frame is then
  8-24 us into its preamble; both preambles leave enough SYNC for the SFD search (long 128 us, short 56 us).

The rules act only on frames whose SFD was found (locked); before that the acquisition window already follows the
strongest peak. Without the option the netlist is unchanged (`test_cck_off_netlist_unchanged`).

What it does not do: a new frame weaker than the current one, or one at the same timing less than ~6 dB above it,
is still lost; an OFDM frame inside a DSSS frame is a matter for the OFDM receiver, which runs in parallel (APRX_NOTES
"Second receiver context").

### Numbers

`python -m amaranth_wifi.dsss_eval capture 40` (an ACK starting inside a weak frame's PSDU at a random timing, ACKs
received of 40, without / with the option):

| ACK over the frame | 0 dB | +3 dB | +6 dB | +10 dB | +20 dB |
|---|---|---|---|---|---|
| without | 0 | 0 | 0 | 0 | 0 |
| `capture=True` | 0 | 21 | 39 | 40 | 40 |

Lone frames decode identically with and without the option at every SNR in the study. CAP_D was 4 at first; on
recorded air that cost 36 of 124 FCS-good frames (their window peak wanders 4 samples on a real channel), at 5 none
(124 of 124, 0 lost) for 26 -> 21 of 40 ACKs at +3 dB. On the weaker recordings capture ends more frames that would
fail their FCS anyway (lost 40 -> 67 on the worst file) and no FCS-good frame on any file.

Cost (Yosys `synth_xilinx`): `capture=True` 3536 LUT / 2569 FF (+188 LUT, +26 FF on the default); with `cck=True`
7009 LUT / 4349 FF (+256 LUT, +27 FF); no DSP or memory.

## Transmitter

`DsssTx` takes `arm` with (rate, short, length, add_fcs) and a byte stream, or `ack` with (ack_ra, ack_dur), which
needs no stream and gets its FCS from gateware. Optional `at_en/start_at` (24-bit 60 MS/s `now`).
- Bit generator: SYNC (128 ones long / 56 zeros short) + SFD, header + CRC-16, PSDU, FCS (CRC-32 in gateware).
- Scrambler: seed 1101100 long, 0011011 short (16.2.4).
- Phase accumulator: DBPSK, or DQPSK (15.4.4.5 / 16.3.6.5).
- Symbol shaper: a 180-sample ROM W (one Barker symbol at 60 MS/s through a Kaiser-windowed sinc, fc 7.5 MHz,
  beta 5, ±24 samples). The output is a_k W[r] + a_{k-1} W[r+60] + a_{k-2} W[r+120] with a in {±1, ±j}, so only sign
  swaps and adds.
- Then scale, rounding and saturation to 12 bits, and an optional NcoMix (+1, drop 16) to the channel offset.
- Symbol k+1 is made while block k is on air. Statuses as WifiTx: sent / late / cancelled / underrun / refused.
- Level: WifiTx's convention, TX_SCALE_DEFAULT 50145 >> 20, per-axis RMS 512 for DQPSK (517 measured). DBPSK puts
  all power on one axis (I RMS 722, peak 978, under the 2047 rail).
- Mask (15.4.5.5 / 16.3.7.4: −30 dBr at |f−fc| > 11 MHz, −50 dBr at > 22 MHz; checked against the PSD peak, which
  is at or below the sin x/x peak the clause uses, so the margin is if anything understated; Welch, 7-bin smoothing,
  digital, before the AD9361): 1 Mbit/s margins 40.8 / 19.6 dB, 2 Mbit/s 41.8 / 21.7 dB. The analog chain will eat some of this.
- Latency: arm at clock 0 -> start strobe at clock 2 (the first strobe after symbol 0 is made) -> its sample on
  o_i/o_q OUT_LAT = 8 clocks later. So ~10 clocks = 83 ns at 120 MHz from arm to the first sample. The first chip
  of symbol 0 is 24 samples (0.4 us) after the first sample, because of the pulse pre-ringing.
- Proven: `test_dssstx.py`, gateware == golden sample for sample at 1 Mbit/s long, 2 Mbit/s long and 2 Mbit/s short
  (generic path, streamed bytes, FCS appended), and for the ACK fast path through the NCO at +18 MHz. The golden
  decodes in dsss.py's DsssReceiver (ACK), in airmac's DsssRx (all three modes, not conjugated) and in the fixed
  model. The mask test passes.

### ACK budget (SIFS 10 us, from the end of the received frame to the start of the ACK on air)

| item | time |
|---|---|
| RXEND | ≈ 1.05 us |
| ack decision to `arm` (host-free; a TX arbiter client in gateware) | a few clocks |
| arm -> first sample | 0.08 us |
| pre-ringing to the first chip | 0.4 us (schedule it: start T = ev_n·3 + K, so the first chip lands at 10 us) |
| AD9361 TX + RX digital/analog latency | unmeasured, estimated 1-3 us in total |

That leaves more than 5 us of slack, so the ACK should be a timed start (`at_en`) and not "as soon as possible".
The constant K must come from a loopback measurement on hardware (a BLE transmit path on the same radio measured
1.45 us that way).

## Resources (Yosys synth_xilinx xc7, out of context, `python -m amaranth_wifi.dsssrx|dssstx OUTDIR`)

| block | LUT | FF | DSP48E1 | RAMB18 | LUTRAM | CARRY4 |
|---|---|---|---|---|---|---|
| DsssRx | 3,348 | 2,543 | 11 | 1 | 9 RAM32M | 372 |
| DsssTx (incl. NcoMix) | 971 | 595 | 6 | 1 (NCO table) | – | 103 |

DsssRx's multipliers: rake products (4), the reference update and decision (4), det_r·S and the window shift. The
TX symbol ROM sits in LUTs (3 × 60 × 16 bits); a RAMB18 would save ~300 LUT if needed.

## How it plugs into the AP

- Runs in parallel with the OFDM receiver on the same 20 MS/s y stream. No extra mixer, because the channel NCO is
  shared.
- Medium busy (for CSMA) = OR of: OFDM rx busy, DSSS state ≠ idle (acquired and in a frame, including the CCK hold
  for LENGTH), and the AP's own TX.
- One ACK responder for both receivers. DSSS ack_req -> DsssTx `ack` (1 Mbit/s long preamble, the convention for
  ACKs to DSSS frames, which access points measured on air follow); OFDM ack -> WifiTx's ACK path. Both go to the TX arbiter as one ACK
  client, at a higher priority than host frames.
- Generic DsssTx frames (1/2 Mbit/s): only if the AP ever needs to answer at DSSS rates (probe responses to 11b-only
  clients). Phase 1 answers in OFDM and ACKs DSSS frames in DSSS.
- `blank` should be driven from tx_active (ours) so the receiver does not acquire on its own TX.
- Host: rx_start/bytes/rx_end become words (ApMac sends DSSS frames as its own words, `ap.py`).

## Open issues

- The phone frames of the association capture (1 Mbit/s QoS data, header CRC ok, 952-1032 us) go "lost" ~25 octets before the length
  in their header says they end, and the test AP's ACK starts before that declared end. Two of its ACKs are missed
  because the receiver is still in such a frame. The reference does not list these phone frames either. Not
  understood: it might be overlap with OFDM traffic in the same window, or something about the phone's transmitter.
  `DsssRx(capture=True)` re-acquires on a stronger preamble during the PSDU (section "Capture"); not yet run on
  these recordings.
- Sensitivity is about 2.5 dB worse than the near-ideal float reference at the very bottom (−3 dB SNR frames are
  missed). Candidates: a longer boxcar for detection (16 -> 32 symbols) or a lower DET_R with the no_sync guard
  catching the extra false acquisitions.
- CCK PSDU decode is a build option (`DsssRx(cck=True)`, `WifiAp(rx_cck=True)`). Without it a phone that sends its
  association at 5.5/11 Mbit/s CCK gets no ACK. The stations recorded so far use 1 Mbit/s for management until
  associated; the tripwire is the `cck` counter.
- The AD9361 TX/RX latency constant K for the timed ACK is unmeasured (hardware loopback).
- Analog mask margin and the DC/LO feedthrough at +18 MHz offset are unmeasured (capture the AP's own TX).
- DQPSK rotation sense `dq_conj` is 0 by default; airmac found no conjugated DQPSK on air (dqpsk_conj False on every
  frame); the register stays in case another AD9361 mode flips IQ.
- The pysim benches take ~90 s (RX) and ~70 s (TX); a Verilator harness like `vaprx/` would be the next step for long runs.
