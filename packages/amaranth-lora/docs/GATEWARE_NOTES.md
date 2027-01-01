# amaranth-lora: the gateware receiver, transmitter and their bit-exact model

Amaranth blocks for a LoRa (chirp spread spectrum) receiver and transmitter, in `amaranth_lora.gateware`:

| file | what |
|---|---|
| `lorarx.py` | `LoraRx`: complex int16 at 2 samples/chip in, frames out (acquisition, CFO/timing, symbols, bit chain) |
| `loratx.py` | `LoraTx`: payload bytes in, constant-envelope int16 I/Q out at 2^os_log samples/chip |
| `fit.py` | `SlowRx` (LoraRx under a clock enable, with the multicycle constraint text), `TxPlayer` (LoraTx's samples interpolated up to a fast DAC rate); the receive chain they ran in |
| `fft.py` | `Fft`: streaming radix-2 SDF DIF FFT with a run-time size (2^sf_min .. 2^sf_max) |
| `decode.py` | `LoraDecode`: receive bit chain on stored chirp ids (header, de-interleaving, Hamming, de-whitening, CRC) |
| `bitchain.py` | shared combinational pieces (Gray, CRC byte step, Hamming encode/decode, header checksum) |
| `../fixed.py` | the bit-exact integer model of both blocks (the tests compare the RTL to it value for value) |

## Provenance

Written from docs/SPEC.md and this package's host part (model, rx,
tx, tests, NOTES) only, with the author's recordings (not published: tests/vectors/README.md) and public documents (SX1276 data
sheet, AN1200.22, the Semtech patents, Knight/Seeber, Robyns, Tapparel) as background, and the public amaranth-sdr
packages for coding conventions. The implementer did not read the author's earlier, unpublished LoRa gateware, host code or vectors,
or any GPL tree.

## Input contract (receiver)

* complex int16 samples, `i_in`/`q_in`, at **exactly 2 samples per chip** (fs = 2 BW), centred on the channel;
* band-limited to about +-0.6 BW by the decimator in front (the receiver folds the even and odd half-rate spectra,
  so unfiltered noise between 0.5 and 1 BW costs ~3 dB of sensitivity);
* any level up to full scale (no AGC needed: the FFT has 25-bit data and the first SF-8 stages halve);
* valid/ready handshake; the block holds a ring of 4 N_max samples and drops `ready` only when it falls two windows
  behind. With at least 8 clocks per input sample it never does: a window costs at most two "pairs" (up- and
  down-dechirped measurements) of ~3.1 N clocks each plus ~150 clocks, and a 2N-sample window arrives in 2N
  samples. The bit-chain decoder pauses measurement for up to ~9 k clocks per frame (covered by the ring).

Configuration (`sf`, `ldro`, `li_reduced`, `implicit`, `impl_*`) is static: change it between captures.

## Port contract

`LoraRx(sf_min=7, sf_max=12, sym_depth=1024)`

| port | dir | meaning |
|---|---|---|
| `i_in`, `q_in` (s16), `valid` / `ready` | in / out | sample stream |
| `sf`, `ldro`, `li_reduced`, `implicit`, `impl_len`, `impl_cr`, `impl_crc` | in | configuration |
| `sym_stb`, `sym_idx`, `sym_id`, `sym_pk` | out | every measured symbol window of a frame (chirp id, folded peak power) |
| `frame_stb` | out | header block decoded; the fields below are valid from here to the next `frame_stb` |
| `hdr_ok`, `hdr_len`, `hdr_cr_field`, `hdr_crc`, `n_sym` | out | header (hdr_ok = checksum, length > 0, CR field != 0; always 1 when implicit) |
| `u`, `d`, `e`, `cfo` (signed, 1/256 bin), `shift` (samples) | out | up/down peak averages, derotation, CFO estimate |
| `sync0`, `sync1`, `n_pre` | out | sync chirp ids relative to the preamble, preamble windows averaged |
| `sfd_pos`, `payload_pos` (u32) | out | absolute input sample index of the first down-chirp window and of the payload |
| `data`, `stb`, `sof` | out | payload bytes (only after `frame_stb` with `hdr_ok`) |
| `eof`, `crc_ok`, `has_crc`, `cw_errors` | out | end of frame; crc_ok = 1 when the frame carries no CRC |
| `busy` | out | 0 while searching for a preamble |

`LoraTx(sf_max=12, os_log=1, sym_depth=1024)`

| port | dir | meaning |
|---|---|---|
| `wr_addr`, `wr_data`, `wr_en` | in | payload buffer (256 bytes), written while not `busy` |
| `sf`, `cr`, `crc`, `ldro`, `implicit`, `li`, `li_reduced`, `length`, `preamble`, `sync_word`, `signed_sync` | in | frame |
| `start` / `busy`, `n_sym` | in / out | one frame per start; n_sym = payload chirps (header block included) |
| `i_out`, `q_out` (s16), `valid` / `ready` | out / in | samples, at most one per three clocks; amplitude 32767 |

## Receive algorithm (what `fixed.receive` and `LoraRx` both do)

A *pair* measures one 2N-sample window at absolute position w: dechirp (exact 24-bit phase: up -q(n), down +q(n),
q(n) = n^2/(8N) - n/4 cycles, derotation -e n/(2N)), 1024-entry Q15 table, products rounded half up and saturated
to int16; the even samples then the odd samples through the one FFT; power |E_k|^2 + |O_k|^2 folded into a RAM in
the FFT's bit-reversed order; argmax = first strict maximum in that order; total power; fractional peak from the
neighbours' integer square roots (`isqrt(c)/(isqrt(b)+isqrt(c))` or the negative on the other side, 8 bits).

1. **Detection** on non-overlapping windows from the last resume point: a hit is DETECT_K = 4 consecutive windows
   whose peak is at least 4x the mean bin power and whose peaks are within +-1 bin of the first.
2. **Regrid**: u0 = average fractional peak of the four (relative wraps); the grid moves by 2 round(u0) samples so
   the up-chirps sit at bin 0; the walk starts at the window after the four.
3. **SFD walk**: up and down pair per window. Preamble-like = up peak at bin 0 or +-1, above the down peak and 8x
   the mean; down-like = the down peak above the up peak and 8x its mean. The SFD is the second of two consecutive
   down-like windows whose down peaks agree within +-1. The walk keeps a 4-window history (2 sync + 2 SFD when it
   stops); older preamble-like windows add their fractional up peak to the preamble average (n_pre). Give up after
   6 windows without a preamble-like one or after 68 windows in all, and resume detection after.
4. **Estimates**: u = preamble average (truncated division; fallback u0 - round), d = average of the two SFD
   down peaks, t2 = wrap(d - u) = twice the timing offset, shift = round(t2) samples, e = u + shift/2 bins
   (the residual the payload windows derotate), cfo = u + t2/2, sync ids = sync window peaks - round(u).
5. **Payload**: windows at sfd + 4.5 N + shift (+2N each); 8 header-block windows, header decode, n_sym, the
   rest, bit chain. Resume detection after the frame (header failure: after the header block).

## Decisions beyond the spec

* 2 samples/chip input with E/O folding instead of a 2N FFT: half the FFT, same information (needs the
  decimator's band limit, see the input contract).
* Detection and walk thresholds DET_SHIFT 2 / WALK_SHIFT 3 (4x and 8x the mean bin power), DETECT_K 4,
  WALK_GAP 6, WALK_MAX 68: chosen on round trips and the recorded vectors; the walk's two-down-peak agreement rejects
  noise "SFDs" seen on the SF11 recordings.
* No sampling-frequency-offset tracking and no header-block refinement of the timing estimate: the estimates from
  the preamble/SFD are used for the whole frame. Long frames at large clock offsets would need it (OPEN).
* Hard-decision Hamming with the model's tie rule; a single configured long-interleaving LDRO reading per receiver
  (`li_reduced`), no automatic retry with the other reading (the host receiver's "both" mode is host-only).
* The transmitter's output is the exact chirp phase (24-bit accumulator, no interpolation), so the transmitted
  samples are reproducible bit for bit by `fixed.tx_samples`.

## Results

All in the Amaranth simulator (no Verilator), 25 and 30 Dec 2026.

**RTL = model.** `tests/test_lorarx.py` compares every reported frame with `fixed.receive` field for field
(header, u, d, e, cfo, shift, sync ids, n_pre, sfd/payload positions, every chirp id and peak power, bytes, CRC,
codeword errors):

| test | result |
|---|---|
| SF7 frame (sf_max 9) | equal, decoded |
| SF7: long-interleaved CR4/8 frame, 3000 noise samples, CR4/7 frame at 0 dB | equal, both decoded |
| SF7 implicit header | equal, decoded |
| SF7 with input gaps (valid every other clock) | equal |
| SF9 frame | equal, decoded |
| SF12 LDRO frame (slow) | equal, decoded |
| the gr-lora_sdr vectors in tests/vectors at SF7 and SF9 (slow) | equal, decoded |
| six recordings at SF11 (not published) | not run in RTL; the model decodes them (below) |

The model itself on the recorded vectors (`tests/test_fixed.py`; six recordings on 25 Dec 2026, none published): all six decode CRC-good with the sidecars' bytes,
n_sym and sync ids, CFO within 0.25 bin.

| vector | header | n_sym | model |
|---|---|---|---|
| a frame from an SDR transmitter driven by the author's earlier encoder | 46 B, CR 4/5, block | 53 | decoded, 0 codeword errors |
| a second frame from the same SDR transmitter | 46 B, CR 4/5, block | 53 | decoded, 0 codeword errors |
| t1000e-longfast-li-48sym | 44 B, CR 4/5, long | 48 | decoded, 0 codeword errors |
| t1000e-longfast-li-snr10 | 42 B, CR 4/5, long | 47 | decoded, 0 codeword errors |
| t1000e-longfast-li-snr14 | 42 B, CR 4/5, long | 47 | decoded, 0 codeword errors |
| t1000e-longfast-li-snr20 | 42 B, CR 4/5, long | 47 | decoded, 0 codeword errors |

**Transmitter.** `tests/test_loratx.py`: every sample equal to `fixed.tx_samples(model.encode(...))` for the spec
example (with and without back-pressure), 12 random layouts at SF7/8 (CR, CRC, LDRO, implicit, long interleaving
both LDRO readings, preamble 0/2/8, signed sync words), SF12 CR4/8 LDRO long-interleaved, and 4 samples/chip.

**Round trip** `tests/test_roundtrip.py`: LoraTx RTL -> CFO up to 3 % BW, random lead, 3 dB SNR, decimator
filter -> LoraRx RTL, equal to the model and CRC-good at SF7 (CR 4/5), SF9 (CR 4/8 long interleaving) and
SF12 (LDRO, slow): all pass.

**Bit chain** `tests/test_decode.py`: LoraDecode = `model.decode` on the spec's worked examples 6.1-6.3, 75 random
frames (valid, with symbol errors, garbage, truncated) and four 255-byte frames.

**Sensitivity of the model vs the float receiver** (10 frames, 16 bytes, 125 kHz, filtered noise): at the SX1276
demodulator limit / +3 dB the model decodes SF7 8/10 & 10/10 (float 10/10), SF8 9 & 10, SF9 9 & 10, SF10 10 & 9,
SF11 10 & 10, SF12 10 & 10 (float equal or within one).

### Cost (Yosys 0.72 `synth_xilinx -family xc7 -flatten`, sf_min 7)

| block | sf_max | LUT | FF | SRL | LUTRAM | DSP48 | RAMB18 | RAMB36 |
|---|---|---|---|---|---|---|---|---|
| LoraRx | 7 | 6454 | 3439 | 150 | 26 | 32 | 2 | 2 |
| LoraRx | 9 | 7903 | 3933 | 150 | 26 | 40 | 2 | 6 |
| LoraRx | 12 | 9407 | 4645 | 150 | 26 | 52 | 6 | 32 |
| LoraTx | 7 | 894 | 305 | 0 | 12 | 0 | 2 | 1 |
| LoraTx | 9 | 962 | 311 | 0 | 12 | 0 | 2 | 1 |
| LoraTx | 12 | 1017 | 320 | 0 | 12 | 0 | 2 | 1 |
| of which Fft | 7 / 12 | 2188 / 4312 | 1342 / 2282 | 150 | | 20 / 40 | 0 / 5 | 0 / 9 |
| of which LoraDecode | 12 | 1067 | 470 | | | 2 | | |

At sf_max 12 the receiver's block RAM is the 16 K-sample input ring (16 RAMB36), the power RAM (4096 x 50) and the
FFT delay lines. Yosys LUT counts run ~1.2-1.35x Vivado's on this kind of logic. Not optimised: the 64-bit
power comparisons, the 50-bit isqrt and the two Hamming nearest-codeword searches are plain combinational logic.

## OPEN

* Sync ids are reported relative to the rounded preamble peak, so with the carrier close to half a bin off one of
  them can read a bin away (seen on a 111-byte SF7 frame with the carrier 1.495 bins off: 8, 15 for 8, 16). The payload is
  unaffected (its windows are derotated by the fractional estimate); a consumer that filters on sync ids should allow +-1.
* Sampling-frequency-offset tracking for long frames; no header-block timing refinement.
* Throughput budget stated (>= 8 clocks per sample) but not measured against a real-time source.
* The ring's 4 N_max depth could shrink to ~2.5 N_max with a non-power-of-two wrap.
