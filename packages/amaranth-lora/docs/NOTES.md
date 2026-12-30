# amaranth-lora: the host model, receiver and transmitter (implementer's notes)

## Provenance

Written on 25 Dec 2026 from docs/SPEC.md, a set of recordings with sidecars
(not published: tests/vectors/README.md), and the public documents listed in that spec's section 1.1 (SX1276 datasheet,
AN1200.22, EP2763321, Knight & Seeber 2016, Robyns et al. 2018, Tapparel et al. 2020, Meshtastic and MeshCore
documentation). The implementer did not read the author's earlier, unpublished LoRa code
(its tests, its vectors, its notes) or any GPL tree (gr-lora_sdr, rpp0/gr-lora, Meshtastic firmware,
RadioLib, SX126x drivers), nor their git history. Every refinement below was traced to a failing test against the
spec's worked examples, the recorded vectors or a synthetic round trip.

## Layout

| file | what |
|---|---|
| `model.py` | whitening, CRC-16 + payload rule, header nibbles + checksum, Hamming 4/5..4/8 encode/decode, diagonal interleaver, long interleaver, reduced-rate mapping, Gray + 1, symbol counts, `encode` / `decode` (explicit and implicit header, LDRO, long interleaving) |
| `tx.py` | waveform: preamble, sync ids (SX127x or signed LR11x0 form), 2.25 down-chirps, payload; any sample rate |
| `rx.py` | float receiver for recorded baseband: FFT resampler, detection, SFD, CFO/timing, refinement, demod, decode |
| `frames.py` | Meshtastic 16-byte header, presets, default-slot rule; MeshCore packet fields (no decryption) |
| `tests/` | the tests of this part: `test_model`, `test_rx`, `test_frames`, `test_host`, `test_vectors` |

## Acceptance (the six recordings of 21 Dec 2026; none of them is published: tests/vectors/README.md)

| vector | header | symbols | CFO (bins, sidecar) | sync ids | bytes = sidecar | CRC |
|---|---|---|---|---|---|---|
| a frame from an SDR transmitter driven by the author's earlier encoder | 46 B, CR 1, CRC | 53 | 0.05 (0.07) | 16, 88 | yes | good |
| a second frame from the same SDR transmitter | 46 B, CR 1, CRC | 53 | -0.46 (-0.5) | 16, 88 | yes | good |
| t1000e-longfast-li-48sym | 44 B, CR field 5, CRC | 48 | -4.07 (-4.08) | 16, 2008 | yes | good |
| t1000e-longfast-li-snr10 | 42 B, CR field 5, CRC | 47 | -3.60 (-3.69) | 16, 2008 | yes | good |
| t1000e-longfast-li-snr14 | 42 B, CR field 5, CRC | 47 | -3.61 (-3.69) | 16, 2008 | yes | good |
| t1000e-longfast-li-snr20 | 42 B, CR field 5, CRC | 47 | -3.48 (-3.48) | 16, 2008 | yes | good |

All six decoded on the first run of the receiver, with zero Hamming corrections, and the Meshtastic header fields
match the sidecars. The spec's worked examples 6.1, 6.2 and 6.3 come out bit for bit (6.1 also at every
intermediate step: codewords, interleaver values, reduced values, inverse Gray).

## Round trips

- Bit level (`test_model.py`): SF 7-12 x CR 4/5..4/8 x LDRO off/on x block/long interleaving (no 4/7 LI), lengths
  1, 2, 3, 17, 64, 255, CRC on/off, plus implicit header: all decode to the input.
- Waveform (`test_rx.py`): every SF 7-12 x BW 62.5/125/250/500 kHz x CR 4/5..4/8, block and long interleaving
  (168 cases; LDRO automatic, so SF11/125, SF12/125, SF10..12/62.5, SF12/250 run LDRO and, with LI, the "both"
  reading), random length 1..39, CFO up to +-3 % of BW, fractional start, 2 or 2.5 samples per chip, preamble 8 or
  16, SNR 0 dB in the channel: 168/168. Also several frames in one capture (mixed CR, SX127x and signed sync
  forms), LDRO + LI under each reading, 1 sample-per-chip input, implicit header, 20 ppm clock drift, noise only.
- Sensitivity (hard decision, 10 frames per point, BW 125 kHz, 16 bytes, CR 4/5): at the SX1276 datasheet's
  demodulator limit (-7.5 dB at SF7, 2.5 dB lower per step) 8/9/9/10/10/10 of 10 decode for SF 7..12; 3 dB above
  it, 10/10 at every SF. `test_near_sensitivity` keeps the +3 dB point for SF 7-10.

## OPEN facts (spec section 11) after this pass

| Id | Status | Evidence |
|---|---|---|
| O-W whitening | settled for implementation: the 8-bit LFSR of spec 4.1 decodes all six recordings (the documents still disagree) | every vector |
| O-LI LDRO + LI | still open: no recording. Both readings implemented (`li_ldro="reduced"` / `"full"`); the receiver tries reduced then full on a CRC failure and records which decoded (`Decoded.li_ldro`). CR fields 6 and 7 coded as 4/6 and 4/8 per the spec, round trip only | none |
| O-LW whitening restart under LDRO + LI | open, implemented as without LDRO (restart at the first long-interleaved nibble) | none |
| O-S CRC of 1-byte payloads | open, implemented per spec (missing bytes zero) | none in the own set |
| O-B block interleaver from a commercial radio | open: the two block-interleaved recordings are from the author's earlier encoder, so they confirm that this receiver agrees with that encoder, not with a commercial radio (settled later: SPEC.md section 11). The T1000-E header blocks (SF-2 rows) agree with the diagonal rule | recordings, not published |
| O-IH implicit header | implemented (first block SF-2 payload nibbles at 4/8, reduced rate), unverified on air | round trip only |
| O-SY, O-MC, O-MA | outside this code (TX configuration of commercial radios, MeshCore CR, AEAD) | |

Confirmed on air by the recorded vectors (already [C] in the spec, now reproduced independently): long interleaving at
CR field 5 without LDRO including the whitening restart and the 47 / 48 symbol counts, the LR11x0 signed sync form
(second id 2008 at SF11), the SFD length of 2.25 symbols, the header block at SF 11 carrying 4 payload nibbles.

Spec reading note: the spec's "US LongFast slot 20 = 906.875 MHz" and "ANZ slot 19 (app shows 20)" agree once slot
numbers are 0-based in the formula and 1-based in the app: `meshtastic_slot` returns the 0-based slot (19 for both).

## Implementer decisions (spec section 13)

1. **Rate**: everything inside the receiver runs at 2 samples per chip. The input (any rate, e.g. 1.024 MS/s for
   250 kHz) is resampled by FFT with an exact rational ratio (input zero-padded to a multiple of the ratio's
   denominator and to a 2,3,5-smooth length), low-passed to 0.6 BW for detection and 0.55 BW (after CFO removal)
   for the final grid, raised-cosine edge over the top 20 %.
2. **Bins at 2 samples per chip**: the dechirped symbol is two tones, k and k - N bins; the 2N-point FFT's power at
   bins k and k + N is summed ("fold") before the argmax. Non-coherent, simple, loses nothing measurable at the
   sensitivities above.
3. **Detection**: non-overlapping symbol windows; a preamble = 4 consecutive windows whose peaks agree within +-1
   bin (circular) with peak / mean >= 4 in each.
4. **SFD**: after regridding so the preamble is at bin 0, walk forward; the SFD is the first pair of consecutive
   windows whose down-chirp correlation peak beats the up-chirp peak; stop if no preamble-like window appeared in
   the last 6. (First version stopped at the last window agreeing with bin 0: a payload header id 1 next to bin 0
   extended the "preamble" past the SFD and lost ~70 % of SF7 frames at -5 dB in the round-trip matrix; fixed.)
5. **CFO / timing**: u (preamble, average of the folded zero-padded spectra, padding 8, parabolic peak) and d (the
   two down-chirps): CFO = (u + d) / 2, tau = (d - u) / 2, |tau| <= N/4 picks the N/2 branch. Then the frame is
   re-extracted from the raw capture with the CFO removed and the start time applied inside the resampler
   (fractional delay is exact, no interpolation filter), and u, d are re-measured on the aligned grid twice. Last,
   the header block's fractional peaks give the residual dCFO - dtau modulo 4 bins (its ids are 4m+1; median of 8),
   combined with the re-measured d.
6. **Sampling drift**: only when the caller gives `carrier_hz` (one crystal for carrier and chip clock): windows
   step N + drift chips with drift = -CFO_bins x BW / carrier, rounded to half a chip per window. Not needed for
   the recordings (0.07 chips over a frame); needed for long SF12 frames from a 20 ppm radio (35 chips).
7. **Hamming policy**: hard decision. 4/7 and 4/8 decode to the nearest codeword (4/8 reports distance 2 as an
   error but still returns the nearest, lowest nibble on ties); 4/5 and 4/6 take the data bits and count a parity
   mismatch. The payload CRC is the verdict. No soft decoding (the sensitivity above is already at the datasheet
   figure).
8. **LDRO + long interleaving**: default `li_ldro="both"` (reduced first, full on a CRC failure); without a CRC
   only the configured reading can be used.
9. **Sync ids**: logged (`Frame.sync_ids`, read on the aligned grid), not checked: both the SX127x and the signed
   LR11x0 forms are accepted.
10. **Header acceptance**: checksum, length > 0, CR field 1..7 (5..7 = long interleaving).
11. **SNR**: `Frame.snr_db` = signal against noise in the channel bandwidth (mean folded peak over N x the mean
    other-bin power); `Frame.extra["peak_db"]` = peak bin against the mean of the other bins.
12. **Frames per buffer**: unlimited (`max_frames` caps); after a frame the scan resumes behind its last symbol.
13. **API**: `rx.receive(iq, fs, sf, bw, ldro=None, implicit=None, centre_offset_hz=0, carrier_hz=None,
    li_ldro="both", max_frames=None)` -> list of `Frame` (header failures included with `ok` False);
    `tx.frame_iq(payload, sf, bw, fs, cr, crc, ldro, implicit, long_interleaving, li_ldro, preamble, sync_word,
    signed_sync, t0_chips)`; `model.encode` / `model.decode` on chirp ids.

Not built in this pass: soft decoding, sync-word
filtering, multi-SF search in one call.

## Host pass (25 Dec 2026: the first application moved onto this package)

Done by someone other than the implementer, under the same rule: additions come from spec sections
(written as facts first), never from the earlier code. The earlier float modem (written with GPL references open) was
run only as a black box for the comparison below, then deleted.

Additions, each from `SPEC.md` section 14 (appended in this pass):

| addition | spec | what |
|---|---|---|
| `rx.Frame.snr_db` redefined | 14.2 | chip-rate dechirped payload windows (peak +-1 bin minus its floor share, over mean noise bin x N), extracted at 0.6 BW (`rx.SNR_CUTOFF`); the first definition (folded 2-sps spectrum) saturated near +3 dB |
| `modem.Modem` | (API convenience) | one radio configuration bundling encode / decode / frame_symbols / frame_iq / receive / airtime; the parameter object applications and fixed.py pass around |
| frame time base in callers | 14.1 | `start_s` + 2.25 symbols = start of the first payload symbol (the time an application logs) |
| header fields per frame | 14.3 | already provided by `model.decode_header` / `Decoded.li_ldro`; the application maps them to its own names |

Equivalence: both receivers over every LoRa recording then on hand (seven 21 Dec
LongFast captures at 919.875 MHz in 30 s chunks with 7 s overlap, a MeshCore narrow capture at 916.575 MHz, 25
short slices from a band census, the six recordings above, and the six GPL RN2483 vectors before their deletion). 119 jobs.

| recording | frames old / new | CRC-good old / new | bytes equal | payload start new - old |
|---|---|---|---|---|
| lora-20261221-153757 (5 min, LongFast) | 4 / 4 | 4 / 4 | 4 | < 1 us |
| lora-20261221-154258 | 0 / 0 | 0 / 0 | - | - |
| lora-20261221-154759 | 0 / 0 | 0 / 0 | - | - |
| lora-20261221-155301 | 0 / 0 | 0 / 0 | - | - |
| lora-20261221-155802 | 6 / 6 | 6 / 6 | 6 | < 1 us |
| lora-20261221-160303 | 4 / 4 | 4 / 4 | 4 | < 1 us |
| lora-20261221-162433 (6 min) | 4 / 4 | 4 / 4 | 4 | < 1 us |
| raw/mc916575-1419 (MeshCore narrow, 10 min) | 4 / 0 | 0 / 0 | - | - |
| census slices (25) | 25 / 25 | 25 / 25 | 25 | < 1 us |
| the six recordings above | 6 / 6 | 6 / 6 | 6 | < 1 us |
| GPL RN2483 vectors (6 files, 12 frames, 2 CRC off) | 12 / 12 | 10 / 10 | 10 | 1 us |

Disagreements: 4, all in the MeshCore narrow capture: the old receiver reported 4 detections with a failing header
checksum, random sync ids (17/96, 3/91, 76/41, 110/108) and a logged SNR of -15 to -17 dB = noise triggers, not
frames; amaranth_lora reports nothing there. No frame was decoded by one receiver and missed by the other; every
CRC-good payload is byte-identical.

Sensitivity on recorded air (spec 14.4): the six recorded frames (SF11 / 250 kHz) with added white noise to a
given in-channel SNR (powers measured inside +-BW/2), 6 noise draws each = 36 trials per point:

| SNR in BW (dB) | -14 | -16 | -17 | -18 | -19 | -20 | -22 |
|---|---|---|---|---|---|---|---|
| old CRC-good | 36 | 36 | 36 | 36 | 35 | 33 | 2 |
| amaranth_lora CRC-good | 36 | 36 | 36 | 36 | 35 | 29 | 2 |

Same floor within the trial noise (the -20 dB point differs by 4 of 36; under 0.5 dB on this curve's slope).

Logged SNR on real frames: amaranth_lora reads higher than the old receiver, which saturated near +20 dB. Against an
independent in-channel power ratio (FFT brick wall to +-BW/2, noise from the frame's lead): the SDR-transmitted frame 17.0 dB ->
old 14.5, amaranth_lora 18.7; strong frames (36-46 dB in channel on the 8-bit RTL-SDR) -> old 18-20, amaranth_lora 25-26 (amaranth_lora
saturates near +26 dB on these recordings). On the 25 census slices amaranth_lora reads 8.3 dB above the old values on
average (sd 2.7). The recordings' file names carry old-receiver values and understate the strong frames.

