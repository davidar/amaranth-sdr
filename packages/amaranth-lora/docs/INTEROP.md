# LoRa PHY interop: this package against the tools around LoRa

Written 25 Dec 2026. A protocol block is tested against the tools that use the protocol, because those tools do not
always implement exactly to the specification. Subject: `amaranth_lora` (tx.py, rx.py, model.py, modem.py; docs/SPEC.md).

**Provenance.** Third-party tools were built from their published trees and run as black boxes: only their printed
output, their output files and their Python-level introspection (signatures, port names) were read. Nobody working on
this read their source, and nothing from them went into this package. The test harness imports the tools' Python
modules (GPL-3), so it is not part of this package.

## 1. Inventory

| tool | what | status here | how |
|---|---|---|---|
| gr-lora_sdr (EPFL TCL, tapparelj/gr-lora_sdr 862746d, 2026-01-05; GPL-3) | GNU Radio OOT, receiver + transmitter, SF 5-12, explicit/implicit header, CR 4/5-4/8, LDRO, sync word, soft decoding; the most used open LoRa PHY | RUNS (RX + TX) | built against the distribution's GNU Radio 3.10.12 into a local prefix; the harness drives the hier blocks `lora_sdr_lora_tx` / `lora_sdr_lora_rx` |
| gr-lora (rpp0, 90343d4, 2021-12-10; GPL-3) | GNU Radio OOT receiver (channeliser + decoder), no transmitter | RUNS (RX only) | same prefix; links log4cpp, which GR 3.10 dropped: the distribution's liblog4cpp5 unpacked locally (no root). Its Python wrapper forgets `import gnuradio.blocks` (import it first). |
| LoRa-SDR (myriadrf, Pothos) | Pothos blocks | CANNOT RUN: Pothos is not packaged for this distribution; building the Pothos framework for one test was not worth it |
| LoRaPHY (jkadbear, MATLAB) | MATLAB class | not run directly (no MATLAB; Octave not installed): covered by its Python translation (pyLoRaPHY, below) |
| sigutils / suscan / SigDigger | | no LoRa decoder found in their feature lists |
| inspectrum, URH | visual / generic | not decoders; not used |
| pyLoRaPHY (pip `lora-phy` 0.3.0, myzhang1029/pyLoRaPHY: Python translation of jkadbear/LoRaPHY, the MATLAB PHY checked against SX1276 hardware by its author) | encoder + modulator + receiver; no sync-word or LDRO argument (LDRO automatic) | RUNS (RX + TX) | a virtual environment (API from its docstrings / signatures). Other PyPI names checked: `pylora` (SX127x module driver), `lorapy` (LoRaWAN), `lora` (unrelated): no PHY |
| Semtech LoRa calculator | Windows / web airtime calculator | not run; it implements the SX1276 datasheet 4.1.1.7 formula, checked directly instead (section 4) |
| recordings (a Seeed T1000-E's long interleaving; not published) | | already pass (docs/NOTES.md) |

## 2. Method

Per case: two frames with the same random payload length (lengths cycle 1, 2, 5, 16, 33, 64, 128, 255; capped at 64
for SF >= 10 at 125 kHz), AWGN at 20 dB in-channel SNR unless the set says otherwise, 2 samples per chip (the tools'
default rate), random fractional start. Directions:
- **o2g**: `amaranth_lora.tx` -> file -> gr-lora_sdr RX configured with the same parameters. Pass = both payloads byte-exact
  on its output port.
- **o2r**: `amaranth_lora.tx` -> rpp0/gr-lora (`lora_receiver` with its channeliser; its bare decoder fails on any noise).
  Pass = both payloads found in its output.
- **g2o**: gr-lora_sdr TX -> file -> `amaranth_lora.rx`. Pass = both payloads decoded, CRC good; plus **symbol-exact**: the
  chirp ids our receiver demodulated equal `amaranth_lora.model.encode` of the same payload and settings.

Core matrix: SF 7-12 x BW 125/250/500 kHz x CR 1-4 x explicit/implicit x CRC on/off x LDRO auto/off/on x sync 0x12/0x34
= 1728 cases per direction. Side sets: SNR near sensitivity (sync 0x12, SF 7-12, BW 125, 6 frames), CFO, sync forms
(0x2B and 0xF2 in the SX127x and the signed LR11x0 form, mismatched sync words), long interleaving, sample rates.

## 3. Results

### 3.1 Core matrix (1728 cases x 2 frames per direction, 20 dB, 2 samples per chip)

| direction | pass | notes |
|---|---|---|
| gr-lora_sdr TX -> amaranth_lora RX (g2o) | **1728 / 1728**, symbol-exact **1728 / 1728** | every SF / BW / CR / header / CRC / LDRO / sync combination, lengths 1-255: their chirp ids are ours, padding included |
| amaranth_lora TX -> gr-lora_sdr RX (o2g) | 1460 / 1728; **1280 / 1296 for payloads >= 5 bytes** | all failures are gr-lora_sdr receiver limits (5.1): 1-byte CRC frames refused (192 of the 216 1-byte cases fail), frames whose payload + CRC fit in the first 8 symbols (single-block frames, 60 of the 216 2-byte cases, 12 of the >= 5-byte cases) lose the second of two back-to-back frames or spin; 4 sporadic single-frame misses (CRC off, 1 of 2 frames). Every frame it did output was byte-exact with CRC valid |
| amaranth_lora TX -> rpp0/gr-lora RX (o2r) | 1142 / 1728 | rpp0 limits (5.2): never checks the CRC, reports it whitened, flaky above 64-byte payloads and in implicit mode |
| pyLoRaPHY encoder -> amaranth_lora decoder | **2304 / 2304** (SF 7-12 x BW 125/250/500 x CR 1-4 x header x CRC x lengths 1, 2, 3, 5, 16, 33, 64, 255), CRC good, 0 codeword errors | bit chain only (no waveform) |
| pyLoRaPHY TX -> amaranth_lora RX | **1440 / 1440** (lengths 1-16) | waveform at 2 samples per chip, light noise |
| amaranth_lora TX -> pyLoRaPHY RX | **1440 / 1440** (lengths 1-16) | its CRC verdict equal to the transmitted CRC in every case |

gr-lora_sdr detail by length (o2g pass / cases): 1 byte 24 / 216, 2 bytes 156 / 216, 5 bytes 202 / 216, 16 B 215 /
216, 33 B 216 / 216, 64 B 287 / 288, 128 B 180 / 180, 255 B 180 / 180. By SF, BW, CR, LDRO and sync word the pass rates
are flat once the short-payload cases are set aside: no parameter of ours is a problem for it.

### 3.2 Near sensitivity (BW 125 kHz, CR 4/5, 16 bytes, 6 frames; limit = SX1276 datasheet demodulator SNR)

| SF | limit dB | gr-lora_sdr RX of our TX at limit / +3 / +6 dB | amaranth_lora RX of gr-lora_sdr TX at limit / +3 / +6 dB | rpp0 |
|---|---|---|---|---|
| 7 | -7.5 | 0 / 6 / 6 | 6 / 6 / 6 | 0 at all three |
| 8 | -10 | 1 / 6 / 6 | 6 / 6 / 6 | 0 |
| 9 | -12.5 | 1 / 6 / 6 | 6 / 6 / 6 | 0 |
| 10 | -15 | 1 / 6 / 6 | 6 / 6 / 6 | 0 |
| 11 | -17.5 | 2 / 6 / 6 | 6 / 6 / 6 | 0 |
| 12 | -20 | 2 / 6 / 6 | 6 / 6 / 6 | 0 |

amaranth_lora's receiver reaches the datasheet limit at every SF; gr-lora_sdr (hard decisions, its default) needs about 3 dB
more; rpp0 needs high SNR (it decodes our clean frames only above roughly +10 dB in its channel).

### 3.3 Carrier offset (BW 125 kHz, 16 bytes; frequency offset only, no sample-clock offset)

| SF | +2 kHz | -5 kHz | +10 kHz | -20 kHz | +30 kHz |
|---|---|---|---|---|---|
| gr-lora_sdr RX, SF 7 / 10 / 12 | 2 / 2 / 2 | 2 / 2 / 2 | 2 / 1 / 0 | 2 / 0 / 2 | 2 / 0 / 0 |
| amaranth_lora RX of gr-lora_sdr TX, SF 7 / 10 / 12 | 2 / 2 / 2 | 2 / 2 / 2 | 2 / 2 / 2 | 2 / 2 / 2 | 2 / 2 / 2 |

Two 20 ppm crystals at 915 MHz can be ~37 kHz apart: gr-lora_sdr loses frames from +-10 kHz at SF >= 10 (it is
designed around a smaller offset); amaranth_lora holds to +-30 kHz (24 % of the bandwidth).

### 3.4 Sync words

gr-lora_sdr checks them: our frames under a different sync word are dropped (0x12 vs 0x34, both directions, SF 7 and
11), and the LR11x0 signed form is dropped at SF 11 (0x2B as 16, 2008 and 0xF2 as 1928, 16); at SF 7 the signed 0x2B is
the same ids as the unsigned one and passes. Its transmitter sends the SX127x form (0x2B -> 16, 88; 0xF2 -> 120, 16),
which amaranth_lora receives (it logs ids and does not check). rpp0 decoded mismatched sync words in 5 of 6 cases.

### 3.5 Long interleaving (SF 7, 9, 11 x CR 4/5, 4/6, 4/8 at 250 kHz)

No tool decodes it: gr-lora_sdr reads the header (length right, "Coding rate: 5", header checksum valid), then fails the
payload CRC (9 / 9 cases); rpp0 outputs nothing. Expected: long interleaving is an LR11x0 / SX128x feature that these
SX127x-era implementations do not have. amaranth_lora's own evidence remains the T1000-E recordings.

### 3.6 Sample rates

gr-lora_sdr wants an integer number of samples per chip: at 1.024 MS/s for 125 kHz its transmitter writes nothing and
its receiver finds nothing. At SF 11-12 above 1 sample per chip its receiver stops with a GNU Radio scheduler error
("frame_sync requesting more input data than we can provide", 8196 > 8191) unless the block buffers are enlarged
(the harness sets 65536; this broke the first SF 11/12 runs at 4 samples per chip). With that, 1, 2 and 8 samples per chip
pass both ways. amaranth_lora takes any rate (its tests use 2.5 samples per chip).

## 4. Airtime (Semtech calculator stand-in)

`amaranth_lora.model.n_payload_symbols` against the SX1276 datasheet 4.1.1.7 formula for every SF 7-12 x length 1-255 x CR
1-4 x CRC x LDRO x header mode (48,960 combinations): identical everywhere (so `Modem.airtime_s` = the datasheet's
T_packet). gr-lora_sdr's transmitted frames have the same symbol counts (symbol-exact column).

## 5. Compatibility table (where the tools deviate)

| # | tool | behaviour | spec / amaranth_lora position | option? |
|---|---|---|---|---|
| 5.1a | gr-lora_sdr RX | refuses CRC on payloads < 2 bytes ("CRC not supported for payload smaller than 2 bytes"); its TX still sends such frames with the CRC our rule computes | O-S rule kept | none needed: a receiver that refuses its own frames is the tool's limit |
| 5.1b | gr-lora_sdr RX | single-block frames (payload + CRC within the first 8 symbols: 1-2 bytes, or 5 bytes implicit at SF 12): the second of two back-to-back frames is lost, also with its own TX; in noise it sometimes spins without output (the harness kills it after 90 s) | nothing to change | none |
| 5.1c | gr-lora_sdr RX | needs ~3 dB more SNR than the datasheet limit (hard decisions) and loses frames beyond ~+-10 kHz CFO at SF >= 10 | amaranth_lora is better on both | none |
| 5.1d | gr-lora_sdr RX | drops LR11x0 signed sync ids at SF >= 8 | a transmitter aimed at gr-lora_sdr users must use the SX127x form: `signed_sync=False` (the default of `tx.frame_iq` / `Modem`) | already an option |
| 5.1e | gr-lora_sdr | integer samples per chip only; SF 11-12 at >= 2 samples per chip needs bigger GNU Radio buffers | n/a | harness sets them |
| 5.1f | gr-lora_sdr / rpp0 | no long interleaving | LR11x0 feature, recordings only | none |
| 5.2a | rpp0/gr-lora | prints the CRC bytes XORed with the whitening sequence (`le-whitened` in the results; 1124 of the frames it found) and never checks them; ~10 % of the frames it found carry other CRC bytes (its decode errors, no FEC check) | 4.2: CRC not whitened (gr-lora_sdr, pyLoRaPHY and the T1000-E recordings agree) | none |
| 5.2b | rpp0/gr-lora | fails below roughly +10 dB, on > 64-byte payloads without CRC, often in implicit mode; its bare decoder (no channeliser) fails on any noise; the Python wrapper misses `import gnuradio.blocks` | n/a | none |
| 5.3a | pyLoRaPHY TX | pads the last block with different nibbles and emits extra blocks beyond the datasheet symbol count (e.g. SF 7 CR 4/5 16 bytes: 58 symbols vs 38) | 3.4 count = datasheet = gr-lora_sdr; padding is don't-care to every receiver | none |
| 5.3b | pyLoRaPHY | no sync-word or LDRO parameter | n/a | none |

Where amaranth_lora disagrees with two tools or the spec on a vector-settled fact: **nowhere found**, so no fix to amaranth_lora
came out of this pass (no failing-first test to write). The facts the tools confirm went into the spec as section 15.

## 6. Spec status after this pass

- Spec section 15 (new) lists what the tools confirm, tagged [I] (independent implementation, not a commercial radio).
- O-S: corroborated by two independent transmitters (gr-lora_sdr, pyLoRaPHY); stays open for a commercial radio.
- O-IH: implicit header matches gr-lora_sdr symbol for symbol both ways; stays open for a commercial radio.
- O-B: gr-lora_sdr's block-interleaved frames are symbol-identical to ours for every SF / CR / LDRO, and its authors
  validated it against SX127x radios (Tapparel 2020, in the spec's documents); and two recordings of a
  commercial radio's block-interleaved frames decode (SPEC.md section 11).
- No change to amaranth_lora's code: every disagreement found is a tool's limit or reading (section 5).
