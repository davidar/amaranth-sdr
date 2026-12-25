# BLE LE 1M PHY: receiver and modulator

The receiver gateware's output is **bit-identical** to the numpy model (`model.rx_model`) in every simulated
stream (bytes, crc_ok, rssi, sync position), so the model's long SNR, offset and noise runs stand for the
gateware. Hardware record: both blocks have run inside a complete design on an AD9361-based Kintex-7 board (29
receivers behind a polyphase channeliser at 120 MHz); see "On hardware" below.

## Files
| File | What |
|---|---|
| `rx.py` | `BleRx`: 4 MS/s I/Q in, dewhitened PDU bytes out, CRC check |
| `tx.py` | `BleTx`: PDU bytes in, 60 MS/s constant-envelope GFSK out |
| `csa.py` | `Csa2` and the channel selection references (`docs/CSA_NOTES.md`) |
| `model.py` | framing (preamble, AA, whitening, CRC-24), GFSK generator, channel/`Ddc` emulation, integer receiver model, bit-exact modulator model |
| `simutil.py` | simulator harnesses `run_rx`, `run_tx` |
| `tests/test_model.py`, `test_rx.py`, `test_tx.py`, `test_csa.py` | tests |
| `synth_check.py` | Verilog and a Yosys `synth_intel_alm -family cyclonev` count: `python -m amaranth_ble.synth_check OUTDIR` |

The `Ddc` named below is `amaranth_dsp.ddc.Ddc`, the per-channel down-converter these receivers were first built
behind (60 MS/s in, 4 MS/s out, one sample every 30 clocks at 120 MHz).

## Ports
`BleRx(hmax=4, cp_min=1600, caa_min=9000)`
- in: `i_in`, `q_in` (signed 16), `stb_in`. Named with `_in`, as the `Ddc` does, because `stb` is the
  byte-stream strobe out.
- in: `access_address: 32` (reset 0x8E89BED6), `channel_index: 6` (reset 37), `crc_init: 24`
  (reset 0x555555). Sampled at sync (whitening and CRC registers are loaded then); the AA is read
  continuously by the correlator.
- out: `data: 8`, `stb` (PDU bytes incl. the 2 header bytes; the CRC bytes are not output),
  `sof` (one clock at sync), `eof` (one clock after the last CRC bit), `crc_ok` (valid with `eof`,
  held), `rssi: 16` (valid from `sof`, held; a log code, see "Limitations").
- Input strobe spacing: needs >= 27 clocks (simulated bit-exact against the model at 27, one of four
  streams fails at 26); the Ddc delivers 30.
- The three config inputs are registered once inside BleRx (one clock of delay; they are meant to
  be static).

`BleTx()`
- in: `data: 8`, `valid`, `last`; out: `ready`. `ready` is high while the one-byte buffer is empty;
  the first byte starts the packet. The next byte must arrive within one byte time (8 us); on
  underrun the frame is closed early with the CRC of what was sent.
- in: `access_address`, `channel_index`, `crc_init` (same resets); channel index and CRC init are sampled as the
  packet starts, the access address is read as its bits go out (hold it for the packet).
- out: `i`, `q` (signed 16, 12-bit amplitude, |x| = 2047 within rounding), `stb` (every 2nd clock),
  `busy` (first byte accepted .. last sample out). 60 samples per air bit, nothing before the
  preamble or after the last CRC bit (no ramp).
- The CRC is always appended (there is no `gen_crc` flag as on the 802.15.4 modulator).
- Structure: `BleFramer` (byte buffer, bit generator: preamble, access address, whitened PDU, whitened CRC) in front
  of `amaranth_dsp.gfsk.GfskMod` at its defaults (ROM, phase accumulator, cosine table). `GfskMod.take` advances the
  framer, `sym_last` marks the final CRC bit; the packet starts (`begin`, `GfskMod.start`) on the first clock the
  modulator is idle with a byte buffered (`pending`), and `GfskMod.done` releases the byte stream for the next one.
- Until 22 Dec 2026 (before 0.1.0) `BleTx` also had a raw mode (`raw`, `lead`: carrier lead, then bare bytes) for
  other GFSK framings; it was removed: such framers sit beside a `BleFramer` in front of one `GfskMod`.

## Receiver structure and why
1. **Vectoring CORDIC**, iterative, 12 iterations (two clocks each: shift, then add; 26 clocks per sample): phase
   (16 bit) and magnitude. The discriminator built on it is amplitude-independent, so -30..-3 dBFS
   needs no AGC, and there are no multipliers anywhere in the block (0 DSP).
2. **Symbol-integrated discriminator** s[n] = (phi[n] - phi[n-4]) >> 4: the phase advance over one
   symbol, i.e. integrate-and-dump of the instantaneous frequency. +-1024 for a run of equal bits,
   about +-570 on the alternating preamble (Gaussian ISI), carrier offset as DC (150 kHz -> 614).
3. **Sync**: s goes into a 256 x 12 ring RAM. After every sample a serial correlator reads the 40
   taps of preamble + AA at that sample's phase (two read ports, 20 read slots plus one bubble):
   the DC is the mean of the 8 preamble taps (the preamble is balanced, so this is exact without
   knowing the amplitude: that is how carrier offset is handled); then the 32 AA taps are sliced
   against it (hard error count) and correlated soft. A candidate needs <= 4 AA bit errors, preamble
   alternation energy >= 1600 and soft AA correlation >= 9000 (nominal clean values about 4560 and
   24600). The best soft score among the first qualifying sample and the next two picks the
   symbol phase (one of four) and the DC level.
   Pipeline (rev 2, after Quartus showed 112 MHz): read addresses are counters, AA bits come from a
   local shift register loaded per sample, and the path is RAM -> register -> B1 (s - d and d - s,
   template bit picks) -> B2 (pair sum, bit errors) -> accumulate -> thresholds/metric -> compare
   with best -> commit, each stage one adder plus a small mux.
4. **Bits**: every fourth s sliced against that DC. No timing or DC tracking inside a packet: a
   255-byte PDU at 50 ppm drifts 0.4 samples, and an oracle DC gave no measurable gain (below).
   Dewhitening, LSB-first byte assembly and CRC-24 are bit-serial; the length byte (8 bits) sets
   where the CRC starts.

## What is verified against the specification, and how
References are to the Bluetooth Core Specification v5.4, Vol 6 (Low Energy Controller).
- **CRC-24** (Part B 3.1.1; poly x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1, register preset with
  CRCInit, PDU bits LSB first, CRC sent from position 23): `model.crc24_bytes` keeps the register as a
  reflected integer. `tests/test_model.py` transcribes the specification's shift register position by
  position and checks the two agree for six CRCInit values (symmetric and asymmetric) and PDU lengths 0-255,
  plus the zero residue over PDU + CRC.
- **CRC init bit order**: register position k = CRCInit bit k, which as a reflected integer is CRCInit
  reversed over all 24 bits. For 0x555555 every convention agrees; for asymmetric values (connections)
  it was confirmed on air: data-channel packets of live connections, followed with the CRCInit taken from
  their CONNECT_IND, decoded with good CRCs.
- **Whitening** (Part B 3.2; x^7 + x^4 + 1, position 0 = 1, positions 1..6 = channel index MSB..LSB,
  output from position 6): checked against a position-by-position transcription for all 40 channel
  indices, plus the period (127) and the sequence's recurrence.
- **Preamble** (Part B 2.1.1): 0xAA when AA bit 0 is 0, else 0x55 (the alternation continues into the AA).
  **AA byte order** (2.1.2): LSB first on air, so 0x8E89BED6 goes out as `aa d6 be 89 8e` with its preamble.
- **Channel selection #2** (Part B 4.5.8.3): the specification's sample data (Part C 3), in `test_csa.py`.
- Modulation (Part A 3.1): bit 1 = positive frequency deviation, h = 0.5, BT = 0.5. If a radio path
  swaps I and Q, every bit inverts and the AA never matches (a total failure, not a silent one).
- During development the CRC, whitening and preamble were also compared with published third-party
  vectors (a captured advertising packet and another implementation's whitening tables) and agreed; those
  comparisons are not shipped, since the specification is the source.

## What the tests cover
- Model: CRC, whitening and preamble checks above; modulator model vs float GFSK (phase error
  < 0.01 rad, envelope 2040..2055); clean decode at offsets -150..+150 kHz for PDU lengths
  2, 8, 39 and 257 bytes; SNR sweep; 0.1 s of noise.
- Receiver hardware (simulated, 30 clocks per sample, timing offset in 1/15-sample steps, random
  start phase, the Ddc's 27-tap BLE channel filter emulated): PDU lengths 0, 6, 17, 37 and 255 at
  +-150 kHz and -30/-3 dBFS; two packets 150 us apart on a data channel (custom AA, channel index
  12, asymmetric CRC init); a corrupted CRC (crc_ok = 0); wrong channel index (CRC fails); four
  packets at Eb/N0 13 dB (3 of 4 decode; the failures match the model bit for bit); 5000 samples of
  noise (no CRC pass); the hardware modulator's output through the channel model into the
  hardware receiver.
- Modulator hardware: bit-exact against `tx_model` (adv channel, a slow producer with 300-clock
  gaps between bytes, a data channel with preamble 0x55); one sample every second clock; an
  independent check that the per-symbol phase advance demodulates back to the air bits.

## Performance (model = hardware)
Eb/N0 defined at 60 MS/s before any filtering. PDUs of 2..39 bytes, offset uniform in +-150 kHz,
level uniform in -30..-3 dBFS, 100 packets per point:

| Eb/N0 | 10 dB | 12 dB | 14 dB | 16 dB |
|---|---|---|---|---|
| packets decoded | 18 % | 55 % | 90 % | 99 % |

So about **13 dB for 70 % packets (the spec's 30.8 % PER point) and 16 dB for 99 %**. This is an
ordinary limiter-discriminator result; detection is not the limit (91-96 % of packets synced at
11-13 dB), the bit decisions are. An oracle DC level did not help, so the gain left is in the
detector itself (matched filtering or a 3-symbol sequence decision), not in sync.

**Carrier offset**: full performance to +-150 kHz; at high SNR it decodes to +-200 kHz and fails
completely at +-250 kHz, where offset plus deviation reaches +-pi per symbol and the one-symbol
discriminator wraps (the Ddc's 0.55 MHz passband edge is close too). At 16 dB, +-200 kHz gives 23 %.

**False sync on noise**: 0 syncs (and 0 CRC passes) in 0.1 s of filtered noise in the model (400k
samples), none in the gateware's 5000-sample noise run. A false sync costs receiver time: it reads
a length and stays deaf for up to 2 ms. In simulation, interference from 802.15.4 or Wi-Fi was not tested;
on hardware, data-channel receivers sitting on empty channels were seen to sync on noise and interference
several times a second each (their CRCs fail, so nothing false gets through; see "Limitations").

## On hardware
Inside a complete receiver design on an AD9361-based Kintex-7 board (XC7K325T, 60 MS/s complex at 2429 MHz,
29 `BleRx` behind a polyphase channeliser or behind per-channel `Ddc`s, one `BleTx`), in an ordinary home
radio environment. Nothing was measured against reference test equipment.

- Advertising packets from commercial devices received continuously on channels 37 and 38 (a 10-hour soak
  had no CRC-valid packet that failed to parse).
- Connection following: data-channel packets of live connections decoded with good CRCs, with the access
  address and CRCInit from the CONNECT_IND programmed into a receiver and the channel predicted by algorithms
  #1 and #2, including channel-map and connection-parameter updates applied at their instants.
- The modulator's packets were decoded by the board's own receiver in over-the-air loopback, scan requests
  sent 150 us after an advertiser's packet were answered by that advertiser, and a link-layer controller
  running on a soft CPU in the same design used both blocks to connect to an off-the-shelf BLE peripheral,
  run GATT reads, writes and notifications, pair, bond, and re-encrypt the link with the stored key (see the
  README).
- The timing closure history: rev 1 reached 112 MHz in Quartus (Cyclone V, 29 receivers), limited by the
  correlator's AA term (bit-select mux + subtract + negate + add in one clock). Rev 2 splits that into
  one-adder stages and also splits the CORDIC step (barrel shift, then add/sub); the longest remaining
  stages are one 20-bit add/sub with a 2:1 select. Rev 2 closed timing at 120 MHz in Vivado on the
  xc7k325t with 29 receivers inside the complete design.

## Limitations and open questions
- Input strobe spacing: at least 27 clocks per sample (above). That margin is invisible in a timing report,
  and a different sample rate or clock breaks it without warning.
- One packet at a time per receiver; a packet that starts while the receiver is busy with a false
  sync is lost.
- No timing or DC tracking inside a packet (fine for 50 ppm and <= 257-byte PDUs, see above).
- `rssi` is a relative code, not dBm: an EMA (alpha 1/16, about the last 4 symbols of the AA) of the CORDIC
  magnitude, latched at sync and log-encoded with `amaranth_dsp.logenc`. Calibrating it to dBm needs the
  radio's gain and a reference.
- LE 2M, Coded PHY, and data-channel length fields beyond 8 bits: not handled. The header's
  length is used as 8 bits for every PDU.
- Noise triggers: the sync thresholds let empty channels sync on noise and interference several times a
  second per receiver on hardware; harmless (CRC fails) but each costs receiver time and output bandwidth. A
  higher threshold has not been evaluated.
- The modulator has no power ramp, and `busy` does not cover any inter-frame spacing; the top level
  owns T_IFS.
- Thresholds (`hmax`, `cp_min`, `caa_min`) were chosen from the model runs above, not tuned against
  real captures.

## Resources (Yosys 0.48 `synth_intel_alm -family cyclonev`, rough)
| Block | LUTs (ALUT2-6) | carry cells | FF | M10K | DSP |
|---|---|---|---|---|---|
| BleRx (rev 2) | 537 | 549 | 784 | 2 | 0 |
| BleTx | 140 | 42 | 119 | 5 | 0 |

The estimate for one BleRx is 500-800 ALMs (rev 2 adds about 280 pipeline FFs, which mostly pack into ALMs
already used), so roughly 15k-24k ALMs and 60 M10K for 30 receivers on a 5CEBA9 (113,560 ALMs, 1,220 M10K). The
two M10K are the duplicated 256 x 12 ring (one per read port); MLABs instead would cost about 100 ALMs (10
MLABs). Vendor tools pack better than this.
