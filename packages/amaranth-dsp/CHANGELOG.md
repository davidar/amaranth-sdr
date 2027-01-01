# Changelog

## 0.1.0 (unreleased)

First release, split out of a private SDR project.

- `gfsk`: `RawFramer`, bytes to `GfskMod`'s symbols with a carrier lead and nothing else.
- `splice`: `Combiner` (per-bin ratio tracker and selector), `RailGuard` (widened, delayed rail flag), `SplicePre`
  (the splice on raw samples) and `FrameMeta` (per-frame splice flags and peak levels), with clock-level models.
- `halfdec`: `HalfDec`, a half-band decimator by 2 for a complex stream, for rates below `TunableDdc`'s slowest.
- `gfsk_rx`: `gfsk_front`, the GFSK demodulator and sync search that amaranth-ble's `BleRx` is built on (CORDIC,
  symbol-integrated discriminator, serial correlator, slicer), with a 16-bit sync word as an option; `GfskSync`, the front end
  as a block; `GfskFramer`, framing set by inputs (whitening LFSR, bit order, fixed length or a length field; no CRC);
  `GfskRx`, the two behind a `TunableDdc`, with midpoint samples for symbol rates of half a DDC rate (1 Mbit/s from 60 MS/s).
  Checked on modulated packets in the CC1101 / CC2500 family's format and on a frame with 8 preamble bits and a 16-bit sync,
  at BLE's modulation index only.
- `Ddc`: whole-MHz oscillator, order-4 CIC, serial symmetric FIR; `design_taps` for 802.15.4 (10 MS/s) and BLE
  (4 MS/s) channels.
- `Premix`: whole-MHz shift of the 60 MS/s window.
- `Pfb`: 2x oversampled polyphase filter bank with the frame rotation done inside; prototypes for 12 x 5 MHz and
  30 x 2 MHz banks.
- `Interp`: transmit interpolator, halfband x2 (15 taps, 4 multipliers, images > 50 dB down for |f| < 0.4 fin) then
  order-4 CIC xR; pull interface (`stb` asks for a DAC sample, `take` reports an input consumed); `halfband=False`
  for odd ratios. Yosys (Xilinx 7-series, out of context): ratio 16 about 660 LUT / 980 FF / 4-8 DSP; ratio 15
  without halfband about 570 LUT / 770 FF / 0 DSP.
- `TunableDdc`: down-converter tuned at run time for an SDR stream: 32-bit phase-accumulator NCO (quarter-wave table,
  spurs <= -72 dBc), order-5 CIC with a run-time ratio R/2, 47-tap compensating FIR decimating by 2 with one coefficient
  set per ratio (passband within 0.03 dB to 80% of the output Nyquist, equal gain for every R); 16 rates from 7.5 MS/s
  to 250 kS/s; ratio changes clear and mute, increment changes are phase-continuous; `nearest_ratio`, `inc_for`,
  bit-exact `model`; 10 tests. Yosys (xc7, out of context) about 2,600 LUT + 52 RAM64M / 2,350 FF / 8 DSP / 2 RAMB18.
- `Fft`: streaming prime-factor / mixed-radix FFT for any n built from 2, 3, 4 and 5, one sample per clock.
- `BankPower`, `BandMon`: per-bin power and ADC rail reports.
- `ChannelBank`: one channeliser bank (`Pfb` + `Fft` + one register stage: right shift, saturation, one-hot strobe
  per bin on a shared i/q bus) for one receiver per bin; `bins_for`, bit-exact `channelbank_model`; prototypes by
  kind or explicit `m` / `taps` / `shift`; 8 tests. `stb_max_fanout` (also on `Pfb`): a MAX_FANOUT synthesis
  attribute on the strobe that clock-enables the whole FFT, so Vivado replicates its register; default none.
- `fold`: helpers for folded receivers (one pipelined datapath serving every bin of a bank in turn): `BinState`
  (per-bin registers in RAM with a named layout, and the read-modify-write schedule rule, `check_schedule`) and
  `TagDecoder` (tagged event records in one or more lanes to per-slot strobes plus a shared payload bus).
  `SlotState`: per-slot state of the event-rate blocks behind a fold in LUT RAM with combinational read ports
  (several named ports, each holding only its fields), per-lane writes, and a per-slot clear that matches a
  ResetInserter on the one-channel block clock for clock.
  `foldsim`: the matching verification harness (bank bus, schedule-exact playback, per-bin event comparison).
- `SlotCounters` (`slotcount`): per-slot event counters for a bank of receivers (acquisitions, good frames, any
  kinds): one LUT RAM word per slot, toggle flops and a one-slot-per-clock scanner with one adder per kind, vector or
  tagged events, counts read from the scanner's write-back stream; reset-less, wrapping; 7 tests.
- `log_encode`: 8-codes-per-octave log encoding.
- `NcoMix`: complex multiply by a numerically controlled oscillator (TunableDdc's 32-bit accumulator and
  quarter-wave table); mixer (e^-j) or derotator (e^+j), start phase loadable per burst, floor or rounded output,
  optional saturation; latency 4; `ncomix_golden`.
- `DecimFir`: decimating symmetric FIR for a complex stream: snapshot of the delay line every D inputs, the products
  (symmetric pairs through a pre-adder, zero taps skipped) spread over the D x period clocks on `lanes` multipliers
  per rail; exact accumulation, round half up, saturation; `decim_golden`. The Wi-Fi third-band filter (67 taps, /3,
  6 clocks per output) uses 4 lanes per rail.
- `Cordic`: pipelined CORDIC, vectoring or rotation per sample, 32-bit phase, iters + 1 clocks, a tag travels along;
  `cordic_golden`.
- `Viterbi`: soft-decision decoder for the K = 7 (133, 171) code: 16-bit wrapping metrics, 8 butterflies per clock
  (5 clocks a trellis step), decision RAM with sliding traceback (64 back, 32 out), terminated or best-state end,
  valid/ready input with zero for punctured positions; `viterbi_golden`.
- `GfskMod`: 2-FSK / GFSK modulator (bits in, constant-envelope complex baseband out): Gaussian (any BT) or
  rectangular frequency pulse over three symbols from a ROM, any modulation index and samples per symbol, phase
  accumulator into a cosine table; per-symbol carrier (phase hold) flag; optional run-time symbol rate (a table of
  ROM walk / hold pairs) and deviation scale, latched per frame; pull interface (`start`, `take`, `last`);
  `gfsk_model` bit-exact, `gfsk_float` reference. The symbol engine of amaranth-ble's `BleTx`, made generic.
- `PpsTime`: UTC seconds + sample ticks labelling every sample (VITA 49 TSI/TSF style) beside a free-running sample
  counter: arm at the next PPS edge, the measured samples per second, PPS presence, glitch rejection outside
  ±P/2^win_log2, flywheel holdover and the reacquisition phase error; `StampAnchor` for mapping a downstream block's
  short stamp counter to the sample counter; `PpsModel` event model and `label_from`; 15 tests.
- numpy models for every block, bit-exact with the gateware.
- `spec/Premix.md`: shifting a signal in frequency (the oscillator table and the complex multiply) as a literate
  Cryptol specification; `Premix` is formally proved against it, arithmetic included.
- `spec/Nco.md` (table in `spec/QuarterWave.cry`): the tunable oscillator as a literate Cryptol specification;
  `TunableDdc`'s oscillator is formally proved against it.
- `spec/Halfband.md`: doubling the sample rate (the interpolating halfband filter) as a literate Cryptol
  specification; `Halfband2` is formally proved against it at six sample widths.
- `spec/LogEncode.md`: the 8-bit logarithmic level code as a literate Cryptol specification; `log_encode` is formally
  proved against it.
- `host/ppsclock.py`: the host side of `ppstime` as a tool beside the package: the ppm estimate from PPS edges, UTC from
  NMEA RMC with arm / verify / arm again, labels in both directions, VITA 49 timestamp fields, and a model of the block
  for tests.
