# Changelog

## 0.1.0 (unreleased)

First release, split out of a private SDR project.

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
- `log_encode`: 8-codes-per-octave log encoding.
- numpy models for every block, bit-exact with the gateware; 64 tests.
