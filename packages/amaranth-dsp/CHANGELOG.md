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
- `Fft`: streaming prime-factor / mixed-radix FFT for any n built from 2, 3, 4 and 5, one sample per clock.
- `BankPower`, `BandMon`: per-bin power and ADC rail reports.
- `log_encode`: 8-codes-per-octave log encoding.
- numpy models for every block, bit-exact with the gateware; 47 tests.
