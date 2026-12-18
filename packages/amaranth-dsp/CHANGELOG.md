# Changelog

## 0.1.0 (unreleased)

First release, split out of a private SDR project.

- `Ddc`: whole-MHz oscillator, order-4 CIC, serial symmetric FIR; `design_taps` for 802.15.4 (10 MS/s) and BLE
  (4 MS/s) channels.
- `Premix`: whole-MHz shift of the 60 MS/s window.
- `Pfb`: 2x oversampled polyphase filter bank with the frame rotation done inside; prototypes for 12 x 5 MHz and
  30 x 2 MHz banks.
- `Fft`: streaming prime-factor / mixed-radix FFT for any n built from 2, 3, 4 and 5, one sample per clock.
- `BankPower`, `BandMon`: per-bin power and ADC rail reports.
- `log_encode`: 8-codes-per-octave log encoding.
- numpy models for every block, bit-exact with the gateware; 47 tests.
