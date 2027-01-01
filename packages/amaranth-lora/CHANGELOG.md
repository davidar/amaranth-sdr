# Changelog

## 0.1.0 (unreleased)

First release.

- `model`: the LoRa bit chain both ways (whitening, payload CRC, explicit and implicit header, Hamming 4/5 to 4/8,
  diagonal interleaver, reduced-rate symbols, Gray mapping), low data rate optimisation, and the long interleaving
  that LR11x0 and SX128x radios send, with symbol counts equal to the SX1276 datasheet's formula.
- `tx`, `rx`, `modem`: waveform synthesis at any sample rate and a float numpy receiver for recorded baseband
  (detection, carrier and timing offset, sampling drift, several frames per capture), SF 7 to 12, any bandwidth.
- `gateware.fit`: `SlowRx` and `TxPlayer`, for a design clock much faster than the LoRa channel.
- `frames`: Meshtastic and MeshCore air-frame fields (no decryption).
- `fixed`: the integer model the gateware is compared with, value for value.
- `gateware`: `LoraRx` and `LoraTx` (Amaranth 0.5), a run-time-sized streaming FFT, and the receive bit chain.
- docs: the specification the code was written from (SPEC.md), implementer's notes for the host part and the
  gateware, and results against gr-lora_sdr, rpp0/gr-lora and pyLoRaPHY (INTEROP.md).
- tests/vectors: five frames as gr-lora_sdr's encoder sent them (chirp ids, no waveforms).
