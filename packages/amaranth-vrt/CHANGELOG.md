# Changelog

## 0.1.0 (unreleased)

First release.

- `codec`: VITA 49 IF data (sc16, sc12 link-efficient packing, big- or little-endian components) and IF context
  packets (RF reference, IF offset, gain, sample rate, payload format; any subset parsed), extension context packets
  with an application payload, TSI 3 sample-counter and TSI 1 UTC timestamps, `LossTracker`.
- `stream`: `VrtStream`, a gateware packetiser (Amaranth 0.5): chunking with whole-chunk drop, context cadence and
  takeover, sc12 and UTC build options, batching, and the `Framing` hooks (bare packets by default).
