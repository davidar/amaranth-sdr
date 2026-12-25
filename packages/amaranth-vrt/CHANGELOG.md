# Changelog

## 0.1.0 (unreleased)

First release.

- `codec`: VITA 49 IF data (sc16, sc12 link-efficient packing; big-endian components only, as VITA defines the
  payload: no reserved bit is used for a byte order) and IF context
  packets (RF reference, IF offset, gain, sample rate, payload format; any subset parsed), extension data packets
  (type 3) with an application payload, TSI 3 sample-counter and TSI 1 UTC timestamps, `LossTracker`.
- `stream`: `VrtStream`, a gateware packetiser (Amaranth 0.5): chunking with whole-chunk drop, context cadence and
  takeover, sc12 and UTC build options, batching, and the `Framing` hooks (bare packets by default). The 4-bit packet
  count is kept per packet stream (packet type, stream ID), as VITA 49 defines it; `LossTracker` checks it the same
  way.
- `read`: a tolerant reader for VITA 49 packets from other sources (class ID, any TSI / TSF, trailer, any CIF0
  field); `codec.parse` stays strict.
- `difi`: DIFI 1.2.1 sample-count profile packets (data, 27-word context, version), passing DIFI-Certification.
- docs/INTEROP.md: results against eleven third-party VRT / DIFI tools.
