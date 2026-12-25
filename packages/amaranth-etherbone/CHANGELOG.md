# Changelog

## 0.1.0 (unreleased)

First release.

- `codec`: Etherbone v1 encoder / decoder for 32-bit addresses and data (probes, records, padded and unpadded
  messages, reply records), builders for what libetherbone, LiteX and wishbone-tool send, and a reference slave over
  read / write callbacks (error shift register, SDB pointer, MSI config registers).
- `sdb`: SDB tables (interconnect, device and integration records) as bytes or 32-bit ROM words, and a decoder.
- docs/INTEROP.md: what libetherbone's tools, LiteX and wishbone-tool accept and expect.
