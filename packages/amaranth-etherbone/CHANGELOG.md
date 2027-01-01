# Changelog

## 0.1.0 (unreleased)

First release.

- `codec`: Etherbone v1 encoder / decoder for 32-bit addresses and data (probes, records, padded and unpadded
  messages, reply records), builders for what libetherbone, LiteX and wishbone-tool send, and a reference slave over
  read / write callbacks (error shift register, SDB pointer, MSI config registers).
- `slave`: `EtherboneSlave`, a gateware Etherbone record engine (Amaranth 0.5) behind a request buffer, a reply
  sender and a user bus: header verdict, probe answer, record format check, writes / reads / config space, byte
  enables passed to the bus, status strobes; tested against the reference slave.
- `sdb`: SDB tables (interconnect, device and integration records) as bytes or 32-bit ROM words, and a decoder.
- docs/INTEROP.md: what libetherbone's tools, LiteX and wishbone-tool accept and expect.
- `host/ebrelay.py`, `host/ebgdb.py`: host tools beside the package: a TCP relay in `litex_server`'s framing for a slave
  on UDP (IPv4 or IPv6), and `wishbone-tool`'s GDB server through it with a restart for the tool's hang at start and a
  check that needs no gdb. Tests without the stock tools in `tests/test_host_tools.py`.
