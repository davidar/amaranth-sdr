# amaranth-etherbone

[Etherbone](https://ohwr.org/project/etherbone-core) for [Amaranth HDL](https://amaranth-lang.org/) designs: the
protocol codec, a reference slave and SDB tables, so a gateware Etherbone slave can be tested against a model and
described to the stock tools (libetherbone's eb-* tools, LiteX's litex_client, wishbone-tool).

| Module | What it does |
|---|---|
| `amaranth_etherbone.codec` | Etherbone v1 messages with 32-bit addresses and data: `Record`, `encode`, `decode`, probes and probe replies, `reply_for` (the reply a slave sends for its reads), builders for the exact packets libetherbone, LiteX and wishbone-tool send, and `Slave(read, write)`, a reference slave over two callbacks |
| `amaranth_etherbone.sdb` | SDB tables (fpga-config-space): interconnect, one device record per window, optional integration record naming the design; `table`, `rom_words` (to initialise a ROM), `decode` |

Version 0.1.0 is pure Python (no Amaranth import, no other dependency): the codec and the SDB tables are what a
gateware slave's test bench and its ROM need. The gateware slave they were written for (a store-and-forward record
walker behind a UDP/IPv6 receiver, with its own address windows) is not in this release: it is tied to its transport
and its address map, and goes here once it is split into a transport-independent record engine.

Interoperability: [docs/INTEROP.md](docs/INTEROP.md) records what the stock tools accept and expect (padding, the
error register, SDB device ids, LiteX's bit-reversed record flags, wishbone-tool's banner handling and GDB server).

**Provenance.** This package implements the published Etherbone and SDB wire formats from the etherbone-core
specification (spec/spec.tex) and the fpga-config-space SDB specification, with etherbone-core's api/format sources
read for the details the text leaves open (record order, reply flags, probe reply). No code is derived from
etherbone-core (LGPL-3) or from LiteX: the encoder, decoder, reference slave and table builder are written here, and
the stock tools are used only as test partners.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-etherbone
pip install -e ".[test]"
python -m pytest -q                    # 10 tests, under a second
```

```python
from amaranth_etherbone import codec, sdb

req = codec.encode([codec.Record(writes=[0x1234], base_write=0x1000),
                    codec.Record(reads=[0x1000, 0x1004], base_ret=0x80)])
mem = {}
slave = codec.Slave(read=lambda a: (mem.get(a, 0), False),
                    write=lambda a, v, be: mem.__setitem__(a, v))
reply = codec.decode(slave.handle(req))
assert reply.records[0].writes == [0x1234, 0]

rom = sdb.rom_words([("regs", 0x1000, 0x1000), ("ram", 0x10000, 0x10000)],
                    vendor_id=0x8000_0000_0000_0001, interconnect_name="my-bus",
                    integration=("my-design", 1))       # 32-bit words for the slave's SDB ROM
```

## Codec

`Record(writes, base_write, reads, base_ret, be, flags)`: one record; `flags` takes the specification's bits
(`F_BCA`, `F_RCA`, `F_RFF`, `F_CYC`, `F_WCA`, `F_WFF`). `encode(records, nr=False, pad=True)`: with `pad` the 4 zero
bytes LiteX and wishbone-tool expect after the header (libetherbone reads them as an empty record). `decode` skips
empty records, so it reads both forms, and raises `EbError` on a bad magic, a runt or a record running past the end.
Only 32-bit widths are modelled.

`Slave(read, write, sdb_addr=0xF000_0000)`: `read(addr) -> (value, err)`, `write(addr, value, be) -> err`.
`handle(message) -> reply bytes or None` (no reply to a message without reads). Every bus operation shifts its error
bit into config register 0 (bit 0 = the last) across messages; config reads (RCA) return the error register (0/4), the
SDB address (8/12) and "MSI granted" = 2 (0x28/0x2C).

## SDB

`table(devices, vendor_id, interconnect_name, integration=None, date=None, version=1, bus_specific=0x04,
device_id=device_id_from_base)`: devices are `(name, base, size)`, names at most 19 ASCII characters. Device ids
default to base >> 8, which keeps two 1 KiB windows in one 4 KiB page apart (libetherbone's eb-find confuses them
with base >> 12). Dates are BCD (`bcd_date`).

## Licence

MIT (LICENSE).
