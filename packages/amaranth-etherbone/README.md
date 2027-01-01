# amaranth-etherbone

[Etherbone](https://ohwr.org/project/etherbone-core) for [Amaranth HDL](https://amaranth-lang.org/) designs: the
protocol codec, a reference slave and SDB tables, so a gateware Etherbone slave can be tested against a model and
described to the stock tools (libetherbone's eb-* tools, LiteX's litex_client, wishbone-tool), and a gateware record
engine that executes Etherbone messages on a simple bus.

| Module | What it does |
|---|---|
| `amaranth_etherbone.codec` | Etherbone v1 messages with 32-bit addresses and data: `Record`, `encode`, `decode`, probes and probe replies, `reply_for` (the reply a slave sends for its reads), builders for the exact packets libetherbone, LiteX and wishbone-tool send, and `Slave(read, write)`, a reference slave over two callbacks |
| `amaranth_etherbone.slave` | `EtherboneSlave`, the gateware record engine (Amaranth): reads a received message from a buffer, walks the records, runs every operation on a small user bus, writes the reply for a sender; transport-independent (no UDP / IP / Ethernet) and map-independent (the user decodes addresses, SDB ROM included) |
| `amaranth_etherbone.sdb` | SDB tables (fpga-config-space): interconnect, one device record per window, optional integration record naming the design; `table`, `rom_words` (to initialise a ROM), `decode` |

`codec` and `sdb` are pure Python (no Amaranth import, no other dependency): they are what a gateware slave's test
bench and its ROM need, and what a host tool can import. `slave` needs Amaranth 0.5 (`pip install -e ".[gateware]"`);
the package's `__init__` does not import it.

Two host tools, in `host/`, are not part of the installed package (they import `codec`; run them from a checkout):

| File | What it does |
|---|---|
| `host/ebrelay.py` | a TCP front for a slave on UDP in `litex_server`'s framing, for the tools that only speak TCP or only IPv4 (LiteX's clients, `wishbone-tool --ethernet-tcp`); sends `litex_server`'s banner only to a client that waits for it |
| `host/ebgdb.py` | GDB on a VexRiscv core behind the slave: starts `wishbone-tool`'s GDB server through the relay (and again when it hangs at start, which it sometimes does), plus a small GDB remote protocol client that halts, reads the registers and a RAM word, and resumes, as a check that needs no gdb |

Interoperability: [docs/INTEROP.md](docs/INTEROP.md) records what the stock tools accept and expect (padding, the
error register, SDB device ids, LiteX's bit-reversed record flags, wishbone-tool's banner handling and GDB server).

**Provenance.** This package implements the published Etherbone and SDB wire formats from the etherbone-core
specification (spec/spec.tex) and the fpga-config-space SDB specification, with etherbone-core's api/format sources
read for the details the text leaves open (record order, reply flags, probe reply). No code is derived from
etherbone-core (LGPL-3) or from LiteX: the encoder, decoder, reference slave, gateware record engine and table builder
are written here, and the stock tools are used only as test partners.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-etherbone
pip install -e ".[test]"
python -m pytest -q                    # 24 tests, a few seconds (the slave's skip without Amaranth)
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

## Slave

```python
from amaranth_etherbone.slave import EtherboneSlave

eng = EtherboneSlave(depth=512, base=16, sdb_address=0xF000_0000)
# receiver: store the datagram, payload from word `base`; then pulse eng.start with eng.length / eng.header
# buffer: eng.rq_addr -> eng.rq_data one clock later (a Memory read port)
# sender: eng.o_data / eng.o_we, eng.o_send or eng.o_clear, eng.o_busy (still sending the previous reply)
# bus:    eng.bus_addr / bus_dat_w / bus_we / bus_sel from eng.bus_setup, eng.bus_stb until bus_ack or bus_err
```

`EtherboneSlave(depth, base=0, sdb_address=0)` runs one message at a time, store and forward: the header is judged
in the `start` clock (`start_ok`, `start_probe`, `start_bad`), probes are answered with the identifier echoed, every
record is checked against the message length before any is executed (a record running past the end drops the whole
message), then the records run in order, writes before reads, one bus operation at a time, each read record becoming
a reply write record. The config space (WCA / RCA) holds the error shift register, the SDB pointer and the MSI words,
as `codec.Slave` does; everything else is the user's bus, so windows, SDB ROM, stalls (a FIFO fence, a slow bridge)
and errors are the user's. Status strobes (`st_record`, `st_write`, `st_read`, `st_error`, `st_cfg`,
`st_bad_format`) feed counters. The module docstring has the timing and the byte layout; tests/test_slave.py runs
every record shape, probes, bad headers, maximum counts and the stock tools' exact packets against `codec.Slave`
with a stalling bus.

## SDB

`table(devices, vendor_id, interconnect_name, integration=None, date=None, version=1, bus_specific=0x04,
device_id=device_id_from_base)`: devices are `(name, base, size)`, names at most 19 ASCII characters. Device ids
default to base >> 8, which keeps two 1 KiB windows in one 4 KiB page apart (libetherbone's eb-find confuses them
with base >> 12). Dates are BCD (`bcd_date`).

## Licence

MIT (LICENSE).
