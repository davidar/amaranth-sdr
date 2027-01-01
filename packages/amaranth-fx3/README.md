# amaranth-fx3

A bus master for the Cypress/Infineon EZ-USB FX3's GPIF II **synchronous slave FIFO**, in
[Amaranth HDL](https://amaranth-lang.org/). The FPGA drives the bus; the FX3 firmware exposes four DMA threads behind a
2-bit address, and the block turns them into four packet streams inside the FPGA: two from the USB host (data and
control) and two to it (data and responses), each across its own clock-crossing FIFO.

| Module | Block | What it does |
|---|---|---|
| `amaranth_fx3.slavefifo` | `SlaveFifo` | The whole block as an `amaranth.lib.wiring.Component`: a bus port (`BusSignature`) and four `amaranth.lib.stream` packet streams, 64 or 32 bits wide |
| | `FlatSlaveFifo32` | The same logic with flat Verilog-style ports and AXI-stream names, for instantiation from Verilog/VHDL (`generate()` writes it, with a parameterised wrapper) |
| | `BusMaster` | The bus state machine alone: round-robin arbitration, burst and single-word reads, writes with the USB packet-multiple padding rule |
| | `OutPath`, `InPath` | Host -> FPGA and FPGA -> host paths: local store, clock-crossing FIFO, framing checker, packers |
| | `FrameChecker`, `PacketStore`, `Packer`, `Unpacker` | The parts, usable on their own |
| `amaranth_fx3.longpackets` | `LongPacketSlaveFifo` | The block with a data IN thread for packets of any length, many FX3 buffers long included, at full rate (32-bit streams) |
| | `BufferGateStore` | That thread's store: opens when it holds the rest of the current FX3 buffer, or a whole packet |
| `amaranth_fx3.mixed` | `MixedFlatSlaveFifo32` | Flat ports like `FlatSlaveFifo32`: the data threads 64-bit and length-framed, the second pair plain 32-bit packet streams on the bus clock (`generate()` writes it) |

Implemented from the written specification in [docs/PROTOCOL.md](docs/PROTOCOL.md) (built on Infineon's documents),
which ships with the package, and verified by the unit tests, the pin-level FX3 model bench and the bounded model
check listed in [docs/VERIFICATION.md](docs/VERIFICATION.md). Status: running on hardware since December 2026 (see
"Board example" below). Version 0.1.0; install it from this repository (below).

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-fx3
pip install -e ".[test]"               # amaranth (with Yosys), pytest
python -m pytest -q                    # unit tests; the Icarus bench and the formal checks run when the tools are present
python -m pytest -q -m slow            # the depth-60 model check (minutes)
```

```python
from amaranth import Module
from amaranth.lib import wiring
from amaranth_fx3 import SlaveFifo

m = Module()
m.submodules.fx3 = fx3 = SlaveFifo(width=32, framing="buffer")   # one packet per host transfer, no header needed
# fx3.bus -> pins (IFCLK domain "gpif"); fx3.out_data / fx3.in_data are streams in domain "sync":
# wiring.connect(m, fx3.out_data, my_consumer.i); wiring.connect(m, my_producer.o, fx3.in_data)
```

```sh
python -m amaranth_fx3.slavefifo fx3_slave_fifo32.v --variant 12,12,5,5    # flat-port Verilog
```

Requires Python 3.11 or newer and Amaranth 0.5 (tested with Python 3.14, Amaranth 0.5.10, Yosys 0.72).
`bench/sim-slavefifo.sh` needs Icarus Verilog; `tests/formal` needs SymbiYosys and yosys-abc.

## Interface contract

**FX3 side** (docs/PROTOCOL.md): synchronous slave FIFO, 32-bit bus, 2-bit address, current-thread READY on CTL0 and
WATERMARK on CTL1, read watermark >= 5 and write watermark >= 6 words, the bus clock up to 100 MHz. The firmware's
DMA buffer size (`buffer_words`, default 4096 words = 16 KiB) and USB packet size (`usb_packet_words`, 256 = 1 KiB
at SuperSpeed, 128 at High Speed) are parameters and must match the firmware and the link.

**Packets**: with `framing="length"` (default) each host -> FPGA packet starts with a word whose bits [15:0] give
its length in bytes (`length_field` moves it), so one host transfer may carry several packets and a corrupt header
is reported on `error` and skipped. With `framing="buffer"` (32-bit only) each host transfer is one packet. FPGA ->
host packets end with `last`; each becomes one short USB transfer (plus one padding word when its length is a
non-zero multiple of the USB packet size and smaller than a buffer).

**Clocks and resets**: two domains, `bus_domain` (default "gpif", the clock forwarded to the FX3) and
`stream_domain` (default "sync"), related or not. A bus reset idles the bus and clears the local stores and the
FIFOs; it does not reset the FX3 (docs/PROTOCOL.md section 6). Pin buffers, the forwarded clock and its phase, and
timing constraints are the board's job: every bus signal is registered inside, and at 100 MHz a phase-shifted
forwarded clock is usually needed to meet the FX3's datasheet output timing.

**Throughput**: up to one 32-bit word per bus clock per transaction (400 MB/s at 100 MHz), less arbitration and
address settling. Sustained rates depend on the FX3 firmware's DMA buffer count: with two buffers per thread, a
stream sharing an IN thread with many tiny packets is limited by buffer switching (docs/PROTOCOL.md section 2).

## Long packets and mixed framing

`InPath` holds an IN packet until it is whole, so a packet longer than its store leaves about one word per arbitration
round. `BufferGateStore(buffer_words, depth)` opens as soon as it holds the words still missing from the FX3's current
buffer, so each buffer is written in one burst and PKTEND comes only with the packet's last word. Its source runs on the
bus clock. `LongPacketSlaveFifo` is the whole block around it; it was made for the NTBs of a USB CDC-NCM function (up to 64 KiB;
see [amaranth-ncm](../amaranth-ncm)), but does not look inside a packet. Against the FX3 model it keeps the bus above
0.95 words per clock with packets of 32 and 64 KB. A packet whose last, partly filled buffer ends on a multiple of the
USB packet size still gets the pad word: avoid that length if the host must see the exact size.

`MixedFlatSlaveFifo32` carries two kinds of traffic: threads 0/1 as in `FlatSlaveFifo32`, threads 2/3 as 32-bit streams
with one packet per FX3 buffer towards the FPGA (`nout_*`) and whole packets towards the host (`nin_*`, up to `nin_depth`
words). `nin_level` shows how full the IN store is.

```sh
python -m amaranth_fx3.mixed fx3_slave_fifo32_mixed.v
```

`BufferGateStore` and `MixedFlatSlaveFifo32` have run on the board below; `LongPacketSlaveFifo` as a whole only in simulation.

## Board example

The block was first built for a B210-class board (a Kintex-7 XC7K325T and an FX3 CYUSB3014 on USB 3), where it has
carried every byte since December 2026, including sustained 229 MB/s streams. That board is only an example; nothing
in the package depends on it. Its settings were:

- the default thread addresses (OUT data 0, IN data 1, OUT control 2, IN response 3) and sizes (`buffer_words=4096`,
  `usb_packet_words=256`), matching that board's FX3 firmware: 16 KiB DMA buffers, watermarks 5 (OUT) and 6 (IN),
  burst length 1, and four DMA buffers per data thread for full-rate streams;
- `width=64`, `framing="length"` (a host protocol whose packets carry their byte length in bits [15:0] of the first
  word);
- a 100 MHz bus clock forwarded through an ODDR with an MMCM phase shift chosen by sweeping the data eye on the board,
  and pin constraints from the board's own constraint file (not part of this package).

## Not included

The FX3 firmware, pin assignments and constraints for any board, the 5-bit (thread + socket) address mode, and
asynchronous slave FIFO mode. See docs/VERIFICATION.md for what has and has not been checked.
