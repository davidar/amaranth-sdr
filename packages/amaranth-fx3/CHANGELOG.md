# Changelog

## 0.1.0 (unreleased)

First release.

- `SlaveFifo` (wiring component, `amaranth.lib.stream` packets, 64- or 32-bit) and `FlatSlaveFifo32` (flat ports,
  Verilog generator with FIFO-size variants) for the FX3 synchronous slave FIFO, 2-bit address, four threads.
- Parameters for the FX3 buffer size, the USB packet size (pad rule), the length-field position, buffer framing,
  thread addresses and clock-crossing FIFO depths; defaults match the logic as it ran on hardware.
- Pin-level FX3 model and acceptance bench (Icarus), bounded model check of the bus contract (SymbiYosys).
- `pin_regs` (`BusMaster`, `FlatSlaveFifo32`, `generate`, `--pin-regs`): the pads are driven by copies of the bus
  output registers (strobes, address, data, one turnaround register per pad) that nothing else reads, so the
  I/O tiles can take them; same logic and pin timing (unbounded proof that every copy equals its register,
  acceptance bench with `PIN_REGS=1`). Default off: netlists unchanged.
- `longpackets`: `BufferGateStore` and `LongPacketSlaveFifo`, FPGA -> host packets longer than an FX3 DMA buffer at full rate.
- `mixed`: `MixedFlatSlaveFifo32`, a flat-port block with one length-framed 64-bit thread pair and one pair of plain 32-bit
  packet streams on the bus clock.
- Throughput bench (`bench/sim-rate.sh`: IN-thread rate against the FX3 model's USB drain, per DMA buffer count),
  structural clock-domain-crossing lint and reset-domain check (`tests/formal/test_cdc.py`, Yosys), and a
  coverage-guided fuzzer with a C++ FX3 model (`fuzz/`, Verilator).
