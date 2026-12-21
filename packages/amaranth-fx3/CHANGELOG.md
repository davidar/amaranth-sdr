# Changelog

## 0.1.0 (unreleased)

First release.

- `SlaveFifo` (wiring component, `amaranth.lib.stream` packets, 64- or 32-bit) and `FlatSlaveFifo32` (flat ports,
  Verilog generator with FIFO-size variants) for the FX3 synchronous slave FIFO, 2-bit address, four threads.
- Parameters for the FX3 buffer size, the USB packet size (pad rule), the length-field position, buffer framing,
  thread addresses and clock-crossing FIFO depths; defaults match the logic as it ran on hardware.
- Pin-level FX3 model and acceptance bench (Icarus), bounded model check of the bus contract (SymbiYosys).
- Throughput bench (`bench/sim-rate.sh`: IN-thread rate against the FX3 model's USB drain, per DMA buffer count),
  structural clock-domain-crossing lint and reset-domain check (`tests/formal/test_cdc.py`, Yosys), and a
  coverage-guided fuzzer with a C++ FX3 model (`fuzz/`, Verilator).
