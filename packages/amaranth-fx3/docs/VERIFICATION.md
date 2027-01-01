# How amaranth-fx3 was checked

## Specification

The bus master is implemented from the written specification of the FX3 synchronous slave-FIFO protocol in
docs/PROTOCOL.md, which ships with the package and cites Infineon's documents for every protocol fact. The checks
below test the block against it.

## Checks that travel with the package

| check | where | what it shows | needs |
|---|---|---|---|
| unit tests | `tests/test_slavefifo.py` | arbitration order and skipping, enable hold, framing checker on concatenated / bad / boundary packets, packers, the whole-packet gate, parameter validation, 32-bit buffer framing, stream component elaboration, generation | Python, Amaranth |
| acceptance bench | `bench/sim-slavefifo.sh` (`gpif_tb.v` + `fx3_model.v`), run by `test_icarus_bench` | the generated Verilog against a pin-level FX3 model written from docs/PROTOCOL.md: four threads busy at once, packets of 1 to 4096 words, packets straddling buffers, the USB packet-multiple pad, bad headers, random back-pressure, three clock ratios; the model's protocol assertions (strobe rules, flag timing, watermark over-run, underflow/overflow) never fire; `+strict` also forbids unneeded pad words and junk half-words | Icarus Verilog 12+ |
| long packets, mixed block | `tests/test_longpackets.py`, `bench/long_tb.v` with `fx3_model.v` | `BufferGateStore` never runs dry inside a buffer, and the stock store does; `LongPacketSlaveFifo` and `MixedFlatSlaveFifo32` against the FX3 model with packets of one word to many buffers in both directions, at full rate and with a slow host and source, and with 256-word buffers: every word, every buffer boundary, PKTEND only at a packet's end, no protocol assertion | Python, Amaranth; Icarus Verilog for the FX3 model runs |
| bounded model check | `tests/formal/` (`gpif_bus.sv`, `test_formal.py`) | BusMaster with a 16-word buffer and an 8-word USB packet against a formal FX3 model, enable free: the FX3 contract holds and every word crosses once, in order, with the right boundaries, to depth 40 (default) or 60 (`-m slow`). Two negative controls must FAIL: read watermark 4, flag latency 3 | SymbiYosys, Yosys, yosys-abc; z3 for traces |

The FX3 model's defaults (watermarks 5/6, flag latency 2, 2 buffers per thread, socket switch 16 clocks) follow
docs/PROTOCOL.md section 2; `FLAG_LAT=3` and smaller watermarks are available as pessimistic cases and are expected
to fail.

## Checks not in the package (run where the block was first built)

- Coverage-guided fuzzing of the bus master and its clock-crossing FIFOs under Verilator, with a reference deframer
  and scoreboard; one finding (a clock-crossing reset domain) was fixed before this release.
- A clock-domain-crossing audit of the generated netlist (0 unsynchronised crossings).
- Hardware, as an example deployment: the block has moved every byte between a Kintex-7 and an FX3 (CYUSB3014) on a
  B210-class board (README "Board example") since 19 Dec 2026, including sustained 60 MS/s 16-bit complex streams
  (229 MB/s with four FX3 DMA buffers) and overnight soaks; an IFCLK phase sweep put the measured data eye at about 6 ns wide.

## Not covered

- Behaviour while one of the two clocks is stopped is argued (docs/PROTOCOL.md section 6), not model-checked.
- The 5-bit (thread + socket) address mode, flags other than the current-thread pair, and GPIF widths other than 32.
- Unbounded proof: k-induction does not converge without hand-written invariants for the stores.
