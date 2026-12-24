# Coverage-guided fuzzing of FlatSlaveFifo32

An RFUZZ-style fuzzer: the block (variant 12/12/5/5) is compiled by Verilator with `--coverage-line
--coverage-toggle` and driven by `gpif_harness.cpp`, which holds a pin-level C++ model of the FX3 synchronous slave
FIFO (after `bench/fx3_model.v`: the same flag pipeline, held-transfer and auto-commit rules and assertion list). The
harness reads Verilator's coverage counters directly; coverage is judged the AFL way (counter buckets 1, 2, 3, 4-7,
8-15, 16-31, 32-127, 128+) and a trace is kept when it reaches a new point or bucket.

```
python fuzz/build.py                                  # build (rebuilds when the sources change); needs verilator
python fuzz/fuzz.py --minutes 30 --jobs 8 --fresh     # fuzz, then minimise one reproducer per signature
python fuzz/fuzz.py --replay T.json [--log L]         # verdict + log for one trace
python fuzz/fuzz.py --minimise T.json                 # writes T.min.json
python fuzz/fuzz.py --coverage                        # seeds vs corpus coverage table
python -m pytest fuzz -q                              # seeds, reproducers, 30 s smoke
```

`HDL_BIN=dir` puts a tool prefix first on PATH; state lives in `fuzz/build/` (`FUZZ_BUILD` to move it). The JSON
trace form is documented at the top of `traces.py`; the binary form in the harness header.

## Knobs and oracles

FX3 timing is per trace: flag latency (2), read and write watermarks (5 and 6), IN buffers (1-4), buffer-switch
time (2-68 clocks, the datasheet's tSSD range) and host collection delay. Out-of-contract knobs (flag latency 3,
smaller watermarks, one-clock READY/WATERMARK drops) are allowed only with trace flag b0 (`FX3_FUZZ_OOC=1` in the
environment sets it on every seed); their findings are prefixed `ooc_`.

- **FX3 protocol**: the assertions of `fx3_model.v`, the block's own address-change spacing (5 edges after a read,
  3 after a write or PKTEND, 5 from an address change to a strobe), and write strobes only while the FPGA drives the bus; both ends
  never drive at once (`dut_oe` is brought out by `gpif_wrap.v`).
- **OUT integrity**: a reference FrameChecker over the committed FX3 buffers gives the exact word stream and bad
  header count; delivered packets must match word for word, and `bus_error` pulses must equal the bad headers.
- **IN integrity**: data equals the Unpacker's expected words; PKTEND on the last word (or the following pad word on
  a 1 KiB multiple); a full buffer commits by itself.
- **Debug flags** stay clear; **liveness**: everything committed or offered gets through after the drain.

Resets are aligned by default (`gpif_rst` and `fifo_rst` together, nothing offered for 4 FIFO clocks after the
release); trace flag b1 frees them, b2 keeps them aligned but offers at once.

## Findings

- **G2 (fixed)**: an IN beat offered as the reset ends lost its first word. The Unpacker ran in the `fifo` domain
  and left reset two FIFO clocks before the CDC FIFO it writes (whose reset also takes the synchronised
  `gpif_rst`). Seen only with the FIFO clock 8x slower than the bus clock. The Unpacker now runs in `fx`;
  `repro/g2_in_beat_at_reset_release.json` must produce no finding, and `tests/formal/test_cdc.py` checks the reset
  domain structurally.
- **G1 (contract)**: releasing `gpif_rst` before `fifo_rst` lets the bus side pop OUT words into a CDC FIFO whose
  write side is still in reset; they are lost. Release both resets together.

Out of contract, each of these breaks the block (no margin below the firmware's watermarks and the datasheet's flag
latency, and glitch-free flags assumed): read watermark 2-4, flag latency 3, write watermark 2, one-clock
READY/WATERMARK glitches. Within the contract, a 62-minute campaign (76,000 traces: every packet size 1-4096 words,
1-4 IN buffers, slow hosts, bad headers, `gpif_enb` toggles, FIFO clocks 12.5-333 MHz) found nothing beyond G1 and G2.
