# amaranth-ad9361

The FPGA side of the Analog Devices AD9361 / AD9363 / AD9364 data port in **CMOS mode** (dual port, full duplex, DDR,
12 bits), in [Amaranth HDL](https://amaranth-lang.org/), for Xilinx 7-series FPGAs. One-channel (1R1T) and
two-channel (2R2T) operation switch at run time; the block derives the sample clock for the radio logic from
DATA_CLK and includes a pin guard that keeps the transmit pads high-impedance until enabled and proves while running
that the pads carry what the FPGA drives.

| Module | Block | What it does |
|---|---|---|
| `amaranth_ad9361.cmos` | `Ad9361Cmos` | `amaranth.lib.wiring.Component`: pad inputs, transmit pads as `IOPort`s, receive and transmit sample streams in a `radio` clock domain it drives, pin-guard controls and readbacks |
| | `CmosXilinx7` | The same with flat Verilog-style ports (`generate()` writes it) |
| | `CmosCore` | Every register of the block in one clock domain, without primitives: the unit the equivalence checks cover |
| | `FrameTrack` | The two-channel frame-tracking rule |

Implemented from the written specification in [docs/SPEC.md](docs/SPEC.md), which ships with the package, and
verified by the benches, unit tests and bounded equivalence check listed in [docs/VERIFICATION.md](docs/VERIFICATION.md).
Status: running on hardware in one-channel mode since December 2026 (see "Board example" below); two-channel mode is
simulated and checked, not yet run on hardware. Version 0.1.0; install it from this repository (below).

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-ad9361
pip install -e ".[test]"
python -m pytest -q                    # unit tests + a short equivalence check against the 0.1.0 golden (needs yosys)
python -m pytest -q -m slow            # the depth-40 equivalence check (about 3 minutes)
```

```python
from amaranth import Module, Signal
from amaranth.hdl import IOPort
from amaranth_ad9361 import Ad9361Cmos

m = Module()
m.submodules.adc = adc = Ad9361Cmos(IOPort(1, name="fb_clk"), IOPort(1, name="tx_frame"), IOPort(12, name="p0_d"))
acc = Signal(16)
m.d.radio += acc.eq(adc.rx.payload.ch1_i)        # one radio clock per sample time
m.d.comb += adc.tx.payload.ch1_i.eq(0)           # the transmit sample is taken on every radio clock
```

```sh
python -m amaranth_ad9361.cmos ad9361_cmos.v --core ad9361_cmos_core.v
```

Board-specific conventions are constructor parameters (docs/SPEC.md section 8): `index0_channel` (which AD9361
channel the flat ports' index 0 carries, default 2) and `tx_1r1t_source` (the one-channel transmit sample, default
`"ch2_if_nonzero"`), for `CmosCore`, `CmosXilinx7`, `generate()` and the command line; `Ad9361Cmos` names channels by
chip number and takes `tx_1r1t_source`.

Requires Python 3.11 or newer and Amaranth 0.5 (tested with Python 3.14, Amaranth 0.5.10, Yosys 0.72).

## Interface contract

**Pins** (docs/SPEC.md section 2): receive on P1_D[11:0] with DATA_CLK and RX_FRAME, transmit on P0_D[11:0]
with FB_CLK and TX_FRAME. I is captured at the falling edge of DATA_CLK, Q and RX_FRAME at the rising edge; FB_CLK is
forwarded with I in its high half. The chip's own data-port delays (registers 0x006/0x007) do the alignment; the
block adds no IDELAY. The AD9361 must be configured for CMOS, dual port, full duplex, with frame pulse mode as in
docs/SPEC.md (RX_FRAME high for channel 1 in 2R2T).

**Clocks**: one io clock (DATA_CLK through a BUFG) runs every register; the `radio` domain clock is DATA_CLK through
a BUFGCE, one pulse per sample time (DATA_CLK in 1R1T, half of it in 2R2T), phased so its edge always finds a whole
sample pair. The radio reset asserts with `areset` and releases on the third radio clock. When the AD9361 stops
DATA_CLK the radio domain stops with it: no clock, so no reset release, and nothing in the block changes;
`guard.io_tog` stops toggling, which a free-running clock elsewhere can watch.

**Samples**: `rx` is valid on every radio clock and has no back-pressure; `tx` must always hold a sample (zeros when
idle), taken on every radio clock. Latencies are fixed (docs/SPEC.md "Latency"). In one-channel mode both `rx`
channels carry the same sample, and the transmitted sample follows `tx_1r1t_source` (by default channel 2's when
non-zero, else channel 1's).

**Pin guard** (docs/SPEC.md section 6): transmit pads stay high-impedance until `guard.oe`, which can only take
effect while DATA_CLK runs; a test mode drives a chosen level on every lane; a running comparator counts compared and
mismatched periods (Gray-coded for a reader in another domain) and names the lanes that ever disagreed.

## Board example

The block was first built for a B210-class board (an AD9361 and a Kintex-7 XC7K325T), where it has carried every
sample at 60 MS/s since December 2026. That board is only an example; nothing in the package depends on it. Its
settings were:

- the defaults `index0_channel=2` (the flat ports' index 0 is AD9361 channel 2) and
  `tx_1r1t_source="ch2_if_nonzero"`, because the board's software numbers its channels that way;
- the AD9361 in CMOS, dual port, full duplex, with DATA_CLK at 60 MHz in one-channel mode;
- the chip's data-port delay registers (0x006/0x007) at the values the board's driver uses, no FPGA-side delay;
- pin locations and I/O standards from the board's own constraint file (not part of this package).

## Not included

LVDS mode, SPI and chip initialisation (use ADI's no-OS driver or similar), IDELAY-based alignment, PRBS checkers,
the AD9361's TDD/ENSM control pins, and non-Xilinx primitives. See docs/VERIFICATION.md for what has been checked.
