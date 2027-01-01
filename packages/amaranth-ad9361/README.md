# amaranth-ad9361

The FPGA side of the Analog Devices AD9361 / AD9363 / AD9364 data port, in [Amaranth HDL](https://amaranth-lang.org/),
for Xilinx 7-series FPGAs, in both of the chip's interface modes:

- **CMOS mode** (dual port, full duplex, DDR, 12 bits): one-channel (1R1T) and two-channel (2R2T) operation switch
  at run time; the block derives the sample clock for the radio logic from DATA_CLK and includes a pin guard that
  keeps the transmit pads high-impedance until enabled and proves while running that the pads carry what the FPGA
  drives.
- **LVDS mode** (dual port, full duplex, DDR, 6 pairs, two channels): SERDES-based, with per-lane delay taps, an
  automatic frame search, and a checker for the chip's loopback and test patterns so that the host can calibrate the
  taps. See "LVDS variant" below.

Beside the data port, `amaranth_ad9361.tx` has three transmit-side blocks that work with either mode: `TxRate`
(host samples at a lower rate, interpolated to the DAC rate), `IqGuard` (a watchdog that cuts a streamed transmit
path's over-long or starved bursts and caps its duty) and `HostWdt` (a latched host-liveness watchdog). See
"Transmit-side blocks" below.

On the control side, `amaranth_ad9361.spi.SpiMaster` (a batched SPI master for the chip's register port, with a snoop
tap of completed writes and a background poll) and `amaranth_ad9361.gpio.GpioAtr` (automatic transmit/receive control
of the front-end GPIO, with a transmit permit) let gateware share the chip with the host; `amaranth_ad9361.rxgain`
recovers the receive gain the host set from the SPI traffic, and `amaranth_ad9361.loseq.LoSeq` recalls fast-lock
profiles (LO moves) from gateware between the host's SPI messages. See "Control-side blocks"
below.

| Module | Block | What it does |
|---|---|---|
| `amaranth_ad9361.cmos` | `Ad9361Cmos` | `amaranth.lib.wiring.Component`: pad inputs, transmit pads as `IOPort`s, receive and transmit sample streams in a `radio` clock domain it drives, pin-guard controls and readbacks |
| | `CmosXilinx7` | The same with flat Verilog-style ports (`generate()` writes it) |
| | `CmosCore` | Every register of the block in one clock domain, without primitives: the unit the equivalence checks cover |
| | `FrameTrack` | The two-channel frame-tracking rule |
| `amaranth_ad9361.lvds` | `Ad9361Lvds` | Component: receive pairs in, transmit pairs as `IOPort`s, receive and transmit sample streams in a `radio` domain it drives, status, checker, delay-tap and pin-guard interfaces |
| | `LvdsXilinx7` | The same with flat Verilog-style ports (`generate()` writes it) |
| | `LvdsCore` | Every register of the block, without primitives: the unit the equivalence check covers |
| `amaranth_ad9361.tx` | `TxRate` | A transmit sample stream at one of several host rates, interpolated to one DAC sample per radio clock, with a keying tail (needs amaranth-dsp) |
| | `IqGuard` | Watchdog and duty ceiling for a streamed transmit path: cuts long key-downs and starved bursts |
| | `HostWdt` | Host-liveness watchdog: trips after a silent interval, latched until re-armed |
| `amaranth_ad9361.spi` | `SpiMaster` | Batched SPI to the AD9361 (and a mode-0 device on a second select): tagged messages, one reply each, a snoop tap of completed writes, a background register poll |
| `amaranth_ad9361.gpio` | `GpioAtr` | Front-end GPIO of two chains from ATR state registers, with an optional transmit permit on the amplifier enables |
| `amaranth_ad9361.rxgain` | `RxGainPath` | The manual gain index the host last wrote to a receiver (with an AGC/reset-aware valid bit), from the SPI snoop, in another clock domain (`RxGainSnoop` + `GainXfer`) |
| `amaranth_ad9361.gainstep` | `GainStepper` | One receive chain's gain stepped down by CTRL_IN pulses while the radio transmits and back after a holdoff, open loop (the chip's pin-controlled manual gain); port list and rules in the module docstring. Has run on an AD9361 board; the tests here are simulation |
| `amaranth_ad9361.loseq` | `LoSeq` | Fast-lock profile recalls (RX/TX LO and RX port) inserted between host SPI messages, with a gate output, dwell, timed starts, epoch counting and event words |

The CMOS interface is implemented from the written specification in [docs/SPEC.md](docs/SPEC.md), the LVDS
interface from the AD9361 documentation and an internal behavioural specification, summarised in
[docs/LVDS.md](docs/LVDS.md); both ship with the package and are verified by the benches, unit tests and bounded
equivalence checks listed in [docs/VERIFICATION.md](docs/VERIFICATION.md).
Status: CMOS running on hardware in one-channel mode since December 2026 (see "Board example" below; two-channel mode
is simulated and checked, not yet run on hardware); LVDS running on hardware in two-channel mode since December 2026
("LVDS variant" below). Version 0.1.0; install it from this repository (below).

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-ad9361
pip install -e ".[test]"
python -m pytest -q                    # unit tests + short equivalence checks against the 0.1.0 goldens (needs yosys)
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
python -m amaranth_ad9361.lvds ad9361_lvds.v --core ad9361_lvds_core.v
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

## LVDS variant

`amaranth_ad9361.lvds` drives the AD9361's LVDS data port in two-channel mode (2R2T): six receive pairs plus
RX_FRAME and DATA_CLK in, six transmit pairs plus TX_FRAME and FB_CLK out, 8 DDR bits per lane per sample period (one
12-bit complex sample of each channel per period, 240 MHz DATA_CLK for 60 MS/s). The behaviour, cycle by cycle, is in
[docs/LVDS.md](docs/LVDS.md).

```python
from amaranth import ClockDomain, Module, Signal
from amaranth.hdl import IOPort
from amaranth_ad9361 import Ad9361Lvds

m = Module()
m.domains.sync = ClockDomain()                   # 100 MHz: delay reference PLL input and tap-load clock
pads = [IOPort(w, name=n) for n, w in (("fb_clk_p", 1), ("fb_clk_n", 1), ("tx_frame_p", 1), ("tx_frame_n", 1),
                                       ("tx_d_p", 6), ("tx_d_n", 6))]
m.submodules.adc = adc = Ad9361Lvds(*pads)       # the rx_* pairs are input members
acc = Signal(13)
m.d.radio += acc.eq(adc.rx.payload.ch1_i + adc.rx.payload.ch2_i)   # both channels, same instant, every radio clock
```

What it provides:

- **Clocks**: DATA_CLK through a BUFIO (serial side) and a BUFR / 4 (parallel side); a BUFG copy of the BUFR clock is
  the `radio` domain, one clock per sample period. The parallel-to-radio hand-over is taken on the radio clock's
  falling edge, so the BUFG's insertion delay does not cost hold margin. A PLL makes the 200 MHz delay reference from
  a 100 MHz clock.
- **Receive**: ISERDESE2 behind IDELAYE2 on every lane; a frame search that issues BITSLIP until RX_FRAME reads
  `1111 0000` and keeps checking it; both channels out on the same radio clock with a fixed latency (one radio period
  after the deserialiser), with per-channel rail flags against a programmable threshold and counters for frame errors,
  alignment changes and slips.
- **Transmit**: one sample stream for one channel (by default AD9361 channel 2), with the other channel parked at 0
  or, for loopback tests, carrying the complement; fixed latency; FB_CLK forwarded through its own OSERDES and delay.
- **Calibration support**: three tap groups (receive, transmit data/frame, FB_CLK), loadable at run time; a
  24-bit generator and a checker that counts failures per channel, either in data-port loopback or against the chip's
  receive PRBS test pattern. docs/LVDS.md section 10 gives the procedure.
- **Pin guard**: the transmit pairs are high-impedance until enabled (combinationally, clock or not), a test mode
  drives a chosen level on every lane, and both pad directions can be read back.
- **Parameters** with the first board's values as defaults: `chain_a_channel` (which chip channel the chain-A ports
  and the transmit input use, default 2), `taps` (power-up taps, default (8, 14, 1)), `iodelay_group`, and
  `sync_wait` (frame-search start wait).

On hardware: the block runs on the board of the CMOS example above, with the AD9361 in LVDS 2R2T at 60 MS/s (DATA_CLK
240 MHz, the chip's maximum). The receive eye measured with the chip's PRBS was 14 to 15 taps of 78 ps (about 1.1 to
1.2 ns of the 2.08 ns bit); the transmit calibration through the chip's data-port loopback found FB_CLK taps 1 to 4
and a data window of 18 to 20 taps. The window position moved between cold starts, so the host calibrates at every
start. Loopback and PRBS self-tests passed on both channels at the calibrated taps, and both receive chains decoded
live over-the-air traffic at the same time.

Not included in the LVDS variant: one-channel (1R1T) operation (the frame search never aligns to 1R1T framing; see
docs/LVDS.md 5.5), transmitting two independent channels, polarity correction (set the chip's LVDS invert registers),
and non-Xilinx primitives.

## Transmit-side blocks

`amaranth_ad9361.tx` ([docs/TX.md](docs/TX.md)) holds three blocks that sit between the host's samples and the data
port's transmit input:

- `TxRate(rates=(1, 4, 8, 16, 30, 60), tail_clocks=4095, in_bits=16, out_bits=12, domain="radio")`: one
  `amaranth_dsp.interp.Interp` per ratio, picked by `sel`; the source advances on `adv`; `dac_i`/`dac_q`, `use` (this
  path drives the DAC) and `active` (key the transmitter: the burst plus `tail_clocks`). Install the `tx` extra or
  amaranth-dsp for it.
- `IqGuard(len_shift=16, idle_shift=12, hold_clocks=2**20, window_log2=30, len_default=256, idle_default=64,
  len_bits=12, idle_bits=8)`: inputs `busy`, `starved`, `chain`, `len_lim`, `idle_lim`; output `hold` (with `cut`,
  `duty_block` and one-clock events). A key-down longer than the burst limit, a burst starved longer than the
  starvation limit, or more than half of an aligned window on air raises `hold`; a cut lasts at least `hold_clocks`
  and until the burst is down. There is no off switch.
- `HostWdt(unit_log2=20, timeout_bits=16, count_bits=8)`: `timeout` (0 = off), `feed`, `load`; `tripped` is set
  exactly `timeout` x 2**`unit_log2` clocks after the last feed or load and stays set until the next load.
  `hostwdt_units(seconds, clk_hz)` computes the timeout.

```python
from amaranth.hdl import DomainRenamer
from amaranth_ad9361.tx import IqGuard, TxRate

# `player` stands for your sample source (timed bursts from the host); dac_use / tx_key go to the DAC mux and
# the transmit enable
m.submodules.rate = rate = TxRate()                                    # "radio" domain
m.submodules.guard = guard = DomainRenamer({"sync": "radio"})(IqGuard())
m.d.comb += [rate.tx_i.eq(player.i), rate.tx_q.eq(player.q), rate.tx_stb.eq(player.stb),
             rate.tx_active.eq(player.active), player.next.eq(rate.adv),
             guard.busy.eq(player.active), guard.starved.eq(player.starved), guard.chain.eq(rate.active),
             player.flush.eq(guard.hold),
             dac_use.eq(rate.use & ~guard.hold), tx_key.eq(rate.active & ~guard.hold)]
```

IqGuard and HostWdt are safety nets, not proofs of safe transmission: they only raise a signal, and each transmit
path must be gated by it. docs/TX.md states exactly what each one guarantees and what it does not.

## Control-side blocks

[docs/CONTROL.md](docs/CONTROL.md) describes them in full.

- `SpiMaster(op_depth=1024, max_results=31, clocks_per_us=100, snoop=False, poll=False, poll_div_min=9,
  poll_regs=(0x287, 0x247), reply_type=0)`: ops in (`op_valid`, `op_data`, `op_last`, `op_tag`; build them with
  `spi_write`, `spi_read`, `spi_wait`), pins `sclk`, `mosi`, `miso`, `sen[1:0]`, divider `div`; the reply by index
  (`r_valid`, `r_idx`, `r_data`, `r_done`). The AD9361 is driven on its own edges (launch at the rising edge, sample
  at the falling edge, UG-570); select 1 gets SPI mode 0. `snoop=True` adds `wr_stb`/`wr_word` (each completed
  AD9361 op) and `busy_wr`/`cur_word`; `poll=True` adds a one-byte read slipped in between host messages
  (`poll_req`/`poll_urg`/`poll_rx` in, `poll_done`/`poll_data` out) that moves no host-visible state.
- `GpioAtr(permit=False, tx_en_mask=None)`: `fe0`/`fe1` from `idle`/`rx`/`tx`/`fdx`/`manual` and `ctl`
  (`ATR_HOLD`, `ATR_RX_ON`, `ATR_MANUAL_ON`, `ATR_FROM_PHY`, `ATR_FROM_TXIQ`), the two sources' activity, `swap` and
  `kill`; with `permit=True` the `tx_en_mask` bits stay off unless a permitted transmit state is selected.
- `RxGainPath(o_domain="fast", rx=2)`: `wr_stb`/`wr_word` from `SpiMaster`'s snoop and `resetb` in, `value` =
  `{valid, index[6:0]}` in `o_domain` (and `value_sync`). Single-byte writes of the receiver's gain register (0x10C
  Rx2, 0x109 Rx1) set the index; an AGC mode in 0x0FA makes it invalid until manual again; a soft or pin reset clears
  it. `GainXfer(width, i_domain, o_domain)` is the toggle-handshake word crossing it uses.
- `LoSeq(home_mhz, opcodes=None, src=48, gate_lead=16, settle_log2=14, timeout_log2=24, dwell_unit_log2=16,
  skid_depth=8, ev_depth=16, timed_depth=4, min_lead=2, epoch_tags=True, shift_range=None)`: sits in the op stream
  in front of `SpiMaster` (and in its reply path) and, on a GO command, writes 0x25A/0x29A (fast-lock recall) and
  0x004 (RX port) as one message of its own when no host message is part-way in; `gate` is up from `gate_lead` clocks
  before the first op until 2^`settle_log2` clocks after the reply. Wire `gate` into every transmit path: the block
  only provides it. Commands (`go_word`, `at_word`, `freq_word`), status registers, event words and limits are in
  docs/CONTROL.md section 4.

```python
from amaranth_ad9361.spi import SpiMaster, spi_write, spi_read

m.submodules.spi = spi = SpiMaster(snoop=True)
m.d.comb += [spi.div.eq(49), pads.sclk.eq(spi.sclk), pads.mosi.eq(spi.mosi), spi.miso.eq(pads.miso),
             pads.cs_n.eq(spi.sen[0])]
# a message: spi_write(0x10C, 40), spi_read(0x037) with one tag; the reply carries the read byte in word 1
```

## Not included

Chip initialisation (use ADI's no-OS driver or similar), IDELAY-based alignment and PRBS checkers in CMOS
mode, the AD9361's TDD/ENSM control pins, and non-Xilinx primitives. See docs/VERIFICATION.md for what has been
checked.
