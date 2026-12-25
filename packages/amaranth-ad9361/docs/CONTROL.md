# Control-side blocks

The AD9361's data port carries samples; everything else (registers, synthesiser, gain, the board's front end) goes
through the chip's SPI port and the board's GPIO. These blocks do that side in gateware, so that a host, a soft CPU
and other gateware can share the chip without stepping on each other.

| Block | Module | Domain | What it does |
|---|---|---|---|
| `SpiMaster` | `amaranth_ad9361.spi` | `sync` (a bus clock independent of the radio) | Batched SPI: tagged messages of ops in, one reply per message out; a snoop tap of completed writes; an optional background poll |
| `GpioAtr` | `amaranth_ad9361.gpio` | `sync` | The two chains' front-end bytes from ATR state registers, with an optional transmit permit |
| `RxGainSnoop`, `GainXfer`, `RxGainPath` | `amaranth_ad9361.rxgain` | `sync` in, any domain out | The receive gain index the host last wrote, recovered from the SPI snoop and carried to another clock domain |

All are plain `Elaboratable`s whose ports are attributes; the docstrings list every port. Parameters default to the
values of the first board the blocks ran on (an AD9361 at 60 MS/s with a 100 MHz bus clock).

## 1. SpiMaster

### Ops and messages

An op is one 32-bit word: `[31]` return the captured 24 bits, `[30:28]` kind, `[23:0]` the word, sent MSB first.

| kind | constant | select | what |
|---|---|---|---|
| 0 | `SPI_AD9361` | `sen[0]` | a 24-bit AD9361 transfer: `[23]` write, `[22:20]` bytes - 1, `[17:8]` register, `[7:0]` data |
| 1 | `SPI_MODE0` | `sen[1]` | a 24-bit word to a second device that latches on the rising edge (SPI mode 0), e.g. an ADF4001 reference PLL |
| 7 | `SPI_WAIT` | - | wait `[23:0]` microseconds (`clocks_per_us` clocks each) |

`spi_write(reg, val)`, `spi_read(reg)` and `spi_wait(us)` build the common ops. Ops arrive one per strobe
(`op_valid`, `op_data`, `op_last`, `op_tag`) into an `op_depth`-deep FIFO; there is no back-pressure: an op that
finds the FIFO full is dropped and counted (`overflows`), and the message's reply says so.

### Edges

The AD9361 launches and samples on the opposite edges from SPI mode 0 (UG-570, "SPI Data Transfer Protocol": data is
launched on the rising edge of SPI_CLK and sampled on the falling edge by both sides). The master therefore changes
MOSI with the rising edge (the first bit goes out with the select, before the first rising edge) and samples MISO,
through a two-flop synchroniser, at the falling edge. A master that shifts MOSI at the falling edge races the chip's
sampling edge: every read returns 0x00 on hardware. A kind-1 op uses SPI mode 0 instead (launched at the falling
edge). SCLK idles low; half period = `div` + 1 clocks (`div` 49: 1 MHz at 100 MHz). `rise` returns the rising-edge
capture instead (a diagnostic).

### Reply

After a message's last op the reply is offered (`r_valid`, `r_type` = the `reply_type` parameter, `r_arg` = the tag,
`r_n` words); the reader indexes it with `r_idx` and frees it with `r_done`. The next message's ops wait until then.

| word | contents |
|---|---|
| 0 | `[15:0]` ops run, `[21:16]` results, `[24]` truncated (more than `max_results` returned words), `[25]` an op of this message was dropped (`R_OVERFLOW_BIT`) |
| 1.. | each returned 24-bit word, in order |

### Snoop

With `snoop=True`, `wr_stb` is high for one clock when an AD9361 op has gone out, with its 24 bits on `wr_word`
(reads included: decoders check `[23]`); `busy_wr` is high and `cur_word` holds the op while an AD9361 op is on the
wire. Blocks that keep shadows of chip registers (`RxGainSnoop`, `LoSeq`, a transmit permit) read this tap. Ops of the
background poll never appear on it.

### Background poll

With `poll=True` the master can read one register between host messages without any host-visible effect: a one-byte
read of `poll_regs[0]` (`poll_rx` high: `poll_regs[1]`; defaults 0x287 / 0x247, the TX / RX synthesiser lock-detect
registers). A request on `poll_req` is served from idle when no host op can be taken; `poll_urg` is served before the
next host op, and also from inside a host wait op (the wait resumes after it, one poll longer). The poll never splits
a host transfer. It moves no reply, result, counter, capture or snoop output. `poll_start` marks the launch;
`poll_done` with `poll_data` (always the falling-edge capture) marks the end. If `div` is below `poll_div_min` at any
point of the poll, `poll_data` is 0x00: a fast SPI clock can slip the capture by a bit (seen at `div` 1 in
simulation), and a "locked" decision must not depend on the host's divider. Hold the request until `poll_done`.

### Cost

Vivado 2026.1 on a Kintex-7 (snoop and poll on, `op_depth` 1024, routed): 769 LUT, 1157 FF, 1 RAMB36 (the op FIFO),
no RAMB18. Yosys `synth_xilinx` of the block alone: 726 LUT, 1167 FF, 3 RAMB18 (it maps the op FIFO to RAMB18s).

## 2. GpioAtr

Two front-end bytes (`fe0`, `fe1`, registered) from five 16-bit values (`idle`, `rx`, `tx`, `fdx`, `manual`; `[7:0]`
chain 0, `[15:8]` chain 1) and a control word `ctl`:

| bit | constant | meaning |
|---|---|---|
| 0 | `ATR_HOLD` | transmit state held on |
| 1 | `ATR_RX_ON` | receive state on |
| 2 | `ATR_MANUAL_ON` | `manual` replaces the state machine |
| 3 | `ATR_FROM_PHY` | the modem path's activity (`phy_active`) keys the transmit state |
| 4 | `ATR_FROM_TXIQ` | the streamed-IQ path's activity (`txiq_active`) keys the transmit state |

tx = hold | (phy enabled & `phy_active`) | (txiq enabled & `txiq_active`); the value is `fdx` (tx and rx), `tx`, `rx`
or `idle`, or `manual` when manual is set. `swap` exchanges the chains (for boards whose radio 0 is front end 2).
`kill` (a host-liveness watchdog's trip) removes every transmit state and the manual value: receive keeps running if
it was on.

With `permit=True` each source keys the transmit state only while its permit holds (`permit_phy`, `permit_iq`;
the hold and the manual value need `hold_ok`), and the bits in `tx_en_mask` (one transmit-amplifier enable per chain's
byte) are forced to 0 unless the selected state is a permitted transmit state (`fdx`/`tx`, or `manual` with
`hold_ok`). The permits come from outside: the block only makes sure no value can power the amplifiers without one.

Cost (Yosys `synth_xilinx`, permit on): 64 LUT, 16 FF.

## 3. RxGainSnoop, GainXfer, RxGainPath

Logic that reports received power (an RSSI for a MAC, a calibration) needs the receive gain the host set. The host
sets a manual gain by writing the receiver's full-table gain index register; `RxGainSnoop` recovers it from the
`SpiMaster` snoop instead of asking the host to write it twice.

`RxGainSnoop(reg, mode_shift)` ("sync"): `value` = `{valid, index[6:0]}`.

| event (single-byte writes only) | effect |
|---|---|
| `reg` (0x10C Rx2, 0x109 Rx1) | index = data[6:0], seen |
| 0x0FA (gain control mode) | manual = (data[mode_shift+1:mode_shift] == 0); an AGC mode makes valid drop until manual again (the index last written then holds again, as on the chip) |
| 0x000 with bit 0 or 7 (soft reset), or `resetb` low | value 0, manual |

valid = seen and manual. `RX_GAIN_REGS` maps receiver 1 / 2 to (register, shift). Not seen: writes that bypass the
master (a bit-banged port), multi-byte writes (send the index as a single-byte op), gain changes by the chip's gain
control pins.

`GainXfer(width, i_domain, o_domain)`: a word crossing by a toggle handshake. The sender holds a copy (stable while a
transfer is in flight) and toggles `req`; `req` crosses through two flops; the receiver loads the copy on the toggle
and returns `ack` through two flops. A new transfer starts whenever the last one is acknowledged, changed or not, so
the receiver re-converges by itself after either domain's reset, and the value it shows is always one the sender held
whole. `amaranth.lib.cdc` has no word crossing of this kind; it lives here because its only user is the gain path
(and this package does not depend on amaranth-dsp outside the `tx` extra).

`RxGainPath(o_domain, rx)`: both, `value_sync` in "sync" and `value` in `o_domain`.

Cost (Yosys `synth_xilinx`, one path): 15 LUT, 32 FF.
