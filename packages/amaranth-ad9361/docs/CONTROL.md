# Control-side blocks

The AD9361's data port carries samples; everything else (registers, synthesiser, gain, the board's front end) goes
through the chip's SPI port and the board's GPIO. These blocks do that side in gateware, so that a host, a soft CPU
and other gateware can share the chip without stepping on each other.

| Block | Module | Domain | What it does |
|---|---|---|---|
| `SpiMaster` | `amaranth_ad9361.spi` | `sync` (a bus clock independent of the radio) | Batched SPI: tagged messages of ops in, one reply per message out; a snoop tap of completed writes; an optional background poll |
| `GpioAtr` | `amaranth_ad9361.gpio` | `sync` | The two chains' front-end bytes from ATR state registers, with an optional transmit permit |
| `RxGainSnoop`, `GainXfer`, `RxGainPath` | `amaranth_ad9361.rxgain` | `sync` in, any domain out | The receive gain index the host last wrote, recovered from the SPI snoop and carried to another clock domain |
| `LoSeq` | `amaranth_ad9361.loseq` | `sync` | Fast-lock LO moves in gateware between the host's SPI messages, with a gate for everything that must not transmit while a synthesiser moves |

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

## 4. LoSeq: the fast-lock LO sequencer

The AD9361 keeps 8 RX and 8 TX fast-lock profiles (UG-570, "Fast Lock Profiles"): synthesiser words with their VCO
calibration results. Once the host has stored them and entered fast-lock mode (no-OS `ad9361_fastlock_store` /
`_recall`), a profile is recalled by one SPI write of the setup register (0x25A RX, 0x29A TX: `[7:5]` profile, D0
enable, D1 pin select). `LoSeq` makes those moves in gateware, between the host's SPI messages, with a gate around
each move that the design wires to everything that must not transmit while a synthesiser moves.

### Wiring

The host's SPI op stream goes through `LoSeq` (`h_*` in, `op_*` out to `SpiMaster.op_*`); `SpiMaster`'s reply side
goes through it too (`s_r_*` from the master, `a_r_*` to whatever reads replies for the host); `wr_stb`/`wr_word` take
the master's snoop. `LoSeq` inserts its own message only when no host message is part-way in (a small skid FIFO holds
host ops that arrive meanwhile), takes the reply to it, and passes every other reply through unchanged.

### Commands

Command words are `{opcode[31:24], argument[23:0]}` (`opcodes`, default `OPCODES` = 0x50-0x54):

| command | argument |
|---|---|
| GO | `[23:21]` RX profile, `[20]` RX recall, `[19:17]` TX profile, `[16]` TX recall, `[15:14]` RX port (0 keep, 1 B, 2 C, 3 A), `[13]` hold while away, `[12:0]` dwell in units of 2^`dwell_unit_log2` clocks (0 = stay) |
| HOME | the same row (`[23:13]`): sets what home is (no move) |
| CTL | `[0]` clear a fault, `[1]` cancel the dwell, `[2]` go home, `[3]` flush the timed queue |
| AT | `[23:0]` a sample time: the next GO is queued (`timed_depth` deep) and starts when `time24` passes it and the `hold_timed` input is low (a held head starts when the hold falls, however late) |
| FREQ | `[23:21]` RX profile, `[20]` valid, `[13]` not a whole MHz, `[12:0]` the profile's RX LO in MHz |

`go_word`, `at_word` and `freq_word` build them. AT and FREQ exist only with `epoch_tags=True`.

### A move

1. `gate` rises (the move is accepted only if: not busy, no fault, fast-lock mode entered for each recalled
   direction, 0x004 known when the port changes, something to do, a home row for a move home; else it is refused,
   counted, and nothing changes).
2. `gate_lead` clocks later the ops enter the master's queue: 0x25A, 0x29A, then 0x004 (the RX port bits; the TX port
   bit D6 kept from the host's last write), in that order, as one message.
3. The reply comes back to `LoSeq` (never to the host). A reply that says an op was dropped, or no reply within
   2^`timeout_log2` clocks, latches a fault with `gate` up until CTL `[0]`.
4. 2^`settle_log2` clocks of settling, then `gate` drops, `epoch` counts up, `lo_change` pulses, `band_bits` follow
   the port (`[0]` A, `[1]` B, `[2]` C, with `band_ovr`), and a dwell starts if one was given.

Home moves come from CTL `[2]`, a dwell's end, or `wdt_tripped` (once per trip). A write of 0x004, 0x25A or 0x29A that
is not the sequencer's own (the snoop sees it outside its message) hands the LO back to the host: at home, dwell off,
`rx_mhz` home. `resetb` low aborts a move and returns to the power-up state (no home row, shadows unknown, FREQ table
forgotten).

`away_hold` is high away from home on a row with the hold bit, unless `slots_ok` is high and `lo_ble` is valid: a
design whose receivers follow the window (`lo_ble`) can keep running away from home.

### The window: rx_mhz and lo_ble (epoch_tags)

`rx_mhz` is the epoch's RX LO: `home_mhz` at home, the FREQ entry of the recalled RX profile after a move (0 when the
profile has none), unchanged by a TX-only move. `lo_ble` = `[6:0]` the shift from home in 2 MHz steps (signed: BLE
channel spacing), `[7]` valid when the LO is a whole, even number of MHz from home and the shift lies in
`shift_range`; at home it is 0x80.

### Event words

`{src[31:26], kind[25:24], payload[23:0]}` through `ev_word` / `ev_valid` / `ev_ready`:

| kind | payload |
|---|---|
| 3 | the sample time (`time24`) of the event that follows |
| 1 GO | `[23:16]` the epoch the move will have, `[15:5]` the row, `[4:0]` cause (`CAUSE_*`: host, dwell, watchdog, ctl, timed) |
| 2 DONE | `[23:16]` epoch, `[15:13]` result (`RES_*`: ok, refused, timeout, SPI overflow, abort), `[12:0]` gate time in 2^`DUR_UNIT_LOG2` clocks, saturating |
| 2 LO | result `RES_LO`, right after every ok DONE (no time word): `[23:16]` epoch, `[12:0]` the epoch's RX LO in MHz (0 unknown) |

### Registers

| port | fields |
|---|---|
| `stat` | `[0]` gate, `[1]` moving, `[2]` fault, `[3]` at home, `[4]` away_hold, `[5]` home set, `[6]` dwell running, `[7]` band override, `[10:8]` RX profile, `[11]` RX fast lock ready, `[14:12]` TX profile, `[15]` TX ready, `[16]` 0x004 known, `[19:17]` state (idle, lead, push, reply, settle, fault), `[23:20]` last refusal / fault code (`WHY_*`), `[31:24]` epoch |
| `cnt` | `[15:0]` moves, `[23:16]` refused (saturating), `[31:24]` faults |
| `tim` | the last move's gate time in clocks |
| `aux` | `[12:0]` dwell left (units), `[15:13]` timed GOs queued, `[27:16]` host messages pending, `[31:28]` skid drops |
| `freq` | `[12:0]` rx_mhz, `[13]` not a whole MHz, `[14]` lo_ble valid, `[21:15]` shift, `[22]` an AT waits for its GO, `[31:24]` FREQ valid per RX profile (0 without epoch_tags) |

`decode_stat` and `decode_row` decode them.

### What the gate does not do

`gate` is an output. Transmit safety comes from wiring it into whatever keys a transmitter (a permit, the front end,
the DAC), and a TX profile change still needs a fresh lock-detect read at the new LO before transmitting (the
`SpiMaster` poll exists for that). The settle time is a design choice, not a measured relock time.

### Cost

Vivado 2026.1 on a Kintex-7 (default parameters, epoch_tags on, routed): 695 LUT (56 as LUTRAM for the two small
FIFOs), 611 FF, 1 RAMB36. Yosys `synth_xilinx`: 650 LUT, 481 FF, 17 RAM32M.

Prior art: the bladeRF 2.0 micro (same chip) retunes from its soft CPU with the same sequence: one 0x25A/0x29A write
with profile << 5 | 1, then a 0x004 read-modify-write for the port, then its RF switches, timed by a sample-timestamp
queue.
