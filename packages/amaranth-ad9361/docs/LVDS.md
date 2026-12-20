# AD9361 LVDS data-port interface: behaviour

This is the behaviour `amaranth_ad9361.lvds` implements and its tests check: the FPGA side of the AD9361 data port
in LVDS mode, two channels (2R2T), on Xilinx 7-series SERDES and delay primitives. It is stated at clock-edge level
where latency, reset values or a window edge matter. Port names are those of the flat interface (`LvdsXilinx7`,
`FLAT_PORTS`). Sections 1 to 8 describe the default parameters (section 9): "chain A" is AD9361 channel 2 (Rx2/Tx2)
and "chain B" is channel 1 (Rx1/Tx1).

Notation: "edge n" is the n-th rising edge of the radio clock. The sdr clock and the radio clock are one clock
(section 2), so their rising edges share the index. X(n) is register X just after edge n; a rule "at edge n" reads
register values X(n-1) and inputs as they stand just before edge n. The falling edge between n and n+1 is n+½.

## The wire format (from the AD9361 documentation, UG-570)

- LVDS mode is always dual port, full duplex: P1 carries receive data (six pairs Rx_D[5:0] plus RX_FRAME and
  DATA_CLK from the chip), P0 carries transmit data (six pairs Tx_D[5:0] plus TX_FRAME and FB_CLK from the FPGA).
- Every pair is DDR on DATA_CLK. A 12-bit sample travels as two 6-bit words, most significant word first: lane k
  carries bit 6+k in the first word and bit k in the second.
- In 2R2T one sample period is 8 bits per lane, in time order ch1 I high, ch1 Q high, ch1 I low, ch1 Q low, ch2 I
  high, ch2 Q high, ch2 I low, ch2 Q low. With 50 % framing RX_FRAME is `1111 0000` per period. One period is four
  DATA_CLK cycles: 240 MHz DATA_CLK for 60 MS/s, which is the chip's fastest data clock.
- Transmit uses the same order and framing. FB_CLK has DATA_CLK's frequency and duty cycle; its phase is free (the
  chip samples Tx_D and TX_FRAME around the FB_CLK falling edge at its pins).
- The chip's LVDS polarity registers (0x03D/0x03E) are the host's business; the block corrects no polarity.

The block supports 2R2T only. Section 5.5 says what it does with 1R1T framing.

## 1. Ports (`LvdsXilinx7`)

| name | dir | width | meaning |
|---|---|---|---|
| `areset` | in | 1 | asynchronous port reset, active high |
| `ctl_rst` | in | 1 | asynchronous reset of the delay controller only |
| `clk100` | in | 1 | 100 MHz reference: input of the PLL that makes the 200 MHz delay reference, and the clock of every tap load |
| `radio_clk` | out | 1 | DATA_CLK / 4 (section 2): one clock per sample period |
| `rx_ia`, `rx_qa` | out | 12 each | chain A sample, two's complement |
| `rx_ib`, `rx_qb` | out | 12 each | chain B sample, same sampling instant as chain A |
| `rx_stb` | out | 1 | 1 on every radio clock once out of reset (section 4.4) |
| `rail_a`, `rail_b` | out | 1 each | that chain's sample on the same clock has \|I\| or \|Q\| >= the threshold |
| `rx_aligned` | out | 1 | the frame search holds alignment (section 5) |
| `frame_errs` | out | 32 | sample periods whose RX_FRAME byte was not `1111 0000`, after the start wait |
| `align_changes` | out | 32 | changes of `rx_aligned` |
| `slips` | out | 32 | BITSLIP pulses |
| `chk_n`, `chk_bad_a`, `chk_bad_b` | out | 32 each | checker: samples checked, failures per chain (section 7) |
| `tx_i`, `tx_q` | in | 12 each | chain A's transmit sample, radio domain |
| `ctl` | in | 4 | `{chk_clear, mirror, chk_mode[1:0]}`, asynchronous (synchronised inside) |
| `rail_thr` | in | 12 | rail threshold (unsigned), asynchronous and quasi-static |
| `delay_ld` | in | 1 | `clk100`-synchronous: while 1 at a `clk100` edge, every delay element loads its tap |
| `tap_rx` | in | 5 | tap of the seven receive delays (six data lanes and RX_FRAME) |
| `tap_txd` | in | 5 | tap of the seven transmit data/frame delays |
| `tap_txc` | in | 5 | tap of the FB_CLK delay |
| `tx_out_en` | in | 1 | transmit outputs drive (1) or are high-impedance (0); asynchronous, combinational (section 6.4) |
| `pins_test`, `pins_level` | in | 1 each | test mode: every transmit lane drives `pins_level` (section 6.3) |
| `tx_pad` | out | 8 | asynchronous readback of the transmit pairs: `[5:0]` TX_D, `[6]` TX_FRAME, `[7]` FB_CLK |
| `rx_pad` | out | 7 | asynchronous readback of the receive pairs after their delay: `[5:0]` RX_D, `[6]` RX_FRAME |
| `clk_tog` | out | 1 | toggles on every radio clock (initial 0, never reset) |
| `pll_locked` | out | 1 | the delay-reference PLL is locked |
| `dly_rdy` | out | 1 | the delay controller is ready |
| `rx_clk_p/n`, `rx_frame_p/n` | in | 1 each | DATA_CLK and RX_FRAME pairs |
| `rx_d_p/n` | in | 6 each | Rx_D[5:0] pairs |
| `tx_clk_p/n`, `tx_frame_p/n` | inout | 1 each | FB_CLK and TX_FRAME pairs |
| `tx_d_p/n` | inout | 6 each | Tx_D[5:0] pairs |

## 2. Clocks and resets

- DATA_CLK enters through an IBUFDS (`ibufds_clk`) and feeds a BUFIO (`bufio_clk`, the serial clock of every
  ISERDES and OSERDES) and a BUFR dividing by 4 (`bufr_sdr`, the **sdr clock**: the SERDES parallel side and the
  core's sdr registers). A BUFG on the BUFR output (`bufg_radio`) is the **radio clock**: `radio_clk` and the core's
  radio registers.
- The sdr and radio clocks are the same clock to the timing tools, but the BUFG edge arrives several nanoseconds
  after the BUFR edge. A rising-edge copy from sdr to radio registers would then fail hold, so the sdr-to-radio
  hand-over is a **falling-edge** copy on the radio clock (section 4.2). Radio-to-sdr is a rising-edge copy
  (section 6.1). The block never gates or clears either buffer: the radio clock runs whenever DATA_CLK runs.
- Delay control: a PLLE2_BASE (`pll_ref200`) multiplies `clk100` by 10 and divides by 5 to 200 MHz, through a BUFG
  (`bufg_ref200`) into the IDELAYCTRL (`idelayctrl`), whose reset is `ctl_rst | ~pll_locked`. The IDELAYCTRL and
  every delay element share the `iodelay_group` attribute.
- Resets: `areset` goes through two synchronisers, one per clock (two flip-flops each, initial value 1, set
  asynchronously by `areset`, shifting in 0, `ASYNC_REG`). If `areset` falls before edge m, the synchronised reset
  is 1 after edge m and 0 after edge m+1; both release on the same edge. The sdr reset also drives every SERDES
  `RST`. Every core register with a reset resets synchronously; a falling-edge register sees the reset value left
  by the preceding rising edge.
- `areset` does not touch the PLL, the delay controller or the taps: **taps survive a port reset**.
- Without DATA_CLK nothing in the core changes; `areset` still asserts the synchronised resets (and the SERDES
  `RST`) at once, and the registers take their reset values on the first edges after the clock returns.

## 3. Primitives

Receive, per lane (six data lanes `rxd0..5` and `rxf` for RX_FRAME): IBUFDS with `DIFF_TERM`, IDELAYE2
(`VAR_LOAD`, 200 MHz reference, data pattern, power-up tap `taps[0]`, loading `tap_rx` on `delay_ld`), ISERDESE2
(`NETWORKING`, DDR, 8 bits, `IOBDELAY = BOTH`, CLKB inverted by attribute, `CLKDIV` = sdr clock, `BITSLIP` = the
core's `bitslip`, the same for all seven lanes). Each sdr edge presents the lane's 8 most recent bits with **Q8 the
oldest and Q1 the newest**; a one-clock BITSLIP pulse moves the word boundary by one bit after a few clocks. `O`
of each ISERDES is the `rx_pad` readback.

Transmit, per lane (`txd0..5`, `txf` for TX_FRAME, `txc` for FB_CLK): OSERDESE2 (DDR, 8 bits, tristate `BUF`
mode, **D1 sent first**, `T1` = the core's `tristate`, `INIT_TQ = SRVAL_TQ = 1`), ODELAYE2 (`VAR_LOAD`, data pattern
with power-up tap `taps[1]` loading `tap_txd`; the FB_CLK lane clock pattern with `taps[2]` loading `tap_txc`),
IOBUFDS (`T` = the OSERDES `TQ`, `O` = the `tx_pad` readback).

52 primitives in all: 8 IBUFDS, 1 BUFIO, 1 BUFR, 2 BUFG, 1 PLLE2_BASE, 1 IDELAYCTRL, 7 IDELAYE2, 7 ISERDESE2,
8 OSERDESE2, 8 ODELAYE2, 8 IOBUFDS. Tap loads are plain VAR_LOAD: the block adds no register or synchroniser on
`delay_ld` and the taps, so the caller presents stable taps and pulses `delay_ld`.

## 4. Receive path

### 4.1 Word assembly (sdr, edge n)

The core sees lane k's byte as `des_d[8k+7:8k]` (bit 7 = Q8 = the oldest) and RX_FRAME's as `des_f`. At every sdr
edge, aligned or not and also during the start wait, four 12-bit registers load channel 1's I and Q and channel 2's
I and Q from the byte bits of the wire format (bit 7: ch1 I high word, 6: ch1 Q high, 5: ch1 I low, 4: ch1 Q low, 3
to 0 likewise for channel 2). Alongside them load a "bad frame" flag (`des_f != 0xF0` once the start wait is over),
copies of the search's slip and aligned registers, and a "live" flag that is 1 whenever out of reset.

### 4.2 Hand-over (radio, falling edge n+½)

At the falling edge after edge n, radio-domain registers copy all of 4.1's registers (values after edge n); under
the radio reset they take 0. These are the block's only falling-edge registers.

### 4.3 Outputs and latency (radio, edge n+1)

At edge n+1: `rx_ia/rx_qa` = the channel-2 copy, `rx_ib/rx_qb` = the channel-1 copy, `rx_stb` = the live copy,
`rx_aligned` = the aligned copy, and each `rail_*` = (|I| >= T) or (|Q| >= T) for that chain, with T the synchronised
`rail_thr` and |x| the 12-bit magnitude (so |-2048| = 2048 exceeds any T; the default T = 2047 counts +2047, -2047
and -2048). All reset to 0.

**Receive latency**: the ISERDES bytes presented at sdr edge n are on the outputs just after radio edge n+1, both
chains on the same clock (one radio period; `RX_LATENCY = 2` counts the rising edges including the sampling one).
The ISERDES's own deserialisation delay comes before that.

### 4.4 Strobe

`rx_stb` is 0 under reset and becomes 1 on the second edge after release (if m is the first edge that sees the reset
low, `rx_stb(m+1) = 1`). From then on it is 1 on every clock, aligned or not: the radio clock is the sample clock.
Consumers that care gate on `rx_aligned`. When DATA_CLK stops, `rx_stb` holds its last value.

## 5. Frame search (sdr)

### 5.1 Start wait

A counter runs from reset release to `sync_wait` (default 64), then a `run` flag sets one edge later.

### 5.2 State machine

| state | at the edge | next |
|---|---|---|
| IDLE | slip 0, aligned 0 | SEARCH once `run` is set |
| SEARCH | if `des_f == 0xF0`: aligned 1, slip 0 | SYNC |
|  | otherwise: aligned 0, slip 1, slip counter 0 | SLIP |
| SLIP | slip 0, slip counter + 1 | SEARCH when the counter was 3, else SLIP |
| SYNC | if `des_f != 0xF0`: aligned 0 | SEARCH; otherwise stay |

- `bitslip` is the slip register itself: one sdr clock wide, the clock after a failing SEARCH edge.
- A failed attempt costs 5 clocks (one SEARCH, four SLIP), so a port k bits off aligns within 40 clocks plus the
  start wait. The first SEARCH edge is `sync_wait + 2` edges after release.
- One bad frame in SYNC drops alignment and makes the next edge a SEARCH; a good frame there re-aligns without a slip
  (`align_changes` += 2, `slips` += 0, `frame_errs` += 1).

### 5.3 Aligned output

`rx_aligned` lags the search's aligned register by two edges (sdr copy, falling-edge copy, output).

### 5.4 Counters (radio, 32-bit, wrapping, cleared only by the port reset)

`frame_errs` counts every sample period after the start wait whose RX_FRAME byte is not `0xF0`, in every state (a
port k bits off scores about one per clock until it aligns); `align_changes` counts changes of `rx_aligned`; `slips`
counts BITSLIP pulses.

### 5.5 Consequences

- **1R1T framing** (`1100 1100`, the chip in 1R1T by mistake): no bit offset gives `0xF0`, so the search slips every
  5 clocks forever, `rx_aligned` stays 0, `frame_errs` grows by one per clock and `slips` by one per 5 clocks.
  `rx_stb` keeps running with meaningless samples.
- **Loading a receive tap** usually moves the word boundary: SYNC sees a bad frame and the search re-slips (well under
  a microsecond). A calibrating host clears the checker some time after each tap load (section 10).
- **DATA_CLK stops without a port reset**: everything freezes and continues from the frozen state when the clock
  returns; if the word boundary came back on the same bit alignment holds, otherwise the search runs again.
- **DATA_CLK stops and the caller resets the port**: reset values, start wait, search, as at power-up. Holding
  `areset` while the chip is not yet in LVDS mode (or its clock is absent) is the caller's choice; the block has no
  notion of chip modes.

## 6. Transmit path

### 6.1 Word registers (radio edge n, then sdr edge n+1)

At radio edge n the channel-2 word register (chain A) loads `{tx_q, tx_i}`, or the generator's value in LOOP mode;
the channel-1 word register (chain B) loads the bitwise complement of that word in LOOP mode or with `mirror` set,
else 0. `tx_i/tx_q` are taken directly, without a synchroniser (they come from radio-domain logic). Both reset to 0.
At sdr edge n+1 two sdr registers copy them (rising edge, reset 0).

### 6.2 Packing (sdr edge n+2)

At sdr edge n+2 each data lane's byte loads the wire format (D1 = ch1 I bit 6+k, D2 = ch1 Q bit 6+k, D3 = ch1 I
bit k, D4 = ch1 Q bit k, D5..D8 the same for channel 2), TX_FRAME's byte loads `0b00001111` (D1..D4 high) and
FB_CLK's byte `0b01010101` (DATA_CLK forwarded as data). The bytes are registers that reset to 0, so they carry 0, not
the frame and clock patterns, during reset.

**Transmit latency**: `tx_i/tx_q` sampled at radio edge n are on the OSERDES D inputs just after sdr edge n+2 and the
OSERDES takes them at edge n+3 (`TX_LATENCY = 3`). The frame pattern is constant, so every byte carries one whole
frame and no state sets its phase.

Chain B's transmitter is parked at 0 except in LOOP mode or with `mirror`, where it carries the complement of chain
A's word: in a loopback test a swapped channel or a one-sample frame offset then shows up.

### 6.3 Pin test

`pins_test` and `pins_level` pass through two sdr flip-flops (the first named `pg_s1`, both reset to 0 by the sdr
reset, `ASYNC_REG`). Levels sampled at edge E govern the bytes loaded at E+2: every bit of every lane byte, TX_FRAME
and FB_CLK equals `pins_level`. Without DATA_CLK there is no test mode.

### 6.4 Output enable

`tristate = ~tx_out_en`, combinational, with no register or synchroniser, into every OSERDES `T1`. In `BUF`
tristate mode `TQ` follows `T1`, so the pads switch between driving and high-impedance as soon as `tx_out_en`
changes, with or without a clock. The power-up and reset state of the tristate path is high-impedance.

## 7. Generator and checker (radio)

- Generator: 24 bits, reset value 1, advancing in LOOP mode only by `prbs_next` (x^24 + x^23 + x^22 + x^17 + 1,
  shifting left; maximal length, never 0). Mode changes do not reset it. In LOOP mode chain A transmits
  `{Q, I} = generator` and chain B its complement; the value sent at edge n is the one before that edge's advance.
- Modes (`chk_mode`, synchronised): `CHK_OFF = 0`, `CHK_LOOP = 1`, `CHK_BIST = 2`; 3 checks like BIST and is not LOOP
  for the transmit path.
- Each edge forms `wa = {Q, I}` of chain A and `wb` = the complement of chain B's `{Q, I}`, and keeps the previous
  ones. LOOP: a chain passes when its word is `prbs_next` of its previous word and is not the all-zero sample, so the
  check works at any loop latency. OFF, BIST, 3: a chain passes when `I[7:0]` equals `Q[7:0]` bit-reversed and the
  sample is not zero; this is the relation of the chip's receive PRBS test pattern (register 0x3F4 = 0x09) as
  received by this block. `I[11:8]` and `Q[11:8]` are not checked.
- Clear: `chk_clear` and the synchronised mode are compared with their values one edge earlier; any change of mode
  and any toggle of `chk_clear` zeroes `chk_n`, `chk_bad_a`, `chk_bad_b` for one edge (so writing the same mode with
  the clear bit toggled clears without a mode change).
- Counting, otherwise: if the mode is not OFF and the port is out of reset, `chk_n` += 1 and each `chk_bad_*` += 1
  on a failure; in LOOP the first sample after a clear is skipped (it has no valid predecessor), in BIST every sample
  counts, in OFF the counters hold. 32-bit, wrapping, reset to 0 by the radio reset, counting whether or not the
  port is aligned (an unaligned port shows as failures).

## 8. The primitive-free core (`LvdsCore`)

### 8.1 Ports

`clk_sdr`, `rst_sdr`, `clk_radio`, `rst_radio` (the falling-edge registers use `clk_radio` inverted), `des_d` (48),
`des_f` (8) in; `bitslip`, `od` (48: lane k's byte at `[8k+7:8k]`, bit j = D(j+1)), `of`, `oc` (8 each), `tristate`
out; then the fabric-side ports of section 1 with the same names and widths, with `ctl`, `rail_thr`, `tx_out_en`,
`pins_test`, `pins_level` as raw asynchronous inputs (the synchronisers are inside). `CORE_PORTS` lists them in order.
`LvdsXilinx7` is this core plus sections 2 and 3, nothing else.

### 8.2 Synchronisers and the reset asymmetry

| input | stages | clock | reset | initial |
|---|---|---|---|---|
| `ctl` | 2 | radio | none | 0 |
| `rail_thr` | 2 | radio | none | 2047 |
| `pins_test`, `pins_level` | 2 | sdr | sdr reset, to 0 | 0 |

A decision at edge E uses the level sampled at E-2. A port reset clears the pin-test synchroniser but **not** the
`ctl`/`rail_thr` synchronisers: the checker mode survives a port reset while its counters and comparison registers
reset. If the mode is non-zero at release, the first edge sees one harmless clear.

### 8.3 Initial values

Every register's power-up value equals its reset value (0, the search in IDLE, the generator 1), except the
reset-less ones of 8.2 and `clk_tog`. No output is X once the radio clock has run two edges after configuration.

## 9. Parameters

| parameter | where | default | meaning |
|---|---|---|---|
| `chain_a_channel` | all | 2 | the AD9361 channel carried by the chain-A ports (`rx_ia/rx_qa`, `rail_a`, `chk_bad_a`, the transmit input); chain B is the other |
| `taps` | `LvdsXilinx7`, `Ad9361Lvds`, `generate` | (8, 14, 1) | power-up taps: receive, transmit data/frame, FB_CLK |
| `iodelay_group` | same | `"ad9361_lvds"` | IODELAY_GROUP of the delay controller and delay elements |
| `sync_wait` | all | 64 | start wait of the frame search (section 5.1) |

With `chain_a_channel = 1` every rule above holds with the channels exchanged at the chain ports: the wire format
does not change (channel 1 is still first on the wire), the transmit input goes out in the channel-1 half and the
parked or mirrored word in the channel-2 half, and the checker's chain A is channel 1. The default taps are the
measured centres on the board the block was first built for; they matter only until the host loads its own.
`Ad9361Lvds` names receive samples, rail flags and checker failures by chip channel, so `chain_a_channel` there only
chooses which channel transmits. Other values are refused with `ValueError`.

## 10. Calibrating the taps (what a host does)

The receive eye at 240 MHz DATA_CLK is about 1 ns of a 2.08 ns bit, and on the hardware it moved between cold starts,
so a host should calibrate at every cold start rather than store taps:

1. Receive: put the chip's receive PRBS on (0x3F4 = 0x09), set `chk_mode = BIST`, and for each receive tap load it,
   wait well beyond a search (a few microseconds), clear the checker, count. The passing taps form a window; use its
   centre.
2. Transmit: enable the chip's data-port loopback (0x3F5 bit 0), set `chk_mode = LOOP`, and sweep the FB_CLK and
   data/frame taps; the checker sees each chain's words come back through the chip. After any mode write, clear once
   more after a short delay so that the switch-over transient is not counted.
