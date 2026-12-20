# AD9361 CMOS data-port interface: specification

This is the specification `amaranth_ad9361.cmos` is implemented from and its tests check. It states the port's
observable behaviour at the FPGA pins and at the block's ports, cycle by cycle where it matters (latency, reset
values, window edges). Port names are those of the flat Verilog-style interface (`CmosXilinx7`, `FLAT_PORTS`).
Sections 1 to 7 describe the default parameters (section 8): "radio 0" (the index-0 ports) is AD9361 channel 2,
"radio 1" (the index-1 ports) is channel 1, and the one-channel transmit sample is radio 0's when non-zero, else
radio 1's. Section 8 says what changes with other parameter values.

## 1. Ports

| name | dir | width | meaning |
|---|---|---|---|
| `areset` | in | 1 | asynchronous reset, active high |
| `mimo` | in | 1 | 0 = one-channel mode (1R1T), 1 = two-channel mode (2R2T); asynchronous (bus clock) |
| `radio_clk` | out | 1 | the sample clock for the radio logic (see 3) |
| `radio_rst` | out | 1 | reset for the radio logic, synchronous to `radio_clk` (see 3) |
| `rx_i0`, `rx_q0` | out | 12 each | received sample of radio 0 (AD9361 channel 2) |
| `rx_i1`, `rx_q1` | out | 12 each | received sample of radio 1 (AD9361 channel 1) |
| `rx_stb` | out | 1 | sample strobe for the received samples, io domain (see 4) |
| `rx_frame_q` | out | 2 | `{RX_FRAME level captured in the clock-high half, level captured in the clock-low half}` of the most recent data-clock period, io domain (for counting frame glitches) |
| `tx_i0`, `tx_q0` | in | 12 each | sample to transmit for radio 0 (goes out as AD9361 channel 2) |
| `tx_i1`, `tx_q1` | in | 12 each | sample to transmit for radio 1 (goes out as AD9361 channel 1) |
| `tx_stb` | out | 1 | transmit sample strobe, io domain; identical in rate and phase to `rx_stb` |
| `rx_clk` | in | 1 | the AD9361 DATA_CLK pad (the chip drives it; up to 61.44 MHz in CMOS mode) |
| `rx_frame` | in | 1 | the AD9361 RX_FRAME pad |
| `rx_data` | in | 12 | the AD9361 receive data pads P1_D[11:0] |
| `tx_clk` | inout | 1 | the AD9361 FB_CLK pad (the FPGA drives it when outputs are on) |
| `tx_frame` | inout | 1 | the AD9361 TX_FRAME pad |
| `tx_data` | inout | 12 | the AD9361 transmit data pads P0_D[11:0] |
| `pins_oe` | in | 1 | pin guard: transmit outputs enabled (asynchronous, bus clock) |
| `pins_test` | in | 1 | pin guard: test mode, drive `pins_level` on every output lane (asynchronous) |
| `pins_level` | in | 1 | pin guard: the level driven in test mode (asynchronous) |
| `pins_clear` | in | 1 | pin guard: clear the running comparator (asynchronous, held for many clocks) |
| `tx_pad` | out | 14 | asynchronous readback of the output pads: `[11:0]` = `tx_data`, `[12]` = `tx_frame`, `[13]` = `tx_clk` (the IOBUF's input side) |
| `pins_oe_q` | out | 1 | the enable as applied to the pads (io domain) |
| `io_tog` | out | 1 | toggles on every data-clock period (io domain, initial 0): the bus side detects a live data clock with it |
| `run_lane` | out | 14 | running comparator: sticky per-lane mismatch, one bit per output lane as in `tx_pad` |
| `run_cmp_g` | out | 32 | running comparator: count of periods in which at least one lane was compared, **Gray-coded**, registered |
| `run_mis_g` | out | 32 | running comparator: count of periods in which at least one compared lane mismatched, Gray-coded, registered |

In `Ad9361Cmos` the four sample ports appear as stream payload fields named by chip channel: `ch1_*` = `*1`, `ch2_*` = `*0`.

## 2. The AD9361 CMOS DDR port

One data-clock period carries one 12-bit complex sample per direction.

Receive (`rx_clk`, `rx_frame`, `rx_data`): the chip puts **I** on the data pads after the rising edge of DATA_CLK
(stable across the falling edge: capture it at the falling edge) and **Q** after the falling edge (stable across
the next rising edge: capture it at the rising edge). RX_FRAME changes together with Q and is captured at the
rising edge. In two-channel mode consecutive periods alternate channel 1 (RX_FRAME high at the rising-edge
capture) and channel 2 (RX_FRAME low); the pair (channel 1 then channel 2) is one sample time. In one-channel mode
RX_FRAME stays high and every period is a sample for both outputs.

Transmit (`tx_clk`, `tx_frame`, `tx_data`): the FPGA drives FB_CLK as a copy of the data clock (high in the first
half of the period, low in the second), **I** during the first (FB_CLK-high) half and **Q** during the second
half of each period, with TX_FRAME high during the first half. In two-channel mode TX_FRAME is high for the whole
channel-1 period and low for the whole channel-2 period, and the two periods of a pair carry the two radios'
samples of the same sample time, channel 1 (radio 1) first. In one-channel mode TX_FRAME is high in the first half
of every period and low in the second (it marks every sample).

Implementation: one Xilinx `IDDR` (`DDR_CLK_EDGE = "SAME_EDGE"`) per receive lane and for RX_FRAME, clocked by
the io clock; one `ODDR` (`SAME_EDGE`) per output lane (12 data, frame, FB_CLK) feeding an `IOBUF` whose `T`
is the pin-guard tristate and whose `O` is the `tx_pad` readback. For an `IDDR` in SAME_EDGE mode, `Q1` is the
level captured at the rising edge and `Q2` the level captured at the preceding falling edge, both presented after
the rising edge; for an `ODDR` in SAME_EDGE mode, `D1` is driven during the clock-high half and `D2` during the
clock-low half of the period that starts at the edge where both were taken. (UG471/UG953 describe the primitives.)

## 3. Clocks and resets

- **io clock**: `rx_clk` through a `BUFG`. Every register in the block runs on it (one timing clock; no clock
  crossing inside the block other than the input synchronisers).
- **`radio_clk`**: `rx_clk` through a `BUFGCE` whose `CE` is a register in the io domain (initial value 1, so
  the clock runs from power-up). One-channel mode: CE is 1 and `radio_clk` = the data clock. Two-channel mode: CE passes **every second** pulse, so `radio_clk` has twice the data
  clock period, and the phase is: the passed pulse is the data-clock edge at which a pair's
  **first half (channel 1)** is captured, which is the edge after the one at which the sample outputs of section 4
  were updated. So a radio-clock rising edge always finds the four sample outputs stable and belonging to one pair.
  (The `BUFGCE` passes the pulse that follows the edge at which its `CE` register became 1.)
- **Frame tracking** (two-channel mode): each period is either a *first* half (channel 1) or a *second* half.
  If the captured RX_FRAME level differs from the level captured in the previous period, the period's kind comes
  from the level (high = first). If it is the same as the previous period's level, the period is the **opposite**
  kind of the previous period: the alternation free-runs. Consequence: with RX_FRAME stuck high
  for 3.2 us in two-channel mode the radio clock keeps running at half rate (about 100 pulses at 16 ns), and when
  RX_FRAME alternates again the pairing re-phases to it within a few periods.
  **Exactly**: the alternation state *is* the radio-CE register.
  Let `frame_prev` be the RX_FRAME level captured in the previous period (a register with io reset, value 0 after
  reset) and `ce` the radio-CE register's value after the previous edge. In two-channel mode the period captured
  at edge E is a *first* half iff `frame(E) != frame_prev ? frame(E) : ce`; a first half sets `ce` and `rx_stb` to 0
  for the next period, a second half sets them to 1. In one-channel mode, and while the io reset is asserted,
  `ce` is 1 (reset value 1) and `rx_stb` is 0 under reset, 1 otherwise. Consequence: the first two-channel period
  after a mode switch or a reset, if RX_FRAME did not change, is a first half (the outputs do not update, `ce`
  goes 0).
- **Mode synchroniser and reset**: `mimo` goes through two io-clock flops that the io reset clears to 0: flop 1
  samples the `mimo` pin at every edge, flop 2 copies flop 1, and **every decision made at edge E uses flop 2's
  value after edge E-1, i.e. the `mimo` level sampled at edge E-2** (two full periods of latency, nothing taken
  from flop 1 or from flop 2's next value). The
  data output registers (`rx_i*`, `rx_q*`, `rx_frame_q`) have no reset and keep loading while the reset is
  asserted; since the synchronised mode is 0 then, they follow the one-channel rule during the reset (every
  period loads both channels' outputs with the captured sample).
- **Resets**: `areset` is asynchronous. `radio_rst` asserts asynchronously with it and releases on the third
  `radio_clk` edge after it (a 3-stage synchroniser, flops initialised to 1, with `ASYNC_REG`). The block's own
  io-domain reset is the same construction on the io clock. Registers that need a reset: `rx_stb` and `tx_stb`
  (to 0), the radio-clock CE (to 1), the transmit frame state (to "first half next"); sample data registers,
  pin-guard state and the comparator need none (`reset_less`).
- `mimo` is asynchronous: two flops with `ASYNC_REG` in the io domain before use. The pin-guard controls likewise
  (section 6).

## 4. Receive path

Two-channel mode: at a *first* period's edge hold the captured channel-1 sample (I, Q); at the following *second*
period's edge update all four outputs at once: `rx_i1/rx_q1` = the held channel-1 sample, `rx_i0/rx_q0` = the
channel-2 sample captured at this edge; pulse `rx_stb` for that one io clock. One-channel mode: every period
updates `rx_i0/rx_q0` **and** `rx_i1/rx_q1` with the same sample and `rx_stb` is 1 continuously.

Checks the functional benches make (two-channel, the model sends channel 1 = `2n+1`, channel 2 = `2n`, Q = ~I): at every radio-clock
rising edge `rx_i0[0] == 0`, `rx_i1[0] == 1`, `rx_i0[11:1] == rx_i1[11:1]`, `rx_q == ~rx_i` on both, and
`rx_i0[11:1]` advances by exactly 1 per radio clock (no pair skipped or duplicated). One-channel: `rx_q0 == ~rx_i0`
and `rx_i0` advances by 1 per radio clock.

`rx_frame_q` = `{level captured in the high half, level captured in the low half}` of the latest period, registered.

### Latency (fixed, so that frame timestamps and the transmit timing stay what they are)

Receive: the output registers (`rx_i*`, `rx_q*`, `rx_stb`) are loaded **directly from the IDDR outputs** on the io
edge that follows the one at which the IDDR captured the half: no further register stage. So in two-channel mode
the channel-2 half captured at edge k (its Q at the rising edge k, its I at the falling edge before it) is on
`rx_i0/rx_q0` after edge k+1, together with the channel-1 half captured at edge k-1 (held one period).
Transmit: the radio's `tx_*` inputs are registered **once** into the drive registers, and those drive registers feed
the ODDR `D1`/`D2` inputs directly (through the test-mode multiplexer, which is combinational); so a sample taken at
edge k is on the pads during the period starting at edge k+1.

### Transmit frame bit timing at a mode change (exact)

Let `mode(E)` be the mode synchroniser's second flop after edge E (the `mimo` pin sampled at edge E-1) and
`txf(E)` the transmit-frame state register after edge E (set by the decision at edge E, which used `mode(E-1)`;
1 = first half / channel 1 period, as section 5 describes). The TX_FRAME lane of the ODDR inputs is then
D1(E) = `txf(E)` and D2(E) = `txf(E) & mode(E)`: the second-half value is combinational in the **current**
synchroniser output, not a registered copy.

## 5. Transmit path

The radio logic updates `tx_*` on `radio_clk` rising edges (so one io period after the pair's second half, in
two-channel mode). Two-channel mode: on a *second* period's edge take radio 1's sample (`tx_i1`, `tx_q1`) into the
output registers (it is driven during the next period, TX_FRAME high) and hold radio 0's sample (`tx_i0`,
`tx_q0`); on the following *first* period's edge move the held radio-0 sample into the output registers (driven
during the next period, TX_FRAME low). `tx_stb` pulses on the same edges and with the same value as `rx_stb`.
One-channel mode: `tx_stb` is 1 continuously; the sample driven each period is radio 0's if `{tx_i0, tx_q0}` is
non-zero, else radio 1's (so either radio may transmit when the other is silent; this is the default
`tx_1r1t_source`, section 8); TX_FRAME is high in the first
half and low in the second.

Checks the functional benches make: in every period the second-half value equals the bitwise inverse of the first-half value (the
model drives Q = ~I); two-channel: TX_FRAME equals bit 0 of I (the model gives radio 1 odd values, radio 0 even),
and the channel-2 period that follows a channel-1 period carries the same `[11:1]` (the pair comes from one
radio-clock sample); one-channel: no odd (radio-1) value is sent while radio 0's values are non-zero.

Lane order of the 14 output lanes everywhere (`tx_pad`, `run_lane`, the internal drive words): `[11:0]` data,
`[12]` TX_FRAME, `[13]` FB_CLK. FB_CLK is driven 1 in the first half and 0 in the second.

## 6. Pin guard

Purpose: the transmit pads must be high-impedance from FPGA configuration until the host turns them
on, and only once the AD9361 is sending a data clock, because in some chip modes the chip drives the same wires;
and the block must be able to prove, while running, that what it drives is what the wire shows.

- Controls `pins_oe`, `pins_test`, `pins_level`, `pins_clear` come from the bus clock: pass each through two io-clock
  flops (`ASYNC_REG`). The tristate of all 14 `IOBUF`s is the inverse of the synchronised enable, registered
  (initial value: tristated). Because the synchroniser runs on the data clock, no enable can take effect without
  a data clock. `pins_oe_q` = the enable as applied.
- Test mode: when the synchronised `pins_test` is 1, every lane drives the synchronised `pins_level` in both
  halves (FB_CLK and TX_FRAME included); otherwise the lanes carry section 5's values.
- `tx_pad` is the asynchronous pad readback (the `IOBUF.O` outputs, no register).
- `io_tog` toggles every io clock (initial 0).
- **Running comparator** (counts only outside test mode's concern: it runs always, but the eligibility rule
  below makes it harmless in test mode): register the pad readback on the io clock and compare it with what the
  block drove. The loop delay from the `ODDR` output through the pad and back into the capture flop is unknown
  (anything from slightly negative to one period), so a captured level may be any of the three most recently
  driven half-values of that lane straddling the capture instant. A lane is **eligible** in a period only when
  those three half-values are equal; an eligible lane **mismatches** when the captured level differs from that
  common value. Keep the pipeline such that, for a steady driven level, the comparison is exact and delay
  independent (simulation models have near-zero delay; hardware has up to about a period). Counting:
  only while the outputs have been enabled for the whole window (the enable register was 1 in both of the
  periods involved); `pg_cmp` += 1 in a period where any lane was eligible; `pg_mis` += 1 in a period where any
  eligible lane mismatched; `run_lane` |= the mismatching lanes. A synchronised `pins_clear` of 1 zeroes all
  three and takes priority. `run_cmp_g` and `run_mis_g` are the Gray codes (`x ^ (x >> 1)`) of the two counters,
  registered, so a reader in another clock domain can take them across the boundary.
- FB_CLK (1 then 0 every period) and the one-channel TX_FRAME are never eligible outside test mode, by the rule.
- **The window, exactly** (fixed to the half-period: this window ran on hardware for over 12 million io clocks
  with no false mismatch). Write D1(E) and D2(E) for the
  first-half and second-half values the ODDRs latch at io edge E (so D1(E) is on the pads during the first half of
  the period after E, D2(E) during its second half), pad(E) for the pad level registered at edge E, and drv(E)
  for the tristate register's state *after* edge E (1 = driving).
  - The capture pad(E) is **eligible** on a lane iff D1(E-1) == D2(E-1) == D1(E) on that lane.
  - It **mismatches** iff it is eligible and pad(E) != D1(E).
  - The counters and `run_lane` update at edge **E+1**, and only if drv(E-1) and drv(E-2) are both 1 (and
    `pins_clear` is not asserted): `run_cmp` += 1 if any lane was eligible, `run_mis` += 1 if any lane
    mismatched, `run_lane` |= the mismatching lanes. The Gray-coded outputs follow their counters one edge later.
  - So in a loop-delay-free model where pad(E) = D2(E-1), a fighter that forces a lane to a constant from edge F
    is named at edge F+2 at the earliest.
  - In particular the period in which the outputs are switched off does not count: the pads fall to the board's
    pull-downs while the drive history still holds data.

Checks the functional benches make: pads high-impedance and reading 0 (board pull-downs) after configuration with the
enable off; `io_tog` moving; with the enable on and no fighter, `run_cmp_g` decodes to more than 100 compared periods and
`run_mis_g` to 0 with `run_lane` 0 in a 3 us window of changing two-channel traffic; a stronger driver holding one data
lane is named in `run_lane` (that lane only) and the mismatch counter counts; clear empties them; outputs off again
releases the pads.

## 7. The primitive-free core (`CmosCore`)

The whole io-domain logic with the Xilinx primitives left out, so that netlists of it (for example two versions of
the package) can be compared by sequential equivalence with no primitive models (docs/VERIFICATION.md). `python -m amaranth_ad9361.cmos <out.v> --core
<core.v>` writes it. Ports:

| name | dir | width | meaning |
|---|---|---|---|
| `clk` | in | 1 | the io clock |
| `rst` | in | 1 | the io-domain reset (synchronous, the synchroniser output of section 3) |
| `mimo` | in | 1 | raw asynchronous input; the 2-flop synchroniser is inside the core |
| `rx_q1`, `rx_q2` | in | 12 each | the data IDDRs' `Q1` (rising-edge capture) and `Q2` (falling-edge capture) outputs |
| `frame_q1`, `frame_q2` | in | 1 each | the frame IDDR's `Q1` and `Q2` |
| `radio_ce` | out | 1 | the BUFGCE `CE` register |
| `rx_i0`, `rx_q0`, `rx_i1`, `rx_q1_out`, `rx_stb`, `rx_frame_q`, `tx_stb` | out | as in section 1 (`rx_q1_out` is section 1's `rx_q1`; the name avoids the IDDR input) |
| `tx_i0`, `tx_q0`, `tx_i1`, `tx_q1` | in | 12 each | as in section 1 |
| `od1`, `od2` | out | 14 each | the ODDR `D1` (first half) and `D2` (second half) values per lane, section 5 lane order |
| `tri` | out | 1 | the IOBUF `T` (1 = high-impedance) |
| `pad` | in | 14 | the IOBUF `O` readbacks (section 1's `tx_pad` comes straight from these in the wrapper) |
| `pins_oe`, `pins_test`, `pins_level`, `pins_clear` | in | 1 each | raw asynchronous inputs; synchronisers inside |
| `pins_oe_q`, `io_tog`, `run_lane`, `run_cmp_g`, `run_mis_g` | out | as in section 1 |

`CmosXilinx7` is exactly this core plus the primitives (BUFG, BUFGCE, IDDRs, ODDRs, IOBUFs) and the two reset
synchronisers, wired as the table says; nothing else.

## 8. Parameters

Both `CmosCore` and `CmosXilinx7` (and `generate()`, and the command line as `--index0-channel` /
`--tx-1r1t-source`) take two keyword parameters. The defaults reproduce sections 1 to 7 exactly (the golden netlist
in `tests/golden/` is the default core). The values are a board convention, not a property of the chip; the
defaults are the convention of the board the block was first built for, and other boards may choose differently.

| parameter | values | default | meaning |
|---|---|---|---|
| `index0_channel` | 2, 1 | 2 | the AD9361 channel the index-0 ports (`rx_i0`, `rx_q0`, `tx_i0`, `tx_q0`) carry; the index-1 ports carry the other |
| `tx_1r1t_source` | `"ch2_if_nonzero"`, `"ch1_if_nonzero"`, `"ch1"`, `"ch2"` | `"ch2_if_nonzero"` | the sample transmitted in one-channel mode, named by chip channel |

- `index0_channel = 1`: everything in sections 4 and 5 holds with "channel 1" and "channel 2" kept and the port
  indices exchanged. In two-channel mode the channel-1 period (RX_FRAME high, TX_FRAME high) still comes first on the
  wire: the held first-half sample goes to `rx_i0/rx_q0` and the second-half sample to `rx_i1/rx_q1`; on transmit,
  `tx_i0/tx_q0` goes out in the TX_FRAME-high period and `tx_i1/tx_q1` is the held sample of the TX_FRAME-low period.
  In one-channel mode both index pairs still receive the same sample. Latencies, strobes, the radio clock and the pin
  guard are unchanged.
- `tx_1r1t_source`, in one-channel mode only: `"ch2_if_nonzero"` drives chip channel 2's sample if its `{I, Q}` is
  non-zero, else channel 1's; `"ch1_if_nonzero"` the same with the channels exchanged; `"ch1"` / `"ch2"` always
  drive that channel's sample. The choice is made per period from the sample registered at that edge, with the same
  latency as section 4 "Latency". Two-channel transmit is not affected.
- `Ad9361Cmos` names the channels by chip number (`ch1_*`, `ch2_*`), so `index0_channel` does not apply to it; it
  takes `tx_1r1t_source` with the same meaning.
- Any other value is refused with `ValueError` at construction.
