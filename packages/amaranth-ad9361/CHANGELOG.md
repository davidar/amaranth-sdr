# Changelog

## 0.1.0 (unreleased)

First release.

- `Ad9361Cmos` (wiring component with sample streams and a driven radio clock domain), `CmosXilinx7` (flat ports),
  `CmosCore` (primitive-free core) for the AD9361 CMOS dual-port full-duplex DDR interface, 1R1T/2R2T at run time,
  with the pin guard.
- Board conventions as parameters with the first board's values as defaults: `index0_channel` (which AD9361 channel
  the flat index-0 ports carry) and `tx_1r1t_source` (the one-channel transmit sample).
- The specification the block is implemented from, docs/SPEC.md.
- Golden netlist of `CmosCore` 0.1.0 and a bounded equivalence check against it.
- `Ad9361Lvds`, `LvdsXilinx7`, `LvdsCore` for the AD9361 LVDS dual-port full-duplex DDR interface in 2R2T: SERDES and
  delay primitives, frame search, loopback/PRBS checker for tap calibration, pin guard; board conventions as
  parameters (`chain_a_channel`, `taps`, `iodelay_group`, `sync_wait`); behaviour in docs/LVDS.md; golden netlist of
  `LvdsCore` 0.1.0 and a bounded equivalence check against it.
- `amaranth_ad9361.tx`: `TxRate` (a host sample stream at one of several rates, interpolated to the DAC rate, with
  a tail that keeps the transmitter keyed while the filters ring out; uses amaranth-dsp, the optional `tx` extra),
  `IqGuard` (a streamed transmit path's watchdog: length, starvation and duty limits, no off switch) and `HostWdt`
  (a latched host-liveness watchdog) with `hostwdt_units()`; behaviour, guarantees and limits in docs/TX.md;
  golden netlists of `IqGuard` and `HostWdt` 0.1.0 (small parameters) with bounded equivalence checks.
- `amaranth_ad9361.spi.SpiMaster`: batched SPI for the AD9361 register port (the chip's own launch/sample edges) and a
  mode-0 device on a second select, tagged messages with one reply each, a snoop tap of completed AD9361 ops and an
  optional background poll of a register between host messages; `spi_write`/`spi_read`/`spi_wait` op builders.
  Behaviour in docs/CONTROL.md section 1.
- `amaranth_ad9361.gpio.GpioAtr`: ATR control of two chains' front-end GPIO with kill, swap and an optional transmit
  permit that keeps the amplifier enable bits off outside permitted transmit states; docs/CONTROL.md section 2.
- `amaranth_ad9361.rxgain`: `RxGainSnoop` (a receiver's manual gain index from `SpiMaster`'s snoop, valid only while
  the receiver is in manual gain mode, cleared by soft and pin resets), `GainXfer` (toggle-handshake word crossing,
  self-recovering after either side's reset) and `RxGainPath` (both); docs/CONTROL.md section 3.
- `amaranth_ad9361.gainstep.GainStepper`: steps one receive chain's gain down with CTRL_IN pulses while the radio
  transmits and back up after a holdoff (equal ups and downs, a configuration guard against clamping at index 0,
  manual pulses for set-up, back to power-up on a chip reset).
- `amaranth_ad9361.loseq.LoSeq`: fast-lock LO sequencer: recalls RX/TX fast-lock profiles and sets the RX port as
  its own SPI message between host messages (skid FIFO, reply interception, timeout fault), raises `gate` around each
  move, goes home on a dwell, a command or a watchdog trip, hands the LO back on a foreign write, counts epochs, keeps
  a timed-start queue and a per-profile MHz table (`rx_mhz`, the BLE-step shift `lo_ble`), and emits GO/DONE event
  words. Opcodes, event source, timings and depths are parameters; docs/CONTROL.md section 4.
  A `hold_timed` input keeps due timed GOs queued while high (a client that moved the LO with an immediate GO keeps
  it without cancelling the queue).
- Fixed before release: the loop checker's chain-B guard rejected the word 0xFFFFFF, which the PRBS passes once per
  period, so about one verify in six reported a false chain-B error on hardware. It now rejects 0, the stuck word, as
  chain A does. Regression test `test_loopback_checker_all_ones_word_is_not_an_error`.
