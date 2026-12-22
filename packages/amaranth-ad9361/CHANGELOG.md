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
- Fixed before release: the loop checker's chain-B guard rejected the word 0xFFFFFF, which the PRBS passes once per
  period, so about one verify in six reported a false chain-B error on hardware. It now rejects 0, the stuck word, as
  chain A does. Regression test `test_loopback_checker_all_ones_word_is_not_an_error`.
