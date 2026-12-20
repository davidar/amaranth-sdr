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
