# Changelog

## 0.1.0 (unreleased)

First release, split out of a private SDR project.

- Named `amaranth-zigbee` (module `amaranth_zigbee`), like `amaranth-wifi` and `amaranth-ble`; it was first
  published in the source tree as `amaranth-ieee802154`. The module name `amaranth_ieee802154` is kept as a
  deprecated alias: importing it warns once with a `DeprecationWarning` and every submodule is the `amaranth_zigbee`
  module object. The alias is removed in 0.2.0.

- `ZigbeeRx`: non-coherent 2.4 GHz O-QPSK receiver at 10 MS/s with CRC, RSSI, energy and carrier-sense outputs.
- `ZigbeeRxBank` (`fold`): ZigbeeRx folded onto a channel bank's time-multiplexed bus (`amaranth_dsp.fold`): one
  pipelined receiver with per-bin state in RAM serves every bin, decision for decision equal to one ZigbeeRx per bin,
  every event a constant 530 clocks (4.42 us at 120 MHz) later; `early_carrier=True` raises `carrier` (CCA carrier
  sense) from the undelayed search count instead, 0.4-0.6 us before a ZigbeeRx's.
- `ZigbeeTx`: half-sine O-QPSK modulator at 60 MS/s with optional FCS generation.
- `FrameParseBank`: FrameParse for every slot of a folded receiver bank on its tagged event stream, per-slot state in
  LUT RAM (`amaranth_dsp.fold.SlotState`), fields read through combinational ports by slot number; per slot and per
  clock the same as one FrameParse per slot, including a per-slot clear that stands for a ResetInserter.
- `AckFilter`: the automatic-ACK decision for one receiver: incoming frame filtering on the destination PAN and
  address (frame versions 0-2, Table 7-2, sequence number suppression), AR set, not an ACK; holds the sequence number.
- `FrameParse`, `SrcMatch`, `MacTx`: MAC header parser, source match table for Frame Pending, CSMA-CA with CCA
  and the ACK wait.
- numpy golden models (`tx_golden`, `rx_model`), simulator harnesses and a PER sweep; 51 tests, 7 marked slow.
- Constants checked against the IEEE 802.15.4 symbol-to-chip table and the standard's worked FCS example.
- `enhack`: `EnhAck`, the Enhanced ACK of 802.15.4-2015 built inside the turnaround (header capture and walk, the ACK
  with security header, CSL IE and per-peer IE bytes, the CSL phase and CCM* MIC-32 written at the grant), and
  `CslSchedule`; `enhack_model`, the same in plain Python. New dependency: amaranth-crypto (the AES core).
- `mac.AckFilterBank`: `AckFilter` for a folded receiver bank (one filter, per-slot state in LUT RAM), checked
  against one `AckFilter` per slot.
- `timedtx`: `TimedTx` (a frame sent at a sample time, optional CCA before it, the ACK wait after it) and
  `EnergyDetect` (peak energy per selected channel over a duration).
- `spec/Fcs.md`: the frame check sequence as a literate Cryptol specification; `crc16_byte` is formally proved
  against it.
- `spec/Frame.md`: the receiver after its front end as a literate Cryptol specification (frequency-sign patterns,
  symbol decisions, an evaluator taking one candidate per step, framing), checked against the numpy model.
  `ZigbeeRxBank` is formally proved to follow it for every bin (frame machine, evaluator and counter, and the per-bin
  memory schedule on its netlist), and `ZigbeeRx`'s evaluator and counter too (`formal/`, `zbank_*`, `zrx_*`).
