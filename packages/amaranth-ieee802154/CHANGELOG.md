# Changelog

## 0.1.0 (unreleased)

First release, split out of a private SDR project.

- `ZigbeeRx`: non-coherent 2.4 GHz O-QPSK receiver at 10 MS/s with CRC, RSSI, energy and carrier-sense outputs.
- `ZigbeeRxBank` (`fold`): ZigbeeRx folded onto a channel bank's time-multiplexed bus (`amaranth_dsp.fold`): one
  pipelined receiver with per-bin state in RAM serves every bin, decision for decision equal to one ZigbeeRx per bin,
  every event a constant 530 clocks (4.42 us at 120 MHz) later.
- `ZigbeeTx`: half-sine O-QPSK modulator at 60 MS/s with optional FCS generation.
- `FrameParseBank`: FrameParse for every slot of a folded receiver bank on its tagged event stream, per-slot state in
  LUT RAM (`amaranth_dsp.fold.SlotState`), fields read through combinational ports by slot number; per slot and per
  clock the same as one FrameParse per slot, including a per-slot clear that stands for a ResetInserter.
- `FrameParse`, `SrcMatch`, `MacTx`: MAC header parser, source match table for Frame Pending, CSMA-CA with CCA
  and the ACK wait.
- numpy golden models (`tx_golden`, `rx_model`), simulator harnesses and a PER sweep; 39 tests, 6 marked slow.
- Constants checked against the IEEE 802.15.4 symbol-to-chip table and the standard's worked FCS example.
- `spec/Fcs.md`: the frame check sequence as a literate Cryptol specification; `crc16_byte` is formally proved
  against it.
