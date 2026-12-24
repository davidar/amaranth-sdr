"""amaranth_ieee802154: IEEE 802.15.4 2.4 GHz O-QPSK PHY and lower-MAC blocks for Amaranth HDL.

Modules (import them directly):

    rx       ZigbeeRx: non-coherent O-QPSK receiver, 10 MS/s complex in, PSDU bytes + CRC/RSSI/energy out
    fold     ZigbeeRxBank: ZigbeeRx folded onto a channeliser bank's bus, one pipelined receiver for every bin
    tx       ZigbeeTx: O-QPSK half-sine modulator, bytes in, 60 MS/s complex out
    mac      FrameParse, SrcMatch, MacTx: header parser, source-match table (frame pending), CSMA-CA + CCA + ACK wait
    model    numpy golden models: constants, frame building, waveform generator, bit-exact tx_golden and rx_model
    simutil  simulator harnesses run_rx, run_tx
    sweep    script: packet error rate sweep on the model (python -m amaranth_ieee802154.sweep [frames per point])
"""
__version__ = "0.1.0"
