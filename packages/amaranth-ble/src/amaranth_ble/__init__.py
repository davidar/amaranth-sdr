"""amaranth_ble: Bluetooth LE 1M PHY blocks and data-channel selection for Amaranth HDL.

Modules (import them directly):

    rx           BleRx: GFSK receiver, 4 MS/s complex in, dewhitened PDU bytes + CRC check + RSSI out
    guard        GuardedBleRx, guard_rx: BleRx behind header sanity rules (length per PDU type, AUX-only types on a data
                 channel on the advertising access address): impossible frames are cut after 8 or 16 us
    header       the header rules without Amaranth: tables, Python references, header_cut (host-side models)
    fold         BleRxBank: one pipelined receiver serving every bin of a 30-bin channel bank (a folded BleRx,
                 per-bin state in RAM), event for event and clock for clock equal to one (Guarded)BleRx per bin
    tx           BleTx: GFSK modulator, PDU bytes in, 60 MS/s complex out (CRC and whitening added) = BleFramer (the
                 framing, as a symbol stream) + amaranth_dsp.gfsk.GfskMod
    timedtx      TimedTx: when a frame goes out: at a sample time, or a fixed time after a received frame (T_IFS),
                 with an address match for active scanning; two-bank PDU buffer, result events
    csa          Csa2: channel selection algorithm #2 as a small FSM; Python references csa1, csa2
    ccm          AesCcm: link-layer AES-CCM peripheral for a soft CPU (whole PDU in place, MIC appended/checked) on
                 one of three AES-128 cores (amaranth_crypto.aes); Python references aes128_encrypt, ccm_ref, ble_nonce
    model        numpy golden models: framing (preamble, AA, whitening, CRC-24), GFSK generator, channel emulation,
                 bit-exact rx_model and tx_model
    simutil      simulator harnesses run_rx, run_tx, run_tx_frames
    synth_check  script: Verilog and a Yosys resource count (python -m amaranth_ble.synth_check OUTDIR)
"""
__version__ = "0.1.0"
