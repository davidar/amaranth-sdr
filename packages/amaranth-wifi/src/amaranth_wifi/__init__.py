"""IEEE 802.11 PHY blocks for Amaranth HDL, with the numpy models they are tested against.

Gateware: WifiApRx (aprx: streaming OFDM receiver with a SIFS-ready end strobe; csi=True adds one channel-state
record per frame), WifiCsi (wifirx: the separate OFDM channel-state receiver, deprecated), DsssRx / DsssTx (1 and 2 Mbit/s), WifiTx (OFDM modulator, all eight legacy rates) and WifiAp (ap: the
receivers, transmitters and a small real-time MAC for an access point). Models: model (float OFDM receive front
end), fixed / aprx_fixed / dsss_fixed (bit-exact fixed-point models), txmodel (modulator and frame builders,
checked against IEEE Std 802.11-2024 Annex I.1), ofdmdemod, dsss. Submodules are imported on demand."""
