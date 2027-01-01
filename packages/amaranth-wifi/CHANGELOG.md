# Changelog

## 0.1.0 (unreleased)

First release, split out of a private SDR project.

- `WifiCsi`: 802.11a/g OFDM channel-state receiver at 60 MS/s in (mixer, third-band /3 decimator, STF detector,
  CFO, LTF timing and channel estimate, L-SIG, HT-SIG detection, FCS check of 6 and 9 Mbit/s frames), one record of
  52 CSI values per frame, with an SNR / CFO record gate, a rate limiter and a status record.
- `WifiApRx`: streaming OFDM receiver for an access point, all eight legacy rates, address table, an end-of-frame
  strobe in time for a SIFS ACK, energy and frame CCA. With `csi=True` it also sends `WifiCsi`'s channel-state
  records (same format, record gate, rate limiter and command fields) from its own LTF estimate, without delaying
  its frames or ACKs; `WifiAp(csi=True)` passes them on (docs/APRX_NOTES.md "Channel-state reports").
- `WifiApRx(csi=True, htsig=True)` / `WifiAp(csi=True, rx_htsig=True)`: HT-SIG decode (a second Viterbi pass over
  the two HT-SIG symbols, no HT data decode) for the channel-state reports: word 3 carries MCS, CBW 40, STBC, short
  GI, CRC ok, aggregation, FEC coding, not sounding, smoothing and Ness, and an HT frame's byte count is HT-SIG
  LENGTH when the CRC passed (docs/APRX_NOTES.md "HT-SIG"). Off by default.
- `WifiCsi` is deprecated in favour of `WifiApRx(csi=True)` and will be removed in 0.2.0; `fixed.py`, the record
  format and the tools that compare against it stay.
- `host/wifihost` (tooling beside the package, not installed): the host side of the access point and client: a mac80211_hwsim netlink client, the relay
  that puts hostapd / wpa_supplicant on the gateware MAC (`HwsimRelay`), its transmit queue and beacon scheduler, a
  radio interface with a software radio, session analysis, and an end-to-end test with the real daemons.
- `DsssRx` / `DsssTx`: clause 15/16 DSSS at 1 and 2 Mbit/s (long and short preamble; CCK headers recognised).
- `WifiTx`: OFDM modulator for all eight legacy rates with an x3 interpolator to 60 MS/s, a fast ACK path and
  beacon TSF insertion.
- `WifiAp`: the receivers and transmitters with a small real-time MAC (SIFS ACKs, CSMA/CA, two-frame TX buffer,
  TSF, ACK wait).
- `ApMac(beacon_pifs=True)` / `WifiAp(beacon_pifs=True)`: a beacon (TSF insertion, start time, no ACK) contends
  with PIFS (DIFS - one slot) and no backoff from its TBTT and after each busy period (IEEE Std 802.11-2024
  10.3.2.3.4); every other frame keeps DIFS and backoff. Off by default.
- numpy models: a float OFDM receive front end, bit-exact fixed-point models of every gateware block, a
  transmitter with management-frame builders checked against the IEEE Std 802.11-2024 Annex I.1 example, an
  all-rate demodulator, a blind DSSS beacon reader; Verilator harnesses for the two OFDM receivers; air-recording
  tools.
- `ApMac`: a DSSS frame's header CCK bit, the `dsss_cck` counter and the octet filter follow the frame's own rate.
  They used the receiver's end flag, which still holds the previous frame's value at the next start, so the octets
  of a frame after a header-only CCK frame were dropped from the word stream. EOF [20] keeps meaning "CCK header
  only" (`ApWords` reports it as `header_only`).
- `DsssRx(cck=True)`: CCK PSDU decode at 5.5 and 11 Mbit/s (clause 16.3.6.6), long and short preamble: a chip
  clock from the SFD with a matched-filter interpolator, early-late timing and a carrier-offset derotation estimated
  on the header; codeword search over Equation 16-1; bytes, FCS, RA match and ACK request as for the Barker rates.
  Bit-exact model `DsssRxModel(cck=True)`, sensitivity study `cckswep`. `WifiAp(rx_cck=True)` passes it on. Off by
  default (netlist unchanged).
- `DsssRx(capture=True)`: a frame gives way to a stronger DSSS preamble that starts inside it (a peak 5 or more
  samples off its timing, or twice its energy, for 8 symbols), so an ACK or a client frame overlapping another
  frame's tail is received. Model `DsssRxModel(capture=True)`, study `dsss_eval capture`; `WifiAp(rx_capture=True)`.
  Off by default (netlist unchanged). APRX_NOTES "Second receiver context" has the OFDM counterpart (designed, not
  built).
- `dsss_air --cck --capture`, `python -m amaranth_wifi.dsssrx OUTDIR --cck --capture`.
