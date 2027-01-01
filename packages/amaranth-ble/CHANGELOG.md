# Changelog

## 0.1.0 (unreleased)

First release, split out of a private SDR project.

- `BleRx`: LE 1M GFSK receiver at 4 MS/s: vectoring CORDIC, symbol-integrated discriminator, preamble + access
  address correlator with DC estimate, dewhitening, CRC-24, RSSI; no multipliers.
  An `abort` input gives up on the frame being received (no eof after that clock) and returns to sync search without disturbing the
  sample ring, for callers that check a frame as it arrives, e.g. an impossible length byte. It is ignored while
  searching, including in the clock that commits a sync (where it used to leave a sof with no frame behind).
  Its demodulator and sync search are `amaranth_dsp.gfsk_rx`'s front end, built into the block (the netlist is the one it
  was); GFSK packets that are not BLE are that package's business (`GfskSync`, `GfskFramer`, `GfskRx`).
- `GuardedBleRx` (`guard.py`): `BleRx` behind header sanity rules after Core Specification Vol 6 Part B 2.3: on an
  advertising channel the length must fit the PDU type (unknown types abort), on a data channel it must not exceed
  `max_len`, and on a data channel on the advertising access address only AUX PDU types (3, 5, 7, 8) are accepted
  (`aux_only`). A broken rule ends the frame at that byte with `aborted` (and `aborted_type`) and `crc_ok` 0, and
  the receiver returns to sync search, so a false sync in noise costs 8-16 µs instead of up to 2 ms of blind time.
  `aux_ext` (default: follows `aux_only`) adds the extended-header rule on those channels for PDU types 7 and 8: a
  zero length, an Extended Header Length beyond the payload, or flags naming more fields than it end the frame after
  octet 1, 2 or 3 (a type abort), the checks a receiving link layer makes before it parses the header (Python
  reference `aux_ext_ok`). `aux_ext=False` builds the earlier receiver exactly; `BleRxBank` takes the same option.
- `header.py`: the header rules' tables and Python references (`adv_len_ok`, `aux_type_ok`, `aux_ext_ok`,
  `ext_hdr_need`) without Amaranth, and `header_cut(pdu, adv, ...)`: what a guarded receiver does with a PDU (delivered
  whole, or cut after octet k by the length or the type rules), for host software that models the receiver.
  `guard.py` re-exports them.
- `guard_rx(m, rx, io, adv=..., ...)` (`guard.py`): the header rules around a `BleRx` inside a component with its own
  port set; `adv` is a 1-bit value (as `GuardedBleRx`'s port) or `True` / `False` to fix the channel's rule when
  building, and the "on the advertising access address" flag is any 1-bit value (`GuardedBleRx` compares the access
  address). `GuardedBleRx` is built from it (same logic, proved equivalent with Yosys).
- `BleRxBank` (`fold.py`): one pipelined receiver for every bin of a 30-bin channel bank, the per-bin state of a
  `BleRx` kept in RAM (`amaranth_dsp.fold`); unrolled CORDIC, the 40-tap correlator computed in parallel by an exact
  integer rewriting of `BleRx`'s sums, one multiplier. Per bin the same syncs, bytes, ends, CRC verdicts and RSSI
  as a `GuardedBleRx` (or `BleRx`) on that bin, in the same clocks. Yosys (xc7): about 2,500 LUT, 3,900 FF, 7 RAMB36,
  1 DSP, against about 25,900 LUT and 58 RAMB18 for 29 `GuardedBleRx`.
  Formally proved, for every bin and any interleaving of bins, to follow the link-layer specification
  `spec/Link.md` as `BleRx` does, with its per-bin memories' read/write schedule proved on its netlist
  (`formal/`, `blerxbank_link`, `blerxbank_sched`, `binstate_entry`).
- `BleTx`: LE 1M GFSK modulator at 60 MS/s (Gaussian BT 0.5, h 0.5) with CRC-24 and whitening: a `BleFramer` in
  front of `amaranth_dsp.gfsk.GfskMod` (the symbol engine moved there and was made generic; output unchanged clock
  for clock, held by golden traces of the earlier code).
- `BleFramer`: the BLE framing alone (preamble, access address, whitening, CRC-24) as a symbol stream with
  `GfskMod`'s handshake, so BLE packets and other framings can share one modulator.
- Removed before release: `BleTx`'s `raw` and `lead` ports (a raw mode for other GFSK framings: carrier lead, then
  bare bytes). Non-BLE framings belong in front of a `GfskMod`, beside a `BleFramer`, not inside `BleTx`.
- `Csa2`: channel selection algorithm #2 as a multi-cycle FSM (17 clocks, at most 56 when remapping); Python
  references for algorithms #1 and #2.
- `AesCcm`: link-layer AES-CCM peripheral for a soft CPU, after Nordic's CCM peripheral: key / counter / direction /
  IV registers, a 512-byte PDU buffer, one in-place encrypt (MIC appended, length + 4) or decrypt (MIC checked,
  length - 4) per START; the ECB registers double as a plain AES-128 block. Three own encrypt-only AES-128 cores with
  the key schedule on the fly (`lut32` 51 clocks per block, `lut128` and `tbox128` 11); `aes128_encrypt` (FIPS-197)
  and `ccm_ref` (RFC 3610, BLE profile) references; the Core specification's encryption sample data as `SAMPLE_*`.
  The AES-128 cores and `aes128_encrypt` moved to amaranth-crypto (`amaranth_crypto.aes`); `amaranth_ble.ccm` imports
  them and re-exports the names, and amaranth-ble now depends on amaranth-crypto. The netlists are unchanged.
- numpy golden models (`rx_model`, `tx_model`, framing, channel emulation) and simulator harnesses.
- `TimedTx`: when a frame goes out: at a sample time, or a fixed time after a received frame (T_IFS), with an address
  match and re-arm for active scanning; a two-bank PDU buffer and a result stream. Plain ports: the modulator, the
  transmit chain's owner and the host interface are the user's.
- Constants checked against the Bluetooth Core Specification: CRC and whitening shift registers transcribed from
  Vol 6 Part B, channel selection against the sample data of Vol 6 Part C.
- `spec/Link.md`: the link layer between the access address and the end of the packet (whitening, bytes, length,
  CRC-24, abort) as a literate Cryptol specification after Core Specification Vol 6 Part B. It agrees with `model.py`'s
  framing and is the reference `BleRx` is formally proved against.
- `follow.py`: a Python model for following connections, no gateware: `parse_connect_ind`, `parse_ll_control`,
  `ConnectionFollower` (event counter, channel and anchor time of every event from the CONNECT_IND; the first packet heard in
  an event re-anchors it; LL_CONNECTION_UPDATE_IND and LL_CHANNEL_MAP_IND take effect at their instants; ends on
  LL_TERMINATE_IND or supervision timeout) and `plan_receivers`, which gives each receiver of a per-channel bank the
  connection that comes by next.
