# amaranth_zigbee.mac: 802.15.4 lower MAC for an OpenThread RCP

The blocks give an FPGA radio what an OpenThread radio co-processor (RCP) does in hardware, so that a host can
speak Spinel to OpenThread's `ot-daemon`/`otbr-agent`: CSMA-CA with CCA before host transmissions, the ACK wait
after them, one result per frame, and Frame Pending in automatic ACKs chosen from a source match table. Retries
stay on the host.

Status: written and tested in simulation first; since then built (Vivado, Kintex-7) into a complete receiver and
transmitter design and used on hardware as the radio of an OpenThread RCP that attached to a live Thread network.
CSMA-CA, the ACK wait and the result work on air.

## Files
- `mac.py`: `AckFilter` and `FrameParse` (one each per 802.15.4 receiver), `FrameParseBank`, `SrcMatch` (one),
  `MacTx` (one), module constants, and
  `parse_header`, the Python reference for FrameParse.
- `rx.py`: `ZigbeeRx` has two outputs for the MAC, `energy` and `carrier` (below).
- Tests: `tests/test_mac.py` (unit, ~30 s).

Not in this package: the top level that wires these beside the receivers, the automatic-ACK
generator (its timing; `AckFilter` makes the decision), the TX buffer and the TX state machine. The section "What the top level must provide" lists what it
has to do.

## Interfaces

All ports are synchronous to one clock (120 MHz in the reference design; `MacTx(sym_clocks)` sets the symbol
length in clocks). "Strobe" is a one-clock pulse.

### `AckFilter()`
| Port | Dir | Width | |
|---|---|---|---|
| `sof`, `data`, `stb` | in | 1, 8, 1 | from a `ZigbeeRx`: start of frame, PSDU bytes. Bytes at least 2 clocks apart |
| `eof`, `crc_ok` | in | 1, 1 | the receiver's end of frame and CRC verdict |
| `pan`, `short`, `ext` | in | 16, 16, 64 | this device's PAN ID, short and extended address (little-endian integers as read from a frame) |
| `enable` | in | 1 | 0: never `ack` |
| `ack` | out | 1 | combinational, in the clock of `eof`: acknowledge this frame |
| `seq` | out | 8 | sequence number to echo, held until the next frame; 0 when the frame suppresses it |
| `ack_req` | out | 1 | the frame's AR bit, from its first byte on |

The decision is IEEE 802.15.4-2024 6.6.2 for a device that is not scanning and not the PAN coordinator: frame
check sequence correct, destination PAN (when the frame carries one) equal to `pan` or the broadcast PAN 0xFFFF,
destination address equal to `short` (mode 2) or `ext` (mode 3), AR set (7.2.2.5), and not an ACK frame; a frame
with no destination address, or to the broadcast short address, is not acknowledged. Where the destination PAN
and address sit follows the frame control field (7.2.2): for frame versions 0 and 1 the sequence number is always
present and a destination address always comes with its PAN; for version 2 the Sequence Number Suppression bit
(7.2.2.7) and Table 7-2 (7.2.2.6) decide, so a version-2 frame with both addresses extended and PAN ID Compression
set, or with a destination address alone and compression set, carries no destination PAN and is taken as ours on
the address alone. FC bit 8 of a version 0/1 frame is reserved and does not move the layout. A frame that ends
before its destination address is complete is not acknowledged. Not checked: reserved frame types or versions,
security, IEs (the address fields come before them), group or implicit broadcast addresses.

### `FrameParse()`
| Port | Dir | Width | |
|---|---|---|---|
| `sof`, `data`, `stb` | in | 1, 8, 1 | from a `ZigbeeRx`: start of frame, PSDU bytes. Bytes at least 2 clocks apart |
| `ftype` | out | 3 | frame type |
| `fp`, `ar` | out | 1 | Frame Pending, ACK Request |
| `seq` | out | 8 | sequence number |
| `src_mode` | out | 2 | source addressing mode (2 short, 3 extended) |
| `src` | out | 64 | source address, little-endian integer as read from the frame |
| `dreq` | out | 1 | frame is a MAC command with id 0x04 (Data Request) |

Outputs are valid once the header has gone past and held until the next `sof`, so at the receiver's `eof` they
describe the frame just ended.

### `FrameParseBank(n, readers)`
FrameParse for n slots behind a folded receiver bank (`fold.ZigbeeRxBank`), whose events arrive as one tagged stream:
one header walker, each slot's parser state in LUT RAM (`amaranth_dsp.fold.SlotState`: 40 bits of walker state plus
the source address in eight byte lanes, so no read-modify-write of the address).

| Port | Dir | Width | |
|---|---|---|---|
| `slot`, `sof`, `stb`, `data` | in | log2 n, 1, 1, 8 | at most one event per clock; `sof` wins over `stb` as in FrameParse; a slot's bytes at least 2 clocks apart |
| `clear` | in | n | slot s held as if FrameParse had a ResetInserter on it: events ignored, fields read 0 until its next event after clear falls |
| `rd_slot[name]` | in | 8 | slot read by port `name`; a number >= n reads 0 (as an out-of-range `Array` of FrameParse outputs) |
| `rd[name][field]` | out | as FrameParse | combinational, for every field the port names |

`readers` is `{name: fields}` with fields from `FIELDS` (`ftype`, `fp`, `ar`, `seq`, `src_mode`, `src`, `dreq`).
Each port is its own LUT RAM copy of only the bits it needs, written in parallel; a port without `src` costs about
17 bits per slot. In every clock a port reads exactly what the outputs of a FrameParse fed that slot's events would
show, so the readers that used to index an `Array` of per-slot FrameParse outputs (an ACK scheduler at the
acknowledged slot, a CSMA engine at its slot) read a port instead.

### `SrcMatch(n_short=8, n_ext=8)`
| Port | Dir | Width | |
|---|---|---|---|
| `cmd`, `cmd_stb` | in | 32, 1 | table write port (format below) |
| `req` | in | 1 | strobe: decide for `mode`/`addr`/`dreq`/`pend_all` as they are on this clock |
| `mode`, `addr`, `dreq`, `pend_all` | in | 2, 64, 1, 1 | typically a `FrameParse`'s `src_mode`, `src`, `dreq`, plus a "pending for every Data Request" switch |
| `pending` | out | 1 | 2 clocks after `req`, held until the next decision |
| `done` | out | 1 | strobe with the new `pending` |

`pending = dreq & (pend_all | short hit (mode 2) | extended hit (mode 3))`.

Write port format (`cmd[31:24]` selects the operation; the values are the module constants):

| `cmd[31:24]` | constant | fields |
|---|---|---|
| 0x24 | `CMD_SRC_SHORT` | [15:0] short address, [18:16] entry, [23] valid |
| 0x25 | `CMD_SRC_EXT` | [15:0] 16 bits of an extended address, [17:16] which 16 bits (0 = bits 15:0), [20:18] entry, [23] valid |
| 0x26 | `CMD_SRC_CLEAR` | [0] invalidate every short entry, [1] every extended entry |

Other values of `cmd[31:24]` are ignored, so the port can share a command bus. Addresses are integers as they
read from the frame, little-endian: a short address as normally printed, an extended address as the EUI-64 is
normally printed (the frame carries it low byte first). A `CMD_SRC_EXT` write sets the entry's valid bit to [23]
every time, so write the four quarters with [23] = 0, 0, 0, 1. A write with [23] = 0 removes the entry.

### `MacTx(sym_clocks=1920)`
| Port | Dir | Width | |
|---|---|---|---|
| `go` | in | 1 | strobe: start CSMA-CA for the frame in the TX buffer |
| `go_direct` | in | 1 | strobe: the frame is being sent at once (no CSMA); only the ACK wait and result follow |
| `max_backoffs`, `min_be`, `max_be` | in | 4 each | macMaxCSMABackoffs, macMinBE, macMaxBE |
| `ack_wait` | in | 8 | macAckWaitDuration in symbols |
| `cca_ed`, `cca_cs` | in | 1 each | CCA by energy (mode 1), by carrier sense (mode 2); both = mode 3 with OR |
| `cca_thresh` | in | 8 | energy threshold, `ZigbeeRx.energy` units: busy if the CCA's mean is above it |
| `energy`, `rx_busy` | in | 8, 1 | from the receiver on the transmit channel: `energy`, `carrier` |
| `tx_req` | out | 1 | held from channel clear until `tx_start` |
| `tx_start`, `tx_done` | in | 1 each | strobes from the top level's TX state machine |
| `wr_en`, `wr_addr`, `wr_data` | in | 1, 8, 8 | snoop of the TX buffer writes (PHR at address 0) |
| `rx_eof`, `rx_crc_ok`, `rx_ftype`, `rx_seq`, `rx_fp` | in | 1, 1, 3, 8, 1 | received frames on the same channel (receiver `eof`/`crc_ok`, FrameParse fields) |
| `pending` | out | 1 | high from `go` to `tx_done` |
| `res`, `res_stb` | out | 24, 1 | one result per frame |
| `dbg_state` | out | 4 | FSM state, for a debug port |

`res` = `[23:16] status, [15:8] seq, [7] FP bit of the ACK received, [4:0] NB` (the number of CCAs that found the
channel busy); `result_payload()` builds it. Status values:

| status | constant | when |
|---|---|---|
| 0 | `ST_ACKED` | an ACK with the frame's sequence number came back within the wait |
| 1 | `ST_NO_ACK` | the wait ran out, or another `go`/`go_direct` arrived during it |
| 2 | `ST_CAF` | channel access failure: NB went past `max_backoffs` (NB = max + 1 in `res`); nothing was sent |
| 3 | `ST_SENT` | the frame went out with AR clear; no wait |

`mac.py` also carries constants `CMD_PUSH3`, `CFG_*`, `MAC_CFG_DEFAULTS` and `SRC_TX_RESULT`. They describe how the
reference design packed these ports into its own host command words and output stream; the blocks do not use
them. The defaults there (CSMA off; CCA by energy and carrier sense; threshold 0xFF, which never trips;
max backoffs 4; BE 3..5; ACK wait 54 symbols) are the standard's defaults and a safe starting point.

## Design

### Energy for CCA: `ZigbeeRx.energy`
The receiver runs an RSSI filter on every sample: `acc += min((i²+q²) >> 6, 2²⁴-1) - (acc >> 6)`, an EMA with
τ = 64 samples (6.4 µs). The frame RSSI is its value latched at the SFD. `energy` is the same quantity,
`log_encode(acc >> 6)` (8 steps per octave of power, 0.376 dB each), registered after every sample. It shares the
log encoder with the RSSI latch, so the frame RSSI and the CCA use the same scale.
`test_rx_energy_follows_the_rssi_filter` checks it sample by sample against `model._Rssi`. A receiver held in
reset reads energy 0 and is never busy, so CCA against a disabled receiver always finds the channel clear.

### CCA and CSMA-CA: `MacTx`
Unslotted CSMA-CA (802.15.4-2015 6.2.5.1): NB = 0, BE = macMinBE; wait a random number of unit backoff periods
(0 to 2^BE − 1, at 20 symbols each); then CCA. If the channel is busy: NB += 1, BE = min(BE + 1, macMaxBE), and if
NB > macMaxCSMABackoffs, report a channel access failure; otherwise back off again. If it is clear, transmit.

- Timer unit: half a symbol (960 clocks). Unit backoff = 40 units, CCA = 16, ACK wait = 2 × `ack_wait`.
- Random number: a free-running 16-bit Galois LFSR (x¹⁶+x¹⁴+x¹³+x¹¹+1), read when the backoff is loaded. The
  host's command timing makes the starting point effectively random. BE up to 8 is supported.
- CCA, 8 symbols: carrier sense ORs `rx_busy` (the receiver's `carrier`) over every clock of the window.
  `carrier` is `busy` minus the first symbol after acquisition: high once one preamble zero has been confirmed,
  and from then to the end of the frame. Plain `busy` was tried first and was wrong: in the model, noise causes
  ~1,280 acquisitions/s, each ~32 µs long, so ~18 % of 128 µs CCAs saw busy on an empty channel, and the first
  whole-design CSMA run backed off for 1.5 ms on noise alone. Over 0.2 s of model noise, 1 acquisition in 256
  reached a confirmed zero and none reached the SFD. A real frame raises `carrier` about 2 symbols into its
  8-symbol preamble (`test_rx_carrier_ignores_false_acquisitions_but_covers_a_frame`). Energy detection sums 16
  samples of `energy`, one per half symbol, and compares the mean (sum >> 4) with `cca_thresh`.
- Behind a folded receiver bank (`fold.ZigbeeRxBank`), `carrier` rises 4.42 µs later than a `ZigbeeRx`'s (its
  symbol decisions take 48 visits). `ZigbeeRxBank(early_carrier=True)` raises it from the undelayed search count at the
  first preamble symbol end instead, 0.4-0.6 µs before a `ZigbeeRx`'s; `energy` is not delayed in either case.
  Measured on the bank bus (first chip -> output, `tests/test_fold.py` bench, 5 frames at -9 to -27 dBFS): ZigbeeRx
  `busy` 17.3 µs, `carrier` 33.75 µs; bank `carrier` 38.17 µs, with `early_carrier` 33.17 µs.
- At channel clear, MacTx holds `tx_req` until the top level answers with `tx_start`.

### ACK wait
- The frame's AR bit and sequence number are snooped from the TX buffer writes (addresses 1 and 3: the PHR is at
  0) and latched at `go`/`go_direct`. A channel access failure therefore still carries the right sequence number.
- After `tx_done`, a frame with AR set waits `ack_wait` symbols for a received frame with good CRC, frame type 2
  (ACK) and the same sequence number. The ACK's own Frame Pending bit goes into the result. Wrong sequence
  numbers, bad CRCs and other frame types are ignored.
- Frames heard while transmitting (the radio's own frame, received by its own receiver) are data frames and do not
  end the wait.

### Frame Pending in automatic ACKs: `FrameParse` + `SrcMatch`
- `FrameParse` walks the header. It reads the frame control, then registers the offsets of the source address and
  the auxiliary security header: frame versions 0/1 drop only the source PAN under PAN ID compression; version 2
  follows 802.15.4-2015 Table 7-2. It also handles sequence number suppression (v2), the security control byte
  (key identifier modes 0-3, frame counter suppression in v2), and the command id (0x04 = Data Request), which is
  sent in the clear.
- When an automatic ACK is scheduled, the top level presents that frame's source, mode and Data Request flag to
  `SrcMatch` with `req`. SrcMatch compares against all entries in parallel (registered), then decides. With a
  registered input mux in front (as in the reference design) the decision is ready 4 clocks after the ACK is
  scheduled, long before the ACK goes out (192 µs). Latch `pending` when the ACK fires, so a later frame cannot
  change an ACK already on the air. The ACK's first FC byte is `0x02 | pending << 4`.
- Only Data Requests get FP from the table (as OpenThread's `otPlatRadioEnableSrcMatch` describes). Frames with
  IE Present are not parsed for the command id, so a 2015-version Data Request with header IEs never gets FP,
  not even with `pend_all` (its `dreq` is 0). See the limitations below.

## Timings (120 MHz clock)
| item | clocks | µs |
|---|---|---|
| symbol | 1920 | 16 |
| unit backoff (20 symbols) | 38,400 | 320 |
| CCA (8 symbols), 16 energy samples | 15,360 (one sample per 960) | 128 |
| CSMA bookkeeping per attempt (load, load2, decide) | ~4 | 0.03 |
| backoff + CCA, BE = 3/4/5 | ≤ 7/15/31 × 38,400 + 15,360 | ≤ 2.37 / 4.93 / 10.05 ms |
| worst-case CSMA to failure (defaults: 5 CCAs, BE 3,4,5,5,5) | ≤ 4.30 M | ≤ 35.8 ms |
| channel clear to TX start | 1 if the TX state machine is idle; else after an ACK in progress, up to ~0.55 ms | |
| ACK wait (default 54 symbols), from the end of the frame | 103,680 | 864 |
| ACK seen to `res_stb` | ~3 | < 0.1 |
| SENT result after the frame ends | ~3 | |
| FP decision after `req` | 2 (4 with a registered input mux) | 0.03 |

Measured in a whole-design simulation (BE 1, idle channel, random draw r = 1): `go` to the first TX sample was
448.1 µs (320 + 128). The test bench's ACK started 192 µs after the frame ended. The ACKED result came 546 µs after
the frame ended, within 2 samples of the receiver's own end-of-frame for the ACK. A second whole-design test sent
two Data Request polls through the down-converter and receiver and decoded the automatic ACKs from the TX samples:
`02 00 31` (no match) and `12 00 32` (matched, FP set).

## What the top level must provide
- **A TX buffer and TX state machine** that starts the frame on `tx_req` (answering `tx_start`) and reports
  `tx_done` when the modulator goes idle. Automatic ACKs take priority over `tx_req` and use no CCA, as the
  standard says.
- **One frame at a time with CSMA on.** After `go`, do not write the TX buffer until `res_stb`: a write during
  CSMA would overwrite the frame still waiting, and a second `go` while CSMA runs should be refused (the
  reference design ignores it, with no result). With CSMA off, the next frame may be written during an ACK wait;
  its `go_direct` ends the wait with `ST_NO_ACK`.
- **Dropped starts.** If the top level cannot start a frame because an automatic ACK or another transmission is
  on the air, and does not pass the request to MacTx, no result follows; the host needs a timeout (a few tens of
  ms covers the worst CSMA case).
- **Retries** belong to the host: on `ST_NO_ACK`, resend the same bytes (same sequence number) up to
  macMaxFrameRetries (3) times; on `ST_CAF`, report it upward (OpenThread decides).
- **Source match table.** Mirror the sleepy children: 8 short + 8 extended entries by default. When there are more
  children than entries, set `pend_all` (pending on every Data Request): correct, but it costs the children
  battery. The FP decision is made after the receiver's `eof`, so a host that needs "acked with frame pending"
  for a received frame recomputes it from the frame bytes (`parse_header`: dreq and source) and the table it wrote.
- **CCA threshold.** `cca_thresh` is in log units of digital power and depends on the RX gain. Calibrate it against
  a known level (a dBm offset per gain setting) before relying on energy detection. 0xFF leaves only carrier sense.

## Spinel / OpenThread mapping (for a host-side RCP)
| feature | Spinel / OT | block |
|---|---|---|
| CSMA-CA in the radio | `SPINEL_PROP_RADIO_CAPS` ⊇ `SPINEL_CAP_RADIO_CSMA` (`OT_RADIO_CAPS_CSMA_BACKOFF`); per-frame `csmaCaEnabled`, `maxCsmaBackoffs` in the `STREAM_RAW` transmit metadata | `go` vs `go_direct`, `max_backoffs` |
| ACK timeout in the radio | `OT_RADIO_CAPS_ACK_TIMEOUT` | ACK wait, `ack_wait` |
| transmit retries | `OT_RADIO_CAPS_TRANSMIT_RETRIES`, per-frame `maxFrameRetries` | the host loops on `ST_NO_ACK` |
| transmit done | `STREAM_RAW` reply / `LAST_STATUS`: `SPINEL_STATUS_OK`, `SPINEL_STATUS_NO_ACK`, `SPINEL_STATUS_CCA_FAILURE`; the ACK frame with its FP bit | `res`; the ACK's bytes come from the receiver |
| CCA threshold | `SPINEL_PROP_PHY_CCA_THRESHOLD` (dBm) | `cca_thresh` after calibration |
| source match | `SPINEL_PROP_MAC_SRC_MATCH_ENABLED`, `..._SHORT_ADDRESSES`, `..._EXTENDED_ADDRESSES` (insert / remove / replace) | `CMD_SRC_SHORT` / `CMD_SRC_EXT` / `CMD_SRC_CLEAR`; "enabled = false" maps to `pend_all` = 1 |
| acked with FP (rx metadata) | `mAckedWithFramePending` in the received frame's info | host recomputes (above) |
| energy scan | `SPINEL_PROP_MAC_SCAN_*` with ED | `ZigbeeRx.energy`, given a read path to the host |
| auto-ACK, PAN, short, ext | `SPINEL_PROP_MAC_15_4_PANID`, `_SADDR`, `_LADDR` | `AckFilter` `pan`, `short`, `ext` |

## Tests
| test | what | time |
|---|---|---|
| `tests/test_mac.py::test_ack_filter` | AckFilter on 2006 frames: short/extended destination, CRC, AR, wrong address/PAN, broadcast PAN, broadcast address, an ACK frame, a frame cut inside the address | 0.1 s |
| `::test_ack_filter_frame_version_2_layouts` | version-2 Table 7-2 layouts (no PAN, destination PAN only, destination alone), sequence number suppression, reserved FC bit 8 on a 2006 frame | 0.1 s |
| `::test_parse_reference_on_known_frames` | parse_header against 17 frames built field by field (Thread poll, key id modes 0-3, no compression, v2 Table 7-2 cases, seq suppression, IEs, ACK, data) | <0.1 s |
| `::test_frame_parse_gateware_on_known_frames` | the gateware on the same frames, also equal to parse_header | 0.1 s |
| `::test_frame_parse_gateware_matches_reference_on_random_headers` | 150 random headers (half commands), gateware = reference | 0.6 s |
| `::test_frame_parse_bank_matches_one_frame_parse_per_slot` | FrameParseBank(5) vs five FrameParse behind ResetInserters: random and known headers interleaved, random clears mid-frame, three ports at random slot numbers compared every clock | 9 s |
| `::test_src_match_table` | short/extended entries, quarters, valid bit, clear, pend_all, dreq = 0 | <0.1 s |
| `::test_csma_clear_channel_backoff_is_random_within_be` | 24 frames: wait = r unit backoffs + one CCA, r ∈ [0, 7], at least 5 distinct values | 1.1 s |
| `::test_csma_busy_channel_gives_channel_access_failure_after_five_ccas` | BE 0: exactly 5 CCAs, CAF, NB 5, no tx_req | <0.1 s |
| `::test_csma_backoff_exponent_grows_to_max_be` | defaults: total within the 7+15+31+31+31 bound | 0.6 s |
| `::test_cca_energy_threshold_and_mode_bits` | mean above threshold busy, equal clear; ED and CS mode bits | 0.1 s |
| `::test_busy_then_clear_reports_one_busy_cca` | NB = 1 reported with ACKED | <0.1 s |
| `::test_ack_wait` | ACKED with FP, wrong seq / bad CRC / non-ACK ignored, NO_ACK exactly at 54 symbols, superseded wait, SENT | <0.1 s |
| `::test_rx_energy_follows_the_rssi_filter` | `energy` = model RSSI filter, sample by sample | 7.6 s |
| `::test_rx_carrier_ignores_false_acquisitions_but_covers_a_frame` | noise with acquisitions: busy yes, carrier never; a frame: carrier within the preamble, continuous to eof | 17 s |

The two whole-design tests quoted under "Timings" belong to the design the blocks came from and are not shipped.

## Resources (Yosys 0.72 `synth_xilinx -family xc7`, blocks alone, rough)
| block | LUTs | FFs |
|---|---|---|
| AckFilter (×11) | ~102 each, ~1,120 total | 26 each, ~290 total |
| FrameParse (×11) | ~71 each, ~780 total | 116 each, ~1,280 total |
| SrcMatch | ~630 (mostly the 640-bit table's write decode and the compares) | 679 |
| MacTx | ~175 | 110 |
| top-level muxes in the reference design (64-bit 11:1 source, receiver fields) | ~250 (estimate, not synthesised) | ~110 |

For a folded receiver bank, `FrameParseBank(11)` with three readers (ACK slot: src_mode/src/dreq; two of
ftype/seq/fp) is ~381 LUT + 28 RAM32M and 11 FF (Yosys 0.72, classic `abc`) in place of 11 FrameParse (~814 LUT,
1,276 FF) and the readers' 11:1 muxes.

About 2.9k LUTs and 2.5k FFs in all, roughly 1.5 % of an XC7K325T. No DSP or BRAM. The table could move to LUTRAM if
it ever matters.

## Limitations and open questions
- No IE parsing: 2015-version frames with IE Present are never treated as Data Requests, and there are no
  Enhanced ACKs (Thread 1.2 CSL / enhanced frame pending). Thread 1.1-style polls (2006 frames) are fine.
- FP only for Data Requests, not for data frames from children (802.15.4-2015 allows FP on any ACK).
- The CCA threshold is uncalibrated, and in a wideband design one receiver gain serves every channel.
- Carrier sense on air was measured once: carrier-sense CCA reported busy in 0 of 49 CCAs on two 802.15.4
  channels, one of them under a strong nearby Wi-Fi access point, so Wi-Fi did not trip the preamble detector
  there. That is one site and one session; measure the channel-access-failure rate on air before relying on
  carrier sense elsewhere.
- An ACK in progress delays a cleared CSMA transmission by up to its own length. Strictly, the CCA result is then
  stale. With one TX chain there is no way round this, and the ACK itself held the channel.
