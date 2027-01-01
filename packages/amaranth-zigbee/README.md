# amaranth-zigbee

The IEEE 802.15.4 PHY and MAC used by Zigbee and Thread, as blocks for [Amaranth HDL](https://amaranth-lang.org/):
the 2.4 GHz O-QPSK PHY (a non-coherent receiver and a half-sine modulator) and the timing-critical parts of the
lower MAC that an OpenThread radio co-processor (RCP) expects from its radio (CSMA-CA with CCA, the ACK wait, Frame Pending by
source match). The receiver is bit-exact with a numpy model, so the model's long sensitivity runs stand for the
gateware.

The package was first called `amaranth-ieee802154`. The old module name `amaranth_ieee802154` still imports, as an
alias of `amaranth_zigbee` that warns once (`DeprecationWarning`); it is removed in 0.2.0.

| Module | Block | What it does |
|---|---|---|
| [`spec/Fcs.md`](spec/Fcs.md) | | The frame check sequence as a specification to read and run (literate Cryptol); the gateware's CRC byte update is formally proved against it |
| [`spec/Frame.md`](spec/Frame.md) | | The receiver after its front end as a specification to read and run (literate Cryptol): patterns, symbol decisions, the one-candidate-per-step evaluator, framing. `ZigbeeRxBank`'s frame machine and evaluator, and `ZigbeeRx`'s evaluator, are formally proved against it |
| `amaranth_zigbee.rx` | `ZigbeeRx` | Non-coherent O-QPSK receiver: 10 MS/s complex in, PSDU bytes, CRC, RSSI out |
| `amaranth_zigbee.fold` | `ZigbeeRxBank` | `ZigbeeRx` folded onto a channel bank's bus: one pipelined receiver serves every bin, decision for decision the same as one `ZigbeeRx` per bin |
| `amaranth_zigbee.tx` | `ZigbeeTx` | Half-sine O-QPSK modulator: bytes in, 60 MS/s complex out, optional FCS |
| `amaranth_zigbee.mac` | `AckFilter` | Decides at end of frame whether a received frame asks this device for an ACK (destination PAN and address, AR, frame versions 0-2) |
| | `FrameParse` | Walks each received MAC header: type, FP, AR, seq, source address, Data Request |
| | `AckFilterBank` | `AckFilter` for every slot of a folded receiver bank: one filter on the tagged event stream, per-slot state in LUT RAM |
| | `FrameParseBank` | `FrameParse` for every slot of a folded receiver bank: one walker on the tagged event stream, per-slot state in LUT RAM, read ports by slot |
| | `SrcMatch` | Source match table (8 short, 8 extended) deciding Frame Pending in automatic ACKs |
| | `MacTx` | Unslotted CSMA-CA with CCA, the ACK wait, one result word per transmitted frame |
| `amaranth_zigbee.enhack` | `EnhAck` | The Enhanced ACK of 802.15.4-2015, composed inside the ACK turnaround: captures each frame's header, parses it, builds the ACK (addresses, security header, CSL IE, per-peer IE bytes with RSSI look-ups), then writes the CSL phase for the real air time and the CCM* MIC-32 |
| | `CslSchedule` | The CSL receive schedule: next sample time, period, window |
| `amaranth_zigbee.timedtx` | `TimedTx` | One frame sent at a sample time from its own buffer, with optional CCA in the 8 symbols before it and the ACK wait after it; one result per arm |
| | `EnergyDetect` | Peak energy of each selected channel over a duration (the ED scan, all channels of a multi-channel receiver at once) |
| `amaranth_zigbee.enhack_model` | | the same in plain Python (no Amaranth): header walk, Frame Pending rule, CSL phase, CCM* MIC, the whole Enh-ACK for a frame |
| `amaranth_zigbee.model` | | numpy golden models: constants, frame building, waveform generator, bit-exact `tx_golden` and `rx_model` |
| `amaranth_zigbee.simutil` | | simulator harnesses `run_rx`, `run_tx` |
| `amaranth_zigbee.sweep` | | packet error rate sweep on the model: `python -m amaranth_zigbee.sweep 300` |

Provenance: extracted from a private SDR station project, where 11 of these receivers ran at once behind a
channeliser on an AD9361-based Kintex-7 FPGA board. Status: tested in simulation, gateware bit-exact against the
numpy models; on that hardware it received live Thread traffic, its frames were acknowledged by commercial Thread
devices, and the MAC blocks served an OpenThread RCP that attached to a Thread network. Version 0.1.0, not on
PyPI. Depends on [amaranth-dsp](../amaranth-dsp) for the log encoding of RSSI and energy.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages
pip install -e amaranth-dsp -e "amaranth-zigbee[test]"
cd amaranth-zigbee && python -m pytest -q -m "not slow"     # 58 tests, several minutes
```

```python
import numpy as np
from amaranth_zigbee import model, simutil

psdu = model.with_fcs(bytes([0x41, 0x88, 0x2A, 0xCD, 0xAB, 0xFF, 0xFF, 0x34, 0x12]) + b"hello")
i60, q60 = model.tx_golden(model.ppdu(psdu))         # bit-exact ZigbeeTx output, 60 MS/s
x = np.concatenate([np.zeros(200), model.tx_to_rx_rate(i60, q60), np.zeros(200)])  # to 10 MS/s
i, q = np.round(x.real * 8000).astype(int), np.round(x.imag * 8000).astype(int)
events = simutil.run_rx(i, q)                        # ZigbeeRx gateware in Amaranth's simulator (~15 s)
assert events == model.rx_model(i, q)                # event for event with the numpy model
print(model.frames_from_events(events)[0][2] == psdu)  # True
```

Requires Python 3.11 or newer, Amaranth 0.5, numpy and scipy. Tested locally with Python 3.14, Amaranth 0.5.10,
numpy 2.5 and scipy 1.18; the repository's CI runs the fast tests on Python 3.12 and 3.13.

## Interface contract

### Clock and sample rate

- One clock domain at 120 MHz.
- `ZigbeeRx` takes 10 MS/s complex samples (5 per chip) and needs at least 4 clocks between input strobes; behind
  a `Ddc` or a 12-bin channeliser it gets one every 12 clocks. 5 samples per chip is built into the receiver
  (`model.SPS`) and is not a parameter.
- `ZigbeeTx` produces 60 MS/s (30 samples per chip, `model.TX_SPS`), one sample every second clock while busy,
  self-timed from the start of the frame. It is not locked to an external sample strobe.
- `MacTx(sym_clocks=1920)` counts one 16 us symbol as 1920 clocks; pass another value for another clock.

### Blocks

#### `ZigbeeRx()`

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in` | in | s16 | 10 MS/s channel samples |
| `stb_in` | in | 1 | one per sample, at least 4 clocks apart |
| `data`, `stb` | out | 8, 1 | PSDU bytes (FCS included) |
| `sof` | out | 1 | after the PHR (32 us after the SFD); `length` and `rssi` valid from here |
| `length` | out | 7 | PHR frame length |
| `eof` | out | 1 | after the last byte; `crc_ok`, `ack_req`, `seq` valid with it and held |
| `crc_ok`, `ack_req` | out | 1 | `crc_ok` needs length >= 5 |
| `seq` | out | 8 | MAC sequence number |
| `rssi` | out | 16 | log code (`amaranth_dsp.logenc`) of the power filter, latched after the SFD |
| `busy` | out | 1 | locked to a frame, from acquisition to abort or `eof` |
| `energy` | out | 8 | the same power filter every sample, log-encoded (for CCA) |
| `carrier` | out | 1 | busy past the first confirmed preamble symbol (CCA carrier sense) |

One 16x16 multiplier, no CFO correction. Sensitivity under "Headline results" below.

#### `ZigbeeRxBank(m=12, early_carrier=False)`

The receiver for every bin of a channel bank (`amaranth_dsp.channelbank.ChannelBank("zigbee")`: one bin per clock on
a shared bus, each bin every m clocks, m >= 11). Per bin it is `ZigbeeRx` (same arithmetic, same decisions at the same
sample indices; `tests/test_fold.py` compares it against N `ZigbeeRx` and against `rx_model`), with the state in RAM
(`amaranth_dsp.fold`). Its symbol evaluator takes one of its 48 steps per visit, so every frame event is a constant
530 clocks (4.42 us at 120 MHz) later than a `ZigbeeRx`'s on the same bus (`fold.LATENCY`, per kind of output).

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in`, `stb_in`, `bin_in` | in | s16, s16, 1, bin | the bank's bus |
| `hold` | in | m | per bin: held = that bin's receiver in reset |
| `tag`, `sof`, `stb`, `length`, `rssi`, `data` | out | | SOF (with `length`, `rssi`) and bytes, one record per clock, for bin `tag` |
| `eof_tag`, `eof`, `crc_ok`, `ack_req`, `seq` | out | | frame ends, one clock after the last byte, on their own lane |
| `energy[b]`, `busy[b]`, `carrier[b]` | out | 8, 1, 1 per bin | registers, as `ZigbeeRx`'s |

Payload fields are valid with their strobe only (an integrator that needs `ZigbeeRx`'s held outputs keeps them per
slot). `amaranth_dsp.fold.TagDecoder` turns the two lanes back into per-slot strobes.

Formally proved (`formal/`, README there for engines and times), for every bin and any interleaving of bins that
brings a bin back no sooner than 11 clocks later: the frame machine (search window, preamble, SFD, PHR, bytes, FCS
verdict, ACK request and sequence number, aborts and resume, busy and carrier) follows `spec/Frame.md`'s `frame`
on the bin's visits; the symbol evaluator follows `evaluate`, one candidate per visit, and so decides what `decide`
decides; and on the netlist, every per-bin memory's read comes after the bin's previous write. The sync search
(the first hit, the window's peak and the target it sets) is covered by the bench only.

`early_carrier=True` takes the fold's latency off `carrier`'s rise, for carrier-sense CCA (an 8-symbol CCA would
otherwise see a preamble 4.42 us later than with `ZigbeeRx`). The search correlator matches symbol 0 at every sample
without that delay, and its counts at the three samples around the first preamble symbol end are the three offsets
the evaluator tries for symbol 0; when one passes the keep-lock threshold, `carrier` rises at once (0.4-0.6 us
before a `ZigbeeRx`'s, `fold.EARLY_CARRIER_LEAD`), and the symbol decision 48 visits later keeps it (zero confirmed)
or drops it with `busy` (abort). It does not check that symbol 0 beats the other 15 symbols, so on a noise
acquisition where another symbol would have won, `carrier` is up for those 48 visits. Every other output is unchanged.

#### `ZigbeeTx()`

| Port | Dir | Width | |
|---|---|---|---|
| `data`, `valid`, `ready`, `last` | in/in/out/in | 8, 1, 1, 1 | PHR + PSDU bytes, first byte starts the frame |
| `gen_crc` | in | 1 | sampled with the first byte: append the FCS (the PHR must still count it) |
| `i`, `q` | out | s16 | amplitude 2047 (12 bits) |
| `stb`, `busy` | out | 1 | `stb` every second clock while busy, nothing when idle |

Preamble and SFD are prepended. An underrun ends the frame cleanly but truncated.

#### `AckFilter()`, `FrameParse()`, `SrcMatch(n_short=8, n_ext=8)`, `MacTx(sym_clocks=1920)`

`AckFilter` watches a receiver's `sof`/`data`/`stb`/`eof`/`crc_ok` and raises `ack` in the clock of `eof` when the
frame passed its CRC, has AR set, is not an ACK, and its destination PAN (when present) is `pan` or 0xFFFF and its
destination address is `short` or `ext`; `enable` gates it. It lays out frame versions 0, 1 and 2 (Table 7-2 PAN ID
compression, sequence number suppression) and holds `seq` (0 when suppressed) and `ack_req` for the ACK builder.

`FrameParse` watches a receiver's `sof`/`data`/`stb` and holds `ftype` (3), `fp`, `ar`, `seq` (8), `src_mode`
(2), `src` (64) and `dreq` until the next frame. It handles frame versions 0, 1 and 2 (802.15.4-2015 Table 7-2
PAN ID compression), sequence number suppression and the auxiliary security header. `parse_header(psdu)` is
the Python reference.

`FrameParseBank(n, readers)` is the same parser for n slots whose events come as one tagged stream (`slot`, `sof`,
`stb`, `data`; at most one event per clock, as `ZigbeeRxBank`'s main lane delivers them): one walker, each slot's
state in LUT RAM, and combinational read ports `rd_slot[name]` -> `rd[name][field]` for the fields each reader
needs. Per slot and per clock it reads what a FrameParse per slot would hold; `clear[s]` stands for a ResetInserter
on slot s (`docs/MAC_NOTES.md`).

`SrcMatch` is written through `cmd` (32) / `cmd_stb` (operation in `cmd[31:24]`: `CMD_SRC_SHORT` 0x24,
`CMD_SRC_EXT` 0x25, `CMD_SRC_CLEAR` 0x26; other values are ignored, so the port can share a command bus) and
answers `req`/`mode`/`addr`/`dreq`/`pend_all` with `pending` two clocks later.

`MacTx` runs CSMA-CA (`max_backoffs`, `min_be`, `max_be`), CCA by energy (`cca_ed`, `cca_thresh` against
`energy`) and/or carrier sense (`cca_cs`, `rx_busy`), asks the top level to transmit with `tx_req`, waits
`ack_wait` symbols for a matching ACK (`rx_eof`, `rx_crc_ok`, `rx_ftype`, `rx_seq`, `rx_fp`) and reports
`res` (24 bits: status, seq, ACK frame pending, busy CCA count) on `res_stb`. Status values are `ST_ACKED`,
`ST_NO_ACK`, `ST_CAF` and `ST_SENT`.

Every MAC setting is a plain input port. The constants `CMD_PUSH3`, `CFG_*`, `MAC_CFG_DEFAULTS` and
`SRC_TX_RESULT` in `mac.py` record how the design these blocks came from packed them into its host command words;
the blocks do not use them. The top level that wires these together (receivers, automatic-ACK
timing, the TX buffer and TX state machine) is not part of this package; `docs/MAC_NOTES.md` has the full port
tables and describes what that top level has to do.

## Headline results

### Receiver structure

Non-coherent, no carrier-offset estimate, one multiplier:

1. `b[n] = sign Im(x[n]·conj(x[n−5]))`: the MSK frequency sign over one chip, amplitude-independent; ±200 kHz
   only rotates the 90° phase step by ±36°. One 16×16 multiplier is time-shared over 4 products per sample.
2. The last 160 bits (one symbol) are matched against each symbol's frequency pattern with every chip spread over
   all 5 of its sample phases (a 155-bit Hamming match). Summing the five phases instead of slicing one sample
   per chip is worth ~3 dB (symbol error rate 9 % vs 29 % at Ec/N0 = 0 dB, on the model) and needs no multiplier.
3. Search: symbol-0 match every sample; the first hit ≥ 106/155 opens a 4-sample window whose peak sets timing.
4. Sync: 16 symbols × 3 timing offsets matched serially through one pipelined popcount at every symbol end; the
   best offset moves the timing ±1 sample per symbol (tracks ±80 ppm over 127 bytes).
5. Preamble, SFD, PHR, PSDU, CRC-16 in line.

### Sensitivity

Model (bit-exact with the gateware), PER of 20-byte PSDUs, 300 frames per point. Ec/N0 = chip energy over complex
noise PSD, noise white at 10 MS/s before the channel filter.

| CFO / clock | 0 dB | 1 | 2 | 3 | 4 | 5 | 6 dB |
|---|---|---|---|---|---|---|---|
| 0 | 0.99 | 0.87 | 0.39 | 0.053 | 0.013 | 0 | 0 |
| ±100 kHz | 1.00 | 0.93 | 0.49 | 0.11 | 0.013 | 0 | 0 |
| ±200 kHz | 1.00 | 1.00 | 0.86 | 0.39 | 0.077 | 0 | 0 |
| ±200 kHz, ±80 ppm | 1.00 | 1.00 | 0.84 | 0.38 | 0.043 | 0.003 | 0 |

Under 1 % PER at about 5 dB Ec/N0 at the worst ±200 kHz (4 dB at zero offset). With a 10 dB noise figure that is
about −96 dBm at the antenna, against the standard's −85 dBm requirement. No false frames in 2 s (20 M samples)
of filtered noise on the model. These are simulation numbers; nothing has been measured against a reference
receiver or signal generator.

### Resources

| Block | Tool | LUT | FF | DSP |
|---|---|---|---|---|
| `ZigbeeRx` | Yosys 0.48 `synth_intel_alm -family cyclonev` | ~1,410 ALUT | 1,522 | 1 |
| `ZigbeeTx` | same | ~300 ALUT | 137 | 0 |
| `ZigbeeRxBank(12)` | Yosys 0.72 `synth_xilinx -family xc7 -flatten` (classic `abc`) | ~1,413 + 89 RAM32M | 2,404 | 4 (+ 2 RAMB18) |
| `ZigbeeRx`, for comparison | same | ~1,075 | 1,537 | 1 |
| `AckFilter` | Yosys 0.72 `synth_xilinx -family xc7` | ~102 | 26 | 0 |
| `FrameParse` | same | ~71 | 116 | 0 |
| `FrameParseBank(11)`, three readers | same, classic `abc` | ~381 + 28 RAM32M | 11 | 0 |
| `SrcMatch` | same | ~630 | 679 | 0 |
| `MacTx` | same | ~175 | 110 | 0 |

One `ZigbeeRxBank` stands in for 11 `ZigbeeRx` behind a 12-bin bank (~11.8k LUT, ~16.9k FF, 11 DSP). These are
Yosys estimates, not vendor reports; Yosys 0.72's default `abc9` mapping fails an internal assertion on
`ZigbeeRxBank`, hence classic `abc` for both rows. The receiver closed timing at 125 MHz in Quartus (Cyclone V) and,
11 at a time, at 120 MHz in Vivado on an xc7k325t, inside a complete design.

## Design notes

- [`docs/PHY_NOTES.md`](docs/PHY_NOTES.md): receiver and modulator: structure, port notes, sensitivity tables,
  test coverage, timing fixes, resources, limitations.
- [`docs/MAC_NOTES.md`](docs/MAC_NOTES.md): `AckFilter`, `FrameParse`, `SrcMatch`, `MacTx`: full port tables, CSMA-CA and CCA
  design, ACK wait, Frame Pending, timings, what the top level must provide, the Spinel/OpenThread mapping.
- `EnhAck`, `CslSchedule`: the module docstring of [`enhack.py`](src/amaranth_zigbee/enhack.py) is the reference: what
  each stage does, every port, and which parts are the standard's and which are fixed to what Thread uses (security
  level 5 with key id mode 1 only, three key slots, per-peer IE bytes shaped for link-metrics reporting).
- `TimedTx`, `EnergyDetect`: the module docstring of [`timedtx.py`](src/amaranth_zigbee/timedtx.py): arming rules, the
  CCA arithmetic as built, the transmitter handshake, results.

## Tests

```sh
python -m pytest -q                 # from this directory: 65 tests
python -m pytest -q -m "not slow"   # 58 tests, several minutes
```

The six `slow` tests (over 10 s each in Amaranth's simulator) run the receiver gateware against the model on
long streams: back-to-back frames, noise, forced false acquisitions, near-threshold frames, the TX-to-RX
loopback and the carrier-sense check. The tests need amaranth-dsp: installed, or the sibling `../amaranth-dsp/src`
in a source checkout (set in `pyproject.toml`). `test_enhack.py` holds `EnhAck` to `enhack_model` byte for byte (secured
and unsecured frames, short and extended sources, the PAN cases, per-peer IE bytes, the CSL phase for the grant
time), checks the MIC against the `cryptography` package's AES-CCM when that is installed, and walks every refusal
and session ending; it needs amaranth-crypto. `test_timedtx.py` checks the request on the exact sample, every result,
CCA by energy and by carrier, the ACK wait and the energy peaks.

The constants are checked against the standard: the symbol-to-chip table of IEEE Std 802.15.4 (O-QPSK PHY,
2450 MHz band), the CRC-16/KERMIT check value and the standard's worked FCS example.

## Status and limitations

- Checked in simulation, gateware against the numpy models event for event. Both ends of the simulation are
  this package's own code; the constants are what tie them to the standard.
- Has run on hardware inside a complete receiver design, on an AD9361-based board: the receiver decoded live Thread
  traffic, data frames from the modulator were acknowledged by commercial Thread devices, its automatic ACKs
  were decoded by the board's own receiver in over-the-air loopback, and the MAC blocks served as the radio of
  an OpenThread RCP that attached to a Thread network. Nothing has been measured against a reference receiver.
- No CFO estimation (200 kHz costs about 1 dB) and hard decisions only.
- One frame at a time per receiver: a stronger frame arriving mid-frame is lost.
- No IE parsing of received frames: 2015-version frames with IEs are never treated as Data Requests.
- `EnhAck` and `CslSchedule` are checked in simulation only, against `enhack_model` and an independent AES-CCM. They
  are part of a radio that runs on a board, but no 802.15.4-2015 peer has been acknowledged by them on the air, and
  the CSL IE has never been sent to a real CSL transmitter. `EnhAck` secures ACKs with security level 5 and key id
  mode 1 only and refuses other secured frames; it does not encrypt (an Enh-ACK here has no payload). ACKs under the
  third key slot (the next key) all use frame counter 0, so a second one repeats its nonce: rotate the key in first.
- `TimedTx` and `EnergyDetect` are checked in simulation here. `TimedTx`'s energy CCA sums fifteen readings and
  divides by 16 (see its docstring); it has no CSMA backoff (`MacTx` has) and leaves retries to the host.
- The CCA energy threshold is in digital log units and needs calibrating per receiver gain.
- Retries are left to the host.

## Licence

MIT; see [LICENSE](LICENSE).
