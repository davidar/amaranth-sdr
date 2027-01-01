# amaranth-ble

Bluetooth Low Energy blocks for [Amaranth HDL](https://amaranth-lang.org/): the LE 1M PHY (a GFSK receiver and a
GFSK modulator, with the link layer's bit-level framing: preamble, access address, whitening, CRC-24) and the
data-channel selection algorithms. The receiver is bit-exact with a numpy model, so the model's long sensitivity
runs stand for the gateware. Neither block uses a multiplier.

| Module | Block | What it does |
|---|---|---|
| [`spec/Link.md`](spec/Link.md) | | The link layer as a specification to read and run (literate Cryptol): whitening, CRC-24, packet layout, the receiver after sync. `BleRx` is formally proved against it (`formal/`, `blerx_link`) |
| `amaranth_ble.rx` | `BleRx` | GFSK receiver: 4 MS/s complex in, dewhitened PDU bytes, CRC check, RSSI out |
| `amaranth_ble.guard` | `GuardedBleRx`, `guard_rx` | `BleRx` behind header sanity rules: a frame whose PDU type or length is impossible on its channel ends at that byte (with `aborted`), so false syncs in noise cost 8-16 µs instead of up to 2 ms |
| `amaranth_ble.header` | `header_cut`, tables | the same rules in plain Python (no Amaranth): what a guarded receiver does with a PDU |
| `amaranth_ble.fold` | `BleRxBank` | Every bin of an `amaranth_dsp` `ChannelBank("ble")` with one pipelined receiver: per bin the same events as a `GuardedBleRx` (or `BleRx`) in the same clocks, at about a tenth of the logic of 29 receivers |
| `amaranth_ble.tx` | `BleTx`, `BleFramer` | GFSK modulator: PDU bytes in, 60 MS/s complex out; CRC and whitening added. `BleFramer`: the framing alone, as a symbol stream for `amaranth_dsp.gfsk.GfskMod` |
| `amaranth_ble.timedtx` | `TimedTx` | When a frame goes out: at a given sample time, or a fixed time after the end of a received frame (T_IFS), with an address match for active scanning. Holds the PDU (two banks, so the next one can be written while one waits) and reports what happened to each |
| `amaranth_ble.csa` | `Csa2` | Channel selection algorithm #2 as a small FSM; Python references `csa1`, `csa2` |
| `amaranth_ble.follow` | (Python only) | Following a connection from its CONNECT_IND: the PDU parsers, `ConnectionFollower` (which event is on which channel when, re-anchored on what is heard, through connection and channel map updates), `plan_receivers` for a bank with a receiver per RF channel |
| `amaranth_ble.ccm` | `AesCcm` | Link-layer encryption for a soft CPU: AES-128 (three own cores, from `amaranth_crypto.aes`) + a CCM engine that encrypts or decrypts a whole data PDU in place with its MIC; Python references `aes128_encrypt`, `ccm_ref` |
| `amaranth_ble.model` | | numpy golden models: framing, GFSK generator, channel emulation, bit-exact `rx_model` and `tx_model` |
| `amaranth_ble.simutil` | | simulator harnesses `run_rx`, `run_tx`, `run_tx_frames` |
| `amaranth_ble.synth_check` | | Verilog and a Yosys resource count: `python -m amaranth_ble.synth_check OUTDIR` |

Provenance: extracted from a private SDR station project, where 29 of these receivers ran at once behind a
channeliser on an AD9361-based Kintex-7 FPGA board, with one modulator. Status: tested in simulation, gateware
bit-exact against the numpy models; on that hardware the blocks received advertising and connection traffic from
commercial devices and carried a full link layer (details and limits under "Status and limitations"). Nothing has
been measured against reference test equipment. Version 0.1.0, not on PyPI. Depends on
[amaranth-dsp](../amaranth-dsp) for the log encoding of RSSI and for the modulator's symbol engine (`GfskMod`),
and on [amaranth-crypto](../amaranth-crypto) for `AesCcm`'s AES-128 cores (`amaranth_crypto.aes`).

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages
pip install -e amaranth-dsp -e amaranth-crypto -e "amaranth-ble[test]"
cd amaranth-ble && python -m pytest -q -m "not slow"     # 109 tests, several minutes
```

```python
import numpy as np
from amaranth_ble import model, simutil

rng = np.random.default_rng(1)
pdu = bytes([0x02, 0x09]) + bytes([0xC0, 0xFF, 0xEE, 0x00, 0x00, 0xC0]) + bytes([0x02, 0x01, 0x06])  # ADV_NONCONN_IND
bits = model.frame_bits(pdu, channel_index=37)          # preamble, AA, whitened PDU + CRC-24
i, q = model.channel(model.gfsk(bits, 60), rng, ebn0_db=20, cfo_hz=50e3, level_dbfs=-12)  # to 4 MS/s, as a Ddc delivers
pkts = simutil.run_rx(i, q, channel_index=37)           # BleRx gateware in Amaranth's simulator (~2 s)
ref = model.rx_model(i, q, channel_index=37)            # the numpy model, packet for packet
assert [(p["data"], p["crc_ok"], p["rssi"]) for p in pkts] == [(p["data"], p["crc_ok"], p["rssi"]) for p in ref]
print(pkts[0]["data"] == pdu, pkts[0]["crc_ok"])        # True True
```

```python
from amaranth_ble.csa import csa2, csa2_chan_id, used_channels
cid = csa2_chan_id(0x8E89BED6)                          # 0x305F
print([csa2(k, cid, used_channels((1 << 37) - 1)) for k in range(4)])   # [25, 20, 6, 21], the spec's sample data
```

Requires Python 3.11 or newer, Amaranth 0.5, numpy and scipy. Tested locally with Python 3.14 and Amaranth 0.5.10.

## Interface contract

### Clock and sample rate

- One clock domain at 120 MHz.
- `BleRx` takes 4 MS/s complex samples (4 per symbol, built in: `model.SPS_RX`) and needs **at least 27 clocks
  between input strobes**; behind an `amaranth_dsp` `Ddc` or 30-bin channeliser at 120 MHz it gets one every 30.
  The receiver is iterative (a CORDIC with two clocks per iteration and a serial correlator), so this margin is
  functional, not a timing constraint: a faster sample rate or slower clock breaks it without any timing report
  showing it.
- `BleTx` produces 60 MS/s (60 samples per symbol, `model.SPS_TX`), one sample every second clock while busy,
  self-timed from the first byte. It is not locked to an external sample strobe.
- The channel is in the samples: the receiver expects its channel at 0 Hz, and the modulator's output is at 0 Hz.

### `BleRx(hmax=4, cp_min=1600, caa_min=9000)`

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in` | in | s16 | 4 MS/s channel samples; amplitude-independent from about −30 to −3 dBFS |
| `stb_in` | in | 1 | one per sample, at least 27 clocks apart |
| `access_address` | in | 32 | reset 0x8E89BED6 (advertising); read continuously by the correlator |
| `channel_index` | in | 6 | reset 37; whitening seed, sampled at sync |
| `crc_init` | in | 24 | reset 0x555555; sampled at sync |
| `data`, `stb` | out | 8, 1 | PDU bytes, header included, CRC not |
| `sof` | out | 1 | one clock at sync; `rssi` valid from here, held |
| `eof` | out | 1 | one clock after the last CRC bit; `crc_ok` valid with it, held |
| `crc_ok` | out | 1 | |
| `rssi` | out | 16 | log code (`amaranth_dsp.logenc`) of the magnitude over the access address; relative, not dBm |

The configuration inputs are registered inside (one clock of delay) and meant to be changed between packets, for
example to follow a connection: program its access address, CRCInit and channel index, and the next packet on that
channel is decoded with them. The thresholds trade sensitivity for noise triggers (see the limitations).

### `GuardedBleRx(aux_only=True, aux_ext=None)`

`BleRx`'s ports plus:

| Port | Dir | Width | |
|---|---|---|---|
| `adv` | in | 1 | reset 1: an advertising channel (37-39): length checked against the PDU type's legal range |
| `max_len` | in | 8 | reset 251: data channels: longest legal PDU payload (255 = no check) |
| `aborted` | out | 1 | with `eof`: the frame was cut by a rule (`crc_ok` is 0) |
| `aborted_type` | out | 1 | with `eof`: cut by the type rule or the extended-header rule |

With `aux_only`, a data channel (`adv` low) whose access address was the advertising one at sync accepts only
the secondary advertising channel's PDU types (3, 5, 7, 8) and cuts anything else at the first header byte. With
`aux_ext` (`None` = follow `aux_only`, so on by default), the same channels also check the extended header of types
7 and 8 the way a receiving link layer does before parsing it: a length of 0, an Extended Header Length beyond the
payload, or flags naming more fields than that length cut the frame after the octet that shows it (octet 1, 2 or
3), reported as a type abort. `aux_ext=False` builds the receiver of the earlier versions. The
rules and their sources (Core Specification Vol 6 Part B 2.3) are in `guard.py`'s docstring. An abort is an
ordinary end of frame with a bad CRC, so a consumer that ignores `aborted` still sees every frame end.

`guard_rx(m, rx, io, adv=..., on_adv_aa=None, aux_only=False, aux_ext=False)` elaborates the same rules around a
`BleRx` inside a component of your own whose ports carry `BleRx`'s names plus `max_len`, `aborted` (and
`aborted_type`): `adv` is a 1-bit value or `True` / `False` (only that channel kind's rule is built), and
`on_adv_aa` is whatever tells you the channel is on the advertising access address (e.g. a slot table's flag instead
of a 32-bit compare per receiver). `GuardedBleRx` is built from it. The tables, the Python references and
`header_cut(pdu, adv, ...)` (what a guarded receiver does with a PDU) are in `amaranth_ble.header`, which does not
import Amaranth, for host-side models.

### `BleRxBank(m=30, hmax=4, cp_min=1600, caa_min=9000, guard=True, aux_only=True, aux_ext=None)`

Folded receiver for a channel bank's bus (`docs/FOLD_NOTES.md`): one datapath, one (bin, sample) per clock, the
per-bin state of a `BleRx` in RAM (`amaranth_dsp.fold`). Per bin it produces exactly the events of a
`GuardedBleRx` (`guard=False`: a `BleRx`) on that bin's strobe, in the same clocks. `aux_ext` as in
`GuardedBleRx` (it adds the 6-bit Extended Header Length to the per-bin link state: `link_layout`).

| Port | Dir | Width | |
|---|---|---|---|
| `i_in`, `q_in`, `stb_in`, `bin_in` | in | s16, s16, 1, bin | the bank's bus (`ChannelBank` `i`, `q`, `stb`, `bin`) |
| `hold` | in | m | one bit per bin: held = in reset |
| `aa_bin` / `aa` | out / in | bin / 32 | lookup: the access address of bin `aa_bin`, sampled in the same clock |
| `cfg_bin` / `crc_init`, `channel_index`, `adv` | out / in | bin / 24, 6, 1 | lookup: the bin's CRC init, channel index (whitening) and channel kind, same clock |
| `max_len` | in | 8 | data channels' longest PDU (guard) |
| `sof_tag`, `sof`, `rssi` | out | bin, 1, 16 | sync lane |
| `tag`, `valid`, `stb`, `eof`, `data`, `crc_ok` | out | bin, 1, 1, 1, 8, 1 | byte lane |
| `abort_tag`, `aborted`, `aborted_type` | out | bin, 1, 1 | abort lane: a guard abort's end of frame (`crc_ok` 0) |

Every lane carries at most one event per clock; different lanes can report different bins in the same clock.
`amaranth_dsp.fold.TagDecoder` turns the lanes back into per-slot strobes. Bytes and ends leave 28 clocks after the
deciding sample was on the bus, which is where a `BleRx` on a 30-bin bank raises them.

### `BleTx()`

| Port | Dir | Width | |
|---|---|---|---|
| `data`, `valid`, `ready`, `last` | in/in/out/in | 8, 1, 1, 1 | PDU bytes (header + payload); the first byte starts the packet |
| `access_address`, `channel_index`, `crc_init` | in | 32, 6, 24 | as for `BleRx`; channel index and CRC init sampled as the packet starts, the access address read as its bits go out (hold it for the packet) |
| `i`, `q` | out | s16 | constant envelope, amplitude 2047 (12 bits) |
| `stb`, `busy` | out | 1 | `stb` every second clock while busy; `busy` from the first byte to the last sample |

`ready` is high while the one-byte buffer is empty; each byte must arrive within one byte time (8 µs) of the
previous, or the packet is closed early with the CRC of what was sent. No power ramp, and nothing before the
preamble or after the CRC; the caller owns inter-frame spacing (for T_IFS, start the next packet 150 µs after the
previous packet's end, less the radio's own latency).

`BleTx` is a `BleFramer` in front of an `amaranth_dsp.gfsk.GfskMod` at its defaults. `BleFramer` alone is the BLE
framing (preamble, access address, whitening, CRC-24) as a symbol stream with `GfskMod`'s handshake: `sym_bit`,
`sym_last` out, `sym_take` in, and `pending` / `begin` / `done` to start and end each packet. Use it to put BLE
packets and other framings through one modulator, with whatever symbol rate and deviation options the `GfskMod` has.

### `TimedTx(n_rx, match_rx=None, meta_bits=8, time_bits=24)`

The timing half of a link layer's transmit side, with plain ports: it decides the clock in which a frame starts and
holds its bytes. It is the shape a radio peripheral gives link-layer software (a timer compare that starts the
transmitter, and a receive-end-to-transmit shortcut after T_IFS). The modulator (`BleTx`), whatever owns the
transmit chain, and the host interface are outside it.

| Port | Dir | Width | |
|---|---|---|---|
| `now`, `now_stb` | in | `time_bits`, 1 | the sample counter and the clocks in which it is valid |
| `push_data`, `push_stb` | in | 8, 1 | a PDU byte into the fill bank |
| `meta` | in | `meta_bits` | carried with the frame untouched (a channel, a power setting): sampled at the arm |
| `arm_at`, `t` | in | 1, `time_bits` | transmit at `t`; accepted when `t - now` is in [2, 2^(time_bits-1)) |
| `arm_after`, `d`, `sel`, `need_crc` | in | 1, 16, `n_rx`, 1 | transmit `d` samples (at least 2) after the end of the next frame from a receiver in `sel`; `need_crc`: a good CRC only |
| `cancel` | in | 1 | drop an armed frame that has not triggered |
| `match_en`, `match_addr`, `match_types`, `match_rearm` | in | 1, 48, 16, 1 | `arm_after` fires only on a frame of a PDU type in the mask whose bytes 2..7 are the address; `match_rearm`: wait again after each use |
| `rx_sof`, `rx_stb`, `rx_data`, `rx_eof`, `rx_crc_ok` | in | `n_rx` each, `rx_data` 8 per receiver | the receivers' events (`BleRx`'s) |
| `req`, `grant`, `inhibited` | out, in, in | 1 | `req` for one clock at the trigger; `grant` in that clock starts the frame, else it is dropped (INHIBITED or BUSY) |
| `preempted`, `done` | in | 1 | from the transmitter: the frame was cut off / has finished |
| `armed`, `f_meta`, `count` | out | 1, `meta_bits`, 9 | the armed frame: its `meta` and byte count |
| `rd_pos`, `rd_hold`, `rd_data` | in, in, out | 9, 1, 8 | read the armed frame: `rd_data` one clock after `rd_pos` |
| `r_valid`, `r_ready`, `r_t`, `r_status`, `r_seq`, `r_meta` | out/in | | result stream, four deep: SENT, BUSY, INHIBITED, LATE, PREEMPTED, CANCELLED, ARMED, DONE |

An arm while a frame is armed or on the air is refused (ARMED) and leaves that frame alone. Every arm, refused or
not, empties the fill bank. The trigger is the clock where `now_stb` comes with `now` equal to the armed time; the
delay from there to the antenna is the modulator's and the radio's, and is for the user to measure and subtract.

### `Csa2()`

`start` with `counter` (16), `chan_id` (16) and `chm` (37) → `done` with `channel` (6) 17 clocks later when the
unmapped channel is used, at most 56 when it is remapped. Port table, algorithm and resources in
[`docs/CSA_NOTES.md`](docs/CSA_NOTES.md).

### `AesCcm(core="lut32")`

A memory-mapped peripheral for the CPU that runs the link layer, in the shape of Nordic's nRF52 CCM peripheral: the
CPU writes the session key, packet counter, direction bit and IV to registers and the PDU (header, length, payload)
into a 512-byte buffer inside the block, starts it, and polls (or takes `irq`). Encrypt appends the 4-octet MIC and
adds 4 to the length octet; decrypt checks the MIC (MIC_OK / MIC_FAIL) and subtracts 4. The CCM profile is the
Core specification's (Vol 6 Part E: M = 4, L = 2, the 13-octet nonce from packetCounter, directionBit and IV, the
header octet masked by HMASK, default 0xE3, as the AAD). The 16 ECB registers alone are a plain AES-128 encryption
block for SMP and HCI_LE_Encrypt. Bus: 10-bit word address, 32-bit data, `we` / `re` one clock each, `rdata` the
clock after `re`; the full register map is in the module docstring and in [`docs/CCM_NOTES.md`](docs/CCM_NOTES.md).

| `core=` | AES | clocks per block | whole peripheral, Yosys xc7 | 251-octet PDU, encrypt / decrypt |
|---|---|---|---|---|
| `"lut32"` (default) | 4 S-boxes in LUTs, one column per clock | 51 | ~1,830 LUT, 1,315 FF, 1 RAMB18 | 1,855 / 1,849 clocks (15.5 µs at 120 MHz) |
| `"lut128"` | 20 S-boxes in LUTs, one round per clock | 11 | ~2,460 LUT, 1,184 FF, 1 RAMB18 | 455 / 449 clocks |
| `"tbox128"` | T-tables in 8 RAMB36, one round per clock | 11 | ~2,100 LUT, 1,184 FF, 1 RAMB18 + 8 RAMB36 | 455 / 449 clocks |

The cores live in amaranth-crypto (`amaranth_crypto.aes`: `AesCoreLut32`, `AesCoreLut128`, `AesCoreTbox128`).
All three compute the key schedule on the fly, so the key register is the only key state. Any of them leaves
most of the 150 µs inter-frame space for the CPU when both directions carry a 251-octet PDU.

## Headline results

### Receiver structure

1. Iterative vectoring CORDIC (12 iterations): phase and magnitude, no multipliers, no AGC needed.
2. Symbol-integrated discriminator: the phase advance over one symbol; carrier offset appears as DC.
3. Sync: a serial correlator over the 40 symbols of preamble + access address at every sample. The DC is the mean
   of the eight preamble symbols (balanced, so exact without knowing the amplitude: that is how carrier offset is
   handled); the access address is sliced against it (hard errors) and correlated soft. The best of three
   candidates picks one of four sample phases.
4. Bits: one sample in four sliced against that DC, dewhitened, CRC-24 checked, all bit-serial.

### Sensitivity

Model (bit-exact with the gateware), PDUs of 2-39 bytes, carrier offset uniform in ±150 kHz, level uniform in −30
to −3 dBFS, 100 packets per point. Eb/N0 defined at 60 MS/s before any filtering.

| Eb/N0 | 10 dB | 12 dB | 14 dB | 16 dB |
|---|---|---|---|---|
| packets decoded | 18 % | 55 % | 90 % | 99 % |

About 13 dB for 70 % of packets (the 30.8 % PER sensitivity point for 37-byte payloads) and 16 dB for 99 %: an
ordinary limiter-discriminator result. Full performance to ±150 kHz carrier offset; decodes to ±200 kHz at high
SNR; fails at ±250 kHz. No CRC passes and no syncs in 0.1 s of filtered noise on the model.

### Resources

| Block | Tool | LUT | FF | RAM | DSP |
|---|---|---|---|---|---|
| `BleRx` | Yosys 0.48 `synth_intel_alm -family cyclonev` | 537 ALUT + 549 carry | 784 | 2 M10K | 0 |
| `BleTx` | same | 140 ALUT + 42 carry | 119 | 5 M10K | 0 |
| `GuardedBleRx` | Yosys 0.72 `synth_xilinx -family xc7` | ~890 | 808 | 2 RAMB18 | 0 |
| `BleRxBank` (30 bins, guard) | same | ~2,490 + 38 RAM32M | 3,910 | 7 RAMB36 | 1 |
| `Csa2` | Yosys 0.72 `synth_xilinx -family xc7` | ~260 | 119 | 0 | 1 |

Yosys estimates, not vendor reports. One `BleRxBank` replaces 29 `GuardedBleRx` (about 25,900 LUT, 23,400 FF and 58
RAMB18 by the same count). 29 `BleRx` and one `BleTx` closed timing at 120 MHz in Vivado on an xc7k325t
inside a complete design.

## Design notes

- [`docs/PHY_NOTES.md`](docs/PHY_NOTES.md): receiver and modulator: structure and why, ports, what is checked
  against the specification and how, test coverage, performance, hardware record, limitations, resources.
- [`docs/CSA_NOTES.md`](docs/CSA_NOTES.md): channel selection references and `Csa2`.
- [`docs/FOLD_NOTES.md`](docs/FOLD_NOTES.md): `BleRxBank`: why fold, the pipeline, the exact rewriting of the
  correlator, timing alignment, how it is verified, cost.
- [`docs/CCM_NOTES.md`](docs/CCM_NOTES.md): `AesCcm`: register map, engine sequence and clock counts, the three AES
  cores and their cost, tests.

## Tests

```sh
python -m pytest -q                 # from this directory: 120 tests, about 16 minutes
python -m pytest -q -m "not slow"   # 117 tests (the fold bench is most of the time either way)
```

The `slow` tests run the receiver gateware on a 255-byte PDU and on noise, and the folded receiver against 29
receivers on random traffic in every bin. `test_fold.py` runs one `BleRx` or `GuardedBleRx` per bin and one
`BleRxBank` on the same bank bus (`amaranth_dsp.foldsim`) and compares every sync, byte and end, clock for clock. Every receiver test checks the
gateware's packets against `rx_model` exactly (bytes, CRC flag, RSSI, sync position); the modulator is checked
sample for sample against `tx_model`, and `tx_model` against a floating-point GFSK reference. `test_tx_golden.py`
holds `BleTx` to clock-by-clock traces (ready, busy, every sample) of the version before its symbol engine moved to
`amaranth_dsp.gfsk` and the framing became `BleFramer`. `test_timedtx.py` drives `TimedTx` alone: the trigger clock, the arming
window, the bank switch, T_IFS after a received frame, the match with re-arm, and every result status.

The constants are checked against the Bluetooth Core Specification (v5.4, Vol 6): the CRC and whitening shift
registers of Part B 3.1.1 and 3.2, transcribed position by position, for several CRCInit values and all 40
channel indices; preamble and access address order (Part B 2.1); channel selection #2 against the sample data of
Part C 3. The specification has no sample packets for the CRC or whitening, so those checks are structural; the
evidence that ties them to real devices is on-air (next section). [`spec/Link.md`](spec/Link.md) states the same
rules as a document; the model's framing is tested against it and `BleRx` is formally proved against it.

## Status and limitations

- Checked in simulation, gateware against the numpy models packet for packet. Both ends of a simulated link are this
  package's own code; the specification checks and the hardware record below tie them to real devices.
- On hardware (the parent project's receiver design, one AD9361-based board, ordinary home radio environment):
  - advertising packets from commercial devices received continuously on channels 37 and 38, including a 10-hour soak;
  - connection following: data-channel packets of live connections decoded with good CRCs, the receiver programmed
    from each CONNECT_IND and the channel predicted with algorithm #1 or #2 (the Python references here), through
    channel-map and connection-parameter updates;
  - timed transmit: 150 µs turnaround for active scanning, answered by a peripheral 85-92 % of the time;
  - a full link layer: a BLE controller on a soft CPU in the same design used `BleRx` and `BleTx` to advertise, scan,
    connect, run GATT, pair, bond and re-encrypt with the stored key (December 2026).

  The timing logic, the address matching and the controller belong to the parent design, not to this package.
- LE 1M only. One packet at a time per receiver; no timing or DC tracking within a packet (fine for 50 ppm and PDUs
  up to 257 bytes).
- Receivers on empty channels sync on noise a few times a second each (those frames fail CRC); the thresholds came
  from model runs rather than captures.
- `rssi` is a relative log code; dBm needs the radio's gain and a reference. The modulator has no power ramp.
- `Csa2` has so far run only in simulation.
- `AesCcm` has so far run only in simulation (the Core specification's encryption sample data, random PDUs against
  `ccm_ref`, which is itself checked against the `cryptography` package's AES-CCM when that is installed, and the
  emitted Verilog in Icarus) and in a Verilator model of a soft CPU driving it; it has not been on hardware or
  through a vendor timing report.

## Licence

MIT; see [LICENSE](LICENSE).
