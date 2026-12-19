# amaranth-ble

Bluetooth Low Energy blocks for [Amaranth HDL](https://amaranth-lang.org/): the LE 1M PHY (a GFSK receiver and a
GFSK modulator, with the link layer's bit-level framing: preamble, access address, whitening, CRC-24) and the
data-channel selection algorithms. The receiver is bit-exact with a numpy model, so the model's long sensitivity
runs stand for the gateware. Neither block uses a multiplier.

| Module | Block | What it does |
|---|---|---|
| `amaranth_ble.rx` | `BleRx` | GFSK receiver: 4 MS/s complex in, dewhitened PDU bytes, CRC check, RSSI out |
| `amaranth_ble.tx` | `BleTx` | GFSK modulator: PDU bytes in, 60 MS/s complex out; CRC and whitening added; raw mode |
| `amaranth_ble.csa` | `Csa2` | Channel selection algorithm #2 as a small FSM; Python references `csa1`, `csa2` |
| `amaranth_ble.model` | | numpy golden models: framing, GFSK generator, channel emulation, bit-exact `rx_model` and `tx_model` |
| `amaranth_ble.simutil` | | simulator harnesses `run_rx`, `run_tx` |
| `amaranth_ble.synth_check` | | Verilog and a Yosys resource count: `python -m amaranth_ble.synth_check OUTDIR` |

Provenance: extracted from a private SDR station project, where 29 of these receivers ran at once behind a
channeliser on an AD9361-based Kintex-7 FPGA board, with one modulator. Status: tested in simulation, gateware
bit-exact against the numpy models; on that hardware the blocks received advertising and connection traffic from
commercial devices and carried a full link layer (details and limits under "Status and limitations"). Nothing has
been measured against reference test equipment. Version 0.1.0, not on PyPI. Depends on
[amaranth-dsp](../amaranth-dsp) for the log encoding of RSSI.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages
pip install -e amaranth-dsp -e "amaranth-ble[test]"
cd amaranth-ble && python -m pytest -q -m "not slow"     # 72 tests, under a minute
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

### `BleTx()`

| Port | Dir | Width | |
|---|---|---|---|
| `data`, `valid`, `ready`, `last` | in/in/out/in | 8, 1, 1, 1 | PDU bytes (header + payload); the first byte starts the packet |
| `access_address`, `channel_index`, `crc_init` | in | 32, 6, 24 | as for `BleRx`, sampled with the first byte |
| `raw`, `lead` | in | 1, 8 | sampled with the first byte; raw mode below |
| `i`, `q` | out | s16 | constant envelope, amplitude 2047 (12 bits) |
| `stb`, `busy` | out | 1 | `stb` every second clock while busy; `busy` from the first byte to the last sample |

`ready` is high while the one-byte buffer is empty; each byte must arrive within one byte time (8 µs) of the
previous, or the packet is closed early with the CRC of what was sent. No power ramp, and nothing before the
preamble or after the CRC; the caller owns inter-frame spacing (for T_IFS, start the next packet 150 µs after the
previous packet's end, less the radio's own latency). Raw mode: `lead` symbols (≥ 2) of unmodulated carrier, then
the bytes exactly as given, LSB first, with no preamble, address, whitening or CRC, for other 1 Mbit/s GFSK
framings.

### `Csa2()`

`start` with `counter` (16), `chan_id` (16) and `chm` (37) → `done` with `channel` (6) 17 clocks later when the
unmapped channel is used, at most 56 when it is remapped. Port table, algorithm and resources in
[`docs/CSA_NOTES.md`](docs/CSA_NOTES.md).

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
| `Csa2` | Yosys 0.72 `synth_xilinx -family xc7` | ~260 | 119 | 0 | 1 |

Yosys estimates, not vendor reports. 29 `BleRx` and one `BleTx` closed timing at 120 MHz in Vivado on an xc7k325t
inside a complete design.

## Design notes

- [`docs/PHY_NOTES.md`](docs/PHY_NOTES.md): receiver and modulator: structure and why, ports, what is checked
  against the specification and how, test coverage, performance, hardware record, limitations, resources.
- [`docs/CSA_NOTES.md`](docs/CSA_NOTES.md): channel selection references and `Csa2`.

## Tests

```sh
python -m pytest -q                 # from this directory: 74 tests, about 80 s
python -m pytest -q -m "not slow"   # 72 tests, about 40 s
```

The two `slow` tests run the receiver gateware on a 255-byte PDU and on noise. Every receiver test checks the
gateware's packets against `rx_model` exactly (bytes, CRC flag, RSSI, sync position); the modulator is checked
sample for sample against `tx_model`, and `tx_model` against a floating-point GFSK reference.

The constants are checked against the Bluetooth Core Specification (v5.x, Vol 6): the CRC and whitening shift
registers of Part B 3.1.1 and 3.2, transcribed position by position, for several CRCInit values and all 40
channel indices; preamble and access address order (Part B 2.1); channel selection #2 against the sample data of
Part C 3. The specification has no sample packets for the CRC or whitening, so those checks are structural; the
evidence that ties them to real devices is on-air (next section).

## Status and limitations

- Checked in simulation, gateware against the numpy models packet for packet. Both ends of a simulated link are this
  package's own code; the specification checks and the hardware record are what tie them to real devices.
- On hardware (the parent project's receiver design, one AD9361-based board, ordinary home radio environment):
  - advertising packets from commercial devices received continuously on channels 37 and 38, including a
    10-hour soak;
  - connection following: data-channel packets of live connections between commercial devices decoded with good
    CRCs, the receiver programmed with each connection's access address and CRCInit from its CONNECT_IND and the
    channel predicted with algorithm #1 or #2 (the Python references here), through channel-map and
    connection-parameter updates. This also confirmed the CRCInit bit order for asymmetric values;
  - transmit timing: a packet started a fixed delay after a received packet's end gave a 150 µs turnaround at
    the gateware's ports within ±117 ns in simulation, and the design's measured loopback put the radio's own
    round-trip latency at 1.45 µs;
  - active scanning: scan requests sent 150 µs after a peripheral's advertising packet were answered by it
    (92 % of requests on channel 38, 85 % on channel 37, with the shortfall in decoding the responses);
  - a full link layer: a BLE controller running on a soft CPU in the same design used `BleRx` and `BleTx` to
    advertise, scan, connect to an off-the-shelf peripheral, run GATT reads, writes and notifications, pair, bond
    and re-encrypt the link with the stored key (19 Dec 2026).

  The timing logic, the address matching for active scanning and the link-layer controller belong to the parent
  design, not to this package; `Csa2` was not part of any design that ran on hardware.
- Receive window in that deployment: one 60 MS/s window at 2429 MHz covers 2402-2458 MHz, i.e. advertising channels
  37 and 38 and data channels 0-26 but not advertising channel 39 or data channels 27-36. A central can keep its
  connections inside the window with its channel map; as a peripheral (or when following other devices'
  connections) it misses the events that land above 2458 MHz, about a quarter of them with all channels in use.
  This is a property of that radio setup, not of the blocks.
- LE 1M only: no LE 2M, no Coded PHY. One packet at a time per receiver; a packet that starts during a false sync
  is lost. No timing or DC tracking within a packet (fine for 50 ppm and PDUs up to 257 bytes).
- Noise triggers: with the default thresholds, receivers on empty channels sync on noise and interference several
  times a second each on real hardware (their CRCs fail). Thresholds were chosen from model runs, not tuned on
  captures.
- `rssi` is relative (a log code); calibrating to dBm needs the radio's gain and a reference.
- The modulator has no power ramp.

## Licence

MIT; see [LICENSE](LICENSE).
