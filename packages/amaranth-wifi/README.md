# amaranth-wifi

IEEE 802.11 PHY blocks for [Amaranth HDL](https://amaranth-lang.org/), with the numpy models they are tested
against: a streaming OFDM receiver that also reports channel-state information (CSI), the DSSS path for an access
point, an OFDM modulator for all eight legacy rates, and a block that ties them to a small real-time MAC (SIFS
acknowledgements, CSMA/CA, beacon timestamps). Every gateware block is bit-exact with a fixed-point numpy model,
and those models are measured against floating-point references, so the long sensitivity runs on the models stand
for the gateware. Implemented from IEEE Std 802.11-2024 (clauses 15-17 for the PHYs, 9 and 10 for frames and MAC
timing); the transmitter is checked against the standard's Annex I.1 example frame.

| Module | Block | What it does |
|---|---|---|
| `amaranth_wifi.aprx` | `WifiApRx` | streaming OFDM receiver, all eight legacy rates, address table, end-of-frame strobe for a SIFS ACK, CCA; with `csi=True` one channel-state record per frame (timing, CFO, SNR, L-SIG, 52 channel values, first PSDU bytes of FCS-checked frames) |
| `amaranth_wifi.wifirx` | `WifiCsi` | deprecated (removed in 0.2.0): the separate OFDM CSI receiver whose records `WifiApRx(csi=True)` now sends |
| `amaranth_wifi.dsssrx`, `dssstx` | `DsssRx`, `DsssTx` | DSSS 1 and 2 Mbit/s receive (header, PSDU, FCS, ACK request; CCK 5.5 and 11 Mbit/s with `cck=True`, capture of a stronger overlapping frame with `capture=True`) and transmit (frames and 1 Mbit/s ACKs) |
| `amaranth_wifi.wifitx` | `WifiTx` | OFDM modulator, 6-54 Mbit/s, x3 interpolation to 60 MS/s, fast ACK path, beacon TSF insertion |
| `amaranth_wifi.ap` | `WifiAp`, `ApMac` | the receivers and transmitters above with an access point's real-time MAC; host-side command helpers and a word decoder |
| `amaranth_wifi.model` | | float OFDM receive front end (`Receiver`, `channelise`) |
| `amaranth_wifi.fixed`, `aprx_fixed`, `dsss_fixed` | | bit-exact fixed-point models of the gateware |
| `amaranth_wifi.txmodel`, `ofdmdemod` | | transmitter model and frame builders (beacon, probe response, authentication, association response, ACK, data); all-rate demodulator |
| `amaranth_wifi.dsss` | | blind DSSS beacon reader for recordings |
| `amaranth_wifi.vcsi`, `vaprx` | | Verilator harnesses for the two OFDM receivers (need Verilator and Yosys) |
| `amaranth_wifi.air`, `airmac`, `apcsicmp`, ... | | command-line tools for 60 MS/s air recordings (frame census, SIFS timing, model vs gateware, the AP receiver's CSI against the CSI receiver's) |

Provenance: extracted from a private SDR station project built around an AD9361-based Kintex-7 FPGA board, where
the blocks ran inside a larger design beside Thread and Bluetooth LE receivers, at 120 MHz on a 60 MS/s window.
Status: tested in simulation, gateware bit-exact against the models; on that hardware the blocks received and
acknowledged real Wi-Fi traffic and carried an access point and a client (details and limits under "Status and
limitations"). Nothing has been measured against reference test equipment. Version 0.1.0, not on PyPI. Depends on
[amaranth-dsp](../amaranth-dsp) (NCO mixer, decimator, CORDIC, FFT, Viterbi).

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages
pip install -e amaranth-dsp -e "amaranth-wifi[test]"
cd amaranth-wifi && python -m pytest -q -m "not slow and not air"     # 268 tests, ~11 min; 10 of them build Verilator models (skipped without Verilator)
```

```python
import numpy as np
from amaranth_wifi import txmodel as t, fixed as fx

psdu = t.with_fcs(t.data_frame("02:00:00:00:00:01", "02:00:00:00:00:02", "02:00:00:00:00:01", seq=1, payload=b"hello"))
x = t.to_60msps(t.ofdm_frame(psdu, 6))                        # 6 Mbit/s OFDM at 20 MS/s, interpolated to 60 MS/s
n = np.arange(len(x) + 200_000)
y = np.zeros(len(n), complex); y[180_000:180_000 + len(x)] = x  # 3 ms of noise first: the detector learns its floor
y = y * np.exp(2j * np.pi * -17e6 / 60e6 * n)                 # the Wi-Fi channel 17 MHz below the LO
rng = np.random.default_rng(1)
y = 300 * y / np.sqrt(np.mean(np.abs(x) ** 2)) + 4 * (rng.standard_normal(len(n)) + 1j * rng.standard_normal(len(n)))
i, q = np.round(y.real).astype(int), np.round(y.imag).astype(int)   # 12-bit ADC samples
from amaranth_wifi import aprx_fixed as ax
frames, _ = ax.receiver(i, q, ax.Cfg(inc=fx.inc_for(-17e6), block=256, nblk=8, gate_snr=24, gate_cfo=49))
r = ax.csi_select(frames)[0]                                   # the bit-exact model of WifiApRx(csi=True)
print(r.rate, r.fcs_ok, r.snr_q / 4, r.H.shape)                # 6 True 31.75 (52, 2)
```

`WifiApRx(block=256, nblk=8, csi=True)` run on the same samples (Verilator harness `amaranth_wifi.vaprx`, built
with `--csi`) sends exactly `ax.csi_words(frames)` on its report port, and its frame words on the other.

Requires Python 3.11 or newer, Amaranth 0.5, numpy and scipy. Tested locally with Python 3.14 and Amaranth 0.5.10.
The Verilator tests need Verilator (5.0x) and Yosys on PATH; `_vtools.py` lists the environment variables.

## Interface contract

All blocks run in one clock domain (120 MHz as used; WifiTx also runs at 60 MHz) on a 60 MS/s input strobe
`stb_in` at most every second clock, with a 24-bit sample counter `now` as the time base for every timestamp. Input
samples are signed 12-bit (an AD9361's ADC); the Wi-Fi channel is selected by an internal NCO, so the 60 MS/s window
can carry other signals. The receivers decimate to 20 MS/s internally (a 67-tap third-band FIR).

### Commands and words

Configuration arrives as 32-bit command words with a strobe: `[31:24] opcode, [23:20] field, [19:0] value`. Output
leaves as 32-bit words on a valid/ready interface: `[31:26] source, [25:24] kind (0 start, 1 data, 2 end, 3 status),
[23:0] payload`. Opcode and source are constructor parameters, so several blocks can share one command bus and one
word stream:

| Block | Parameters (defaults) | Fields, word layout |
|---|---|---|
| `WifiApRx(block, nblk, debug, ap_ports, opcode=0x41, source=52)` | NCO, detector, address table, candidate gate | [docs/APRX_NOTES.md](docs/APRX_NOTES.md) "Commands", "Words" |
| `WifiApRx(..., csi=True, csi_opcode=0x40, csi_source=53, csi_en_reset=1)` | the reports: enable/label, SNR / CFO record gate, rate limiter (the CSI receiver's fields) | [docs/APRX_NOTES.md](docs/APRX_NOTES.md) "Channel-state reports"; record format [docs/WIFI_NOTES.md](docs/WIFI_NOTES.md) "CSI record as packet words", "Record gate" |
| `WifiApRx(..., rotator="cordic", max_rate=54)` | build options: a table-and-multiplier rotator (fewer LUTs, more DSP48, same sensitivity) and a cap on the rates decoded (smaller Viterbi and demapper) | [docs/APRX_NOTES.md](docs/APRX_NOTES.md) "Build options" |
| `WifiAp(..., rx_opcode, rx_source, opcodes=(0x45, 0x46, 0x47), source=50, csi, csi_opcode, csi_source, rx_rotator, rx_max_rate)` | channel, addresses, timing, control; TX data and header; the receiver's reports | `ap.py` docstring |
| `WifiCsi(block, nblk, debug, en_reset, opcode=0x40, source=53)` (deprecated) | NCO increment, detector gate, enable/label, SNR / CFO record gate, rate limiter | [docs/WIFI_NOTES.md](docs/WIFI_NOTES.md) |

`WifiTx`, `DsssRx` and `DsssTx` have plain ports (byte streams, arm/start, event pulses) and no command decoder.

### Timing that matters

- `WifiCsi` and `WifiApRx` buffer samples and process frames iteratively; a record or end strobe follows the end of
  the frame by a few microseconds (`WifiApRx`: 4.4 to 9.9 µs after the last OFDM sample, which leaves about 6 µs of
  the 16 µs SIFS + signal extension for the ACK transmit path). A `csi=True` report starts at the end strobe and
  takes about 75 clocks more; it never delays the strobe.
- `WifiAp` schedules OFDM ACKs and DSSS ACKs sample-exactly from the receivers' end stamps; the delays `d_ofdm` and
  `d_dsss` are set for 16.15 µs and 10 µs at the antenna with 1.45 µs of radio latency outside the FPGA. Another
  radio needs its own constants.
- The word output must be drained promptly: the output FIFOs hold 128 to 512 words.

## Host side: a stock Linux MAC on these blocks

`host/wifihost` (standard library only, no Amaranth; tooling run from a checkout, not installed with the package) puts hostapd or wpa_supplicant on the gateware MAC through
the kernel's simulated-radio driver: the driver hands every frame to a userspace "medium", and the relay is that
medium. The gateware keeps what must happen within microseconds (ACKs, the ACK wait, CSMA, beacon timestamps);
mac80211 does the rest (authentication, association, WPA2, rate control, power save).

| Module | What |
|---|---|
| `hwsim` | mac80211_hwsim's generic netlink family from userspace: create a radio, become its medium, frames both ways, TX status |
| `relay` | `HwsimRelay`: kernel frames to the radio and back, one TX status per frame, host resends down the kernel's rate chain, beacons from the kernel's template at the radio's TBTT, power-save hold, an airtime cap per receiver; roles ap, sta, repeater |
| `txq` | `TxQueue` (the radio's two-frame window, tags, lost results), `BeaconScheduler`, `TsfClock`, `airtime_us` |
| `radio` | the radio interface the above need (`wifi_tx`, `TxResult`, `RxFrame`, TSF snapshot) and `SoftRadio`, a radio in software |
| `mac` | 802.11 header parsing, beacon / probe frames, elements, a pcap writer |
| `session` | reads a relay pcap: joins, doze periods, frames re-handed by mac80211, TCP duplicates, uplink retries |
| `station` | wpa_supplicant configuration for the client role (one channel, HT off) |
| `tcp_splice` | ends clients' TCP connections inside a rootless AP container (its user-mode network otherwise resends whole windows over the lossy leg) |
| `softap` | an access point on `SoftRadio` as a long-running relay, optionally with a wpa_supplicant client in its own network namespace: the example relay for the container below |
| `e2e` | end to end on `SoftRadio`: hostapd, a wpa_supplicant client in its own network namespace, association, WPA2, ping, optional loss |

```
sudo modprobe mac80211_hwsim radios=0 support_p2p_device=0      # once per boot
sh host/hwsim-e2e.sh all                                         # rootless podman; open, WPA2, WPA2 with 20 % loss
```

`host/ap-run.sh` is the whole access point around the relay as one rootless container: hostapd (802.11g, OFDM
rates, WPA2-PSK or open, the rates capped to what the receiver decodes), an address and DHCP / DNS for the clients
(dnsmasq), NAT out of the container, and the TCP splice with its redirect. Nothing is created on the host.

```
sh host/ap-run.sh --soft --selftest                 # no hardware: a client joins, gets a lease, resolves a name, downloads a page
sh host/ap-run.sh --relay 'your-relay ... @NETNS@'  # your radio: the relay on the host, its hwsim radio in the container's namespace
```

To use it with hardware, write the radio: `wifi_tx` sends the PHY's `WIFI_TX` message, and the result, frame and
snapshot words (formats in `ap.py` and `aprx.py`) become `TxResult`, `RxFrame` and the snapshot dict.

## Headline results

| | Result |
|---|---|
| Transmitter vs IEEE 802.11-2024 Annex I.1 | every table of the example (PSDU and FCS, SIGNAL, scrambler, coder, interleaver, all 881 samples of the PPDU) matched, bit exact or within the tables' rounding |
| OFDM AP receiver sensitivity (model = gateware, AWGN, ±25 ppm, 1000 bytes, 90 % FCS ok) | 3.7 dB at 6 Mbit/s, 11.7 dB at 24, 21.7 dB at 54; within 0.6 dB of a tuned float receiver from 6 to 48 Mbit/s |
| DSSS receiver (90 % FCS ok, 104 bytes) | ≈ 0 dB SNR at 1 Mbit/s, ≈ 4 dB at 2 Mbit/s; ±150 kHz carrier offset |
| CSI receiver vs float model on air recordings | same frames, CSI error about −56 dB NMSE (median) against the float model's estimate |
| AP receiver's CSI reports vs the CSI receiver on air recordings | every CSI record but one (a 5 dB frame) has a report, L-SIG identical; H within −47 to −51 dB NMSE (median) once the one-sample window offset is aligned; plus 88 FCS-good frames the CSI receiver missed |
| CSI receiver resources | Vivado OOC on xc7k325t: 15.8k LUT, 16.3k FF, 106 DSP, 23 BRAM tiles, 120 MHz with +0.44 ns slack |
| Other resources (Yosys estimates, xc7) | WifiApRx 27.6k LUT / 61 DSP (+0.9k LUT and one RAMB18 with `csi=True`); WifiTx 7.9k LUT / 22 DSP; DsssRx 3.3k LUT / 11 DSP; DsssTx 1.0k LUT / 6 DSP |

## Design notes

- [`docs/WIFI_NOTES.md`](docs/WIFI_NOTES.md): the float OFDM receiver and what it found on air recordings, the CSI
  receiver gateware and its comparison with the models, the record gate, the transmitter model (Annex I check,
  frame builders, AWGN sweep, spectral mask) and the transmitter gateware.
- [`docs/APRX_NOTES.md`](docs/APRX_NOTES.md): the streaming AP receiver: structure, commands and words, latency,
  sensitivity, resources, tests.
- [`docs/DSSS_NOTES.md`](docs/DSSS_NOTES.md): the DSSS receiver and transmitter, the ACK budget.

## Tests

```sh
python -m pytest -q -m "not slow and not air"   # 268 tests, ~11 min; 10 of them build Verilator models (skipped without Verilator)
python -m pytest -q -m "not air"                # adds the Verilator comparisons (needs Verilator and Yosys; builds are cached)
AMARANTH_WIFI_AIR_DIR=/path/to/recordings python -m pytest -q -m air
```

Air recordings are not shipped. A recording is a `.npy` int16 array of shape (n, 2), I/Q at 60 MS/s; a sidecar
`<name>.json` with `fc` and `lo` in Hz gives the Wi-Fi channel centre and the LO (default: channel 1 with the LO at
2429 MHz). See `amaranth_wifi/airrec.py`.

## Status and limitations

- Checked in simulation, gateware against the fixed-point models word for word, and the models against float
  references and the standard's example frame. Both ends of a simulated link are this package's own code; the
  Annex I check and the hardware record below tie them to the standard and to real devices.
- On hardware (the parent project's design, one AD9361-based board, an ordinary home radio environment):
  - the CSI receiver ran overnight on channel 1 in an always-on design and decoded FCS-good OFDM frames from
    commercial devices; its gate stopped the false records that narrowband bursts in the same window otherwise
    produce;
  - the access point's OFDM ACKs went out 16.15 µs after the frames they answered (median, 5-95 % within 0.05 µs)
    and a commercial Wi-Fi chip accepted them;
  - with the MAC above it in software (hostapd over Linux mac80211_hwsim), the blocks beaconed as an access point
    that a phone joined and used, and joined a WPA2 network as a client.

  The arbitration with other transmitters and the radio set-up belong to the parent design, not to this package.
- The host side (`host/wifihost`) is the code that ran in those access-point and client runs, since moved onto a
  plain radio interface. In that form it is checked by its unit tests and end to end on a software radio (real
  hostapd and wpa_supplicant over mac80211_hwsim); it has not been run against hardware again. The binding between
  the radio interface and a board's transport (decoding the result and frame words, sending `WIFI_TX`) is the
  parent design's and is not included.
- Legacy rates only. HT frames are detected, not decoded (the deprecated CSI receiver reports HT-SIG and HE; the
  AP receiver's reports flag HT, and carry the HT-SIG fields with `htsig=True`; no HT-LTF CSI).
  CCK (5.5 and 11 Mbit/s) payloads are received only with `DsssRx(cck=True)` / `WifiAp(rx_cck=True)`; without it the
  DSSS receiver recognises their headers. CCK is not transmitted (the AP answers DSSS frames at 1 Mbit/s).
- One frame at a time per receiver; a frame that starts inside another is lost, except a clearly stronger DSSS frame
  with `DsssRx(capture=True)` (DSSS_NOTES "Capture"; the OFDM counterpart is designed, not built).
- Channel estimates are from the LTF only; decision-directed refinement exists in the float model, not in the
  gateware. CSI values are relative (no absolute gain).
- The transmitters' spectral mask was checked on the digital signal only; the PA decides the real mask.
- The SIFS constants include one radio's measured latency; the AD9361's TX path delay for Wi-Fi was not measured
  separately.

## Licence

MIT; see [LICENSE](LICENSE).
