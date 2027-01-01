# amaranth-sdr

Gateware building blocks for software-defined radio receivers and transmitters in
[Amaranth HDL](https://amaranth-lang.org/), with numpy models that the gateware matches bit for bit. Twelve Python
packages live here, each installable on its own:

- **[amaranth-dsp](packages/amaranth-dsp)**: streaming DSP for a wideband complex sample stream (60 MS/s from an
  AD9361-class transceiver). A per-channel down-converter (`Ddc`), and a polyphase channeliser built from a
  whole-MHz pre-mixer, a 2x oversampled polyphase filter bank and a prime-factor streaming FFT (one sample per
  clock, any size made of 2, 3, 4 and 5). With the LO at 2429 MHz it puts all eleven IEEE 802.15.4 channels 11-21
  and 29 Bluetooth LE channels on bin centres of two banks (12 x 5 MHz, 30 x 2 MHz) at about a fifth of the
  multipliers of one down-converter per channel. Also per-bin power and ADC-clip reports, a log encoder, a GPS
  PPS-disciplined UTC label for every sample, and on the transmit side an interpolator and a 2-FSK / GFSK modulator
  with run-time symbol rate and deviation.
- **[amaranth-zigbee](packages/amaranth-zigbee)**: the IEEE 802.15.4 2.4 GHz O-QPSK PHY used by Thread
  and Zigbee. A non-coherent receiver with one multiplier (under 1 % PER at about 5 dB Ec/N0 with ±200 kHz offset,
  on the bit-exact model), a half-sine modulator, and the lower-MAC pieces an OpenThread radio co-processor needs
  from its radio: MAC header parser, source-match table for Frame Pending, unslotted CSMA-CA with CCA, and the ACK
  wait; for 802.15.4-2015 (Thread 1.2 and later) the Enhanced ACK built inside the turnaround with its CCM* MIC and
  CSL IE, the CSL receive schedule, a frame sent at a sample time, and energy detect. Depends on amaranth-dsp and
  amaranth-crypto.
- **[amaranth-ble](packages/amaranth-ble)**: the Bluetooth LE 1M PHY. A GFSK receiver with no multipliers (a
  CORDIC discriminator and a preamble + access address correlator that estimates carrier offset; 99 % of packets
  at 16 dB Eb/N0 within ±150 kHz on the bit-exact model), a GFSK modulator with CRC-24 and whitening (the framing also
  on its own, to share amaranth-dsp's GFSK modulator with other framings), data-channel selection: Python
  references for algorithms #1 and #2 and algorithm #2 as a small FSM, and link-layer encryption: an AES-CCM
  peripheral for a soft CPU that encrypts or decrypts a whole data PDU in place. Depends on amaranth-dsp, and on
  amaranth-crypto for the AES-128 cores.
- **[amaranth-fx3](packages/amaranth-fx3)**: a bus master for the Cypress/Infineon EZ-USB FX3 GPIF II synchronous
  slave FIFO: four DMA threads become four packet streams inside the FPGA (host to FPGA data and control, FPGA to
  host data and responses), each across its own clock-crossing FIFO, with the packet-multiple padding rule and
  any-length packets, those longer than a DMA buffer at full rate too. Implemented from the written protocol spec in its docs; pin-level FX3 model bench and a bounded
  model check of the bus contract ship with it. Independent of the other packages.
- **[amaranth-ad9361](packages/amaranth-ad9361)**: the FPGA side of the AD9361 data port for Xilinx 7-series, in
  CMOS mode (dual port, full duplex, DDR; 1R1T and 2R2T at run time, deriving the radio sample clock from DATA_CLK,
  with a pin guard that keeps the transmit pads high-impedance until enabled and checks them while running) and in
  LVDS mode (2R2T on SERDES with per-lane delay taps, automatic frame search, and a loopback/PRBS checker for tap
  calibration). Implemented from the written specs in its docs; bounded equivalence checks against frozen golden
  netlists ship with it. Also transmit-side blocks: rate selection with interpolation, a transmit watchdog (length,
  starvation, duty) and a host-liveness watchdog. Independent of the other packages, except that the rate selector
  uses amaranth-dsp's interpolators (an optional dependency).
- **[amaranth-wifi](packages/amaranth-wifi)**: IEEE 802.11 PHY blocks. An OFDM channel-state (CSI) receiver, a
  streaming OFDM receiver (all eight legacy rates, end strobe in time for a SIFS acknowledgement) and a DSSS 1/2 Mbit/s
  receiver and transmitter for an access point, an OFDM modulator with beacon timestamp insertion, and a block that
  ties them to a small real-time MAC (SIFS ACKs, CSMA/CA), plus host tooling (`host/`, not an installed package) that puts
  hostapd or wpa_supplicant on it through Linux mac80211_hwsim. The transmitter matches the IEEE 802.11-2024 Annex I.1
  example frame. Depends on amaranth-dsp.
- **[amaranth-etherbone](packages/amaranth-etherbone)**: Etherbone for gateware control planes: the protocol codec
  with builders for what libetherbone, LiteX and wishbone-tool send, a reference slave, and SDB tables for the stock
  tools' bus walk. Pure Python in this release; independent of the other packages.
- **[amaranth-crypto](packages/amaranth-crypto)**: a ring-oscillator true random number generator (free-running
  rings sampled and XORed, decimation, restart discard, von Neumann output) with the NIST SP 800-90B continuous health
  tests, a bias meter and a per-ring frequency counter; Xilinx LUT rings or a simulation model behind one builder
  function. Also the SP 800-90B helpers used to measure it (cutoffs, estimators, restart check, input files for
  NIST's assessment tools), and a Kintex-7 measurement in its docs. Also three encrypt-only AES-128 cores with the
  key schedule on the fly (column-serial in LUTs, one round per clock in LUTs, or T-tables in block RAM) and a
  FIPS-197 reference; amaranth-ble's AES-CCM peripheral is built on them. Independent of the other packages.
- **[amaranth-vrt](packages/amaranth-vrt)**: VITA 49 (VRT) packet streams: a gateware packetiser that turns up to
  four complex sample streams into IF data and IF context packets (sample-counter or UTC timestamps, sc16 or the
  12-bit link-efficient packing, whole-chunk drops the timestamps account for, context packets in order with the
  data) with hooks for whatever carries them, and the Python codec that builds and parses the same bytes, extension
  context packets and a loss tracker. Independent of the other packages.
- **[amaranth-lora](packages/amaranth-lora)**: LoRa PHY written from a clean-room specification: a gateware receiver and
  transmitter (SF 7 to 12, explicit and implicit header, low data rate optimisation, the long interleaving of LR11x0
  radios), the integer model they match value for value, and a numpy modem for recorded baseband that agrees symbol
  for symbol with gr-lora_sdr's transmitter. Independent of the other packages.
- **[amaranth-ip](packages/amaranth-ip)**: Ethernet, IPv4 and IPv6 pieces that do not depend on what carries the frames:
  a responder for ARP, Neighbour Discovery and ping, a FIFO for frame streams, and in Python builders for UDP, ARP, Neighbour Discovery and ICMP echo frames with a model of
  a host's IP / UDP input, to test network gateware against. Independent of the other packages.
- **[amaranth-ncm](packages/amaranth-ncm)**: the data path of a USB CDC-NCM network function behind a USB controller
  chip: a parser from the host's transfer blocks (NTBs) to Ethernet frames, a wrapper from a frame to an NTB, a
  multiplexer of NTB sources onto one endpoint, and Python models of the host's side. Descriptors and control requests are the controller's job. Its tests
  use amaranth-ip.

Each package's README has its interface contract and headline numbers; its `docs/` directory holds the design
notes (derivations, latencies, resource estimates, test coverage, and the limitations and open questions).

Provenance: extracted from a private SDR station project, where these blocks ran on an AD9361-based Kintex-7 FPGA
board. Status: tested in simulation, gateware bit-exact against the numpy models; on that hardware they received
live Thread and Bluetooth LE traffic, the modulator's frames were acknowledged by commercial Thread devices, the
MAC blocks served an OpenThread RCP that attached to a Thread network, the BLE blocks followed live connections
and carried a link-layer controller that connected to and paired with a BLE peripheral, and the Wi-Fi blocks carried
an access point that a phone joined and a client that joined a WPA2 network. Nothing has been measured
against reference test equipment. Version 0.1.0 of each; not on PyPI.

## Install

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr
pip install -e "packages/amaranth-dsp[test]" -e "packages/amaranth-zigbee[test]" -e "packages/amaranth-crypto[test]" \
            -e "packages/amaranth-ble[test]" -e "packages/amaranth-fx3[test]" -e "packages/amaranth-ad9361[test]" \
            -e "packages/amaranth-wifi[test]" -e "packages/amaranth-etherbone[test]" -e "packages/amaranth-vrt[test]" \
            -e "packages/amaranth-lora[test]" -e "packages/amaranth-ip[test]" -e "packages/amaranth-ncm[test]"
```

Python 3.11 or newer. pip pulls in Amaranth 0.5 with its bundled Yosys (`amaranth[builtin-yosys]`, needed for
Verilog export, not for the tests), numpy and scipy.

## Test

```sh
(cd packages/amaranth-dsp && python -m pytest -q)                        # 173 tests, about two minutes
(cd packages/amaranth-zigbee && python -m pytest -q -m "not slow")       # 58 tests, several minutes
(cd packages/amaranth-zigbee && python -m pytest -q)                     # all 65
(cd packages/amaranth-ble && python -m pytest -q -m "not slow")          # 117 tests, about 1.5 minutes
(cd packages/amaranth-ble && python -m pytest -q)                        # all 120, about 2.5 minutes
(cd packages/amaranth-fx3 && python -m pytest -q)                        # 41 tests, about two minutes (Icarus bench, formal and CDC checks when the tools are present)
(cd packages/amaranth-ad9361 && python -m pytest -q)                     # 114 tests, about a minute (needs yosys for the equivalence checks)
(cd packages/amaranth-wifi && python -m pytest -q -m "not slow and not air")   # 268 tests, ~11 min; 10 of them build Verilator models (skipped without Verilator)
(cd packages/amaranth-etherbone && python -m pytest -q)                  # 10 tests, under a second
(cd packages/amaranth-crypto && python -m pytest -q)                     # 23 tests, about 20 s
(cd packages/amaranth-vrt && python -m pytest -q)                        # 22 tests, about 3 minutes
(cd packages/amaranth-lora && python -m pytest -q -m "not slow")         # 357 tests, about 7 minutes
(cd packages/amaranth-lora && python -m pytest -q)                       # all 370; the 13 slow ones add about 25 minutes
(cd packages/amaranth-ip && python -m pytest -q)                         # 28 tests, about ten seconds
(cd packages/amaranth-ncm && python -m pytest -q)                        # 48 tests, under half a minute
python -m pytest -q tests                                                # cross-package checks (band power vs receiver RSSI)
```

The tests run in Amaranth's Python simulator; no FPGA tools are needed. CI runs the fast set on Python 3.12
and 3.13.

With SymbiYosys, Yosys and z3 on PATH, `formal/` holds model checks over the DSP, BLE and
802.15.4 blocks. Some are against specifications written as literate Cryptol documents (`packages/*/spec/*.md`) and
also need SAW; they are skipped without it. `python -m pytest -m formal formal -q` runs the cheap proofs and their
failing mutants (49 tests, about 5 minutes), `python -m formal.proofs` lists them all
([formal/README.md](formal/README.md)). amaranth-fx3 also has a throughput bench (`bench/sim-rate.sh`, Icarus) and a
coverage-guided fuzzer (`fuzz/`, Verilator).

## Licence

MIT; see [LICENSE](LICENSE).
