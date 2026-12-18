# amaranth-sdr

Gateware building blocks for software-defined radio receivers and transmitters in
[Amaranth HDL](https://amaranth-lang.org/), with numpy models that the gateware matches bit for bit. Two Python
packages live here, each installable on its own:

- **[amaranth-dsp](packages/amaranth-dsp)**: streaming DSP for a wideband complex sample stream (60 MS/s from an
  AD9361-class transceiver). A per-channel down-converter (`Ddc`), and a polyphase channeliser built from a
  whole-MHz pre-mixer, a 2x oversampled polyphase filter bank and a prime-factor streaming FFT (one sample per
  clock, any size made of 2, 3, 4 and 5). With the LO at 2429 MHz it puts all eleven IEEE 802.15.4 channels 11-21
  and 29 Bluetooth LE channels on bin centres of two banks (12 x 5 MHz, 30 x 2 MHz) at about a fifth of the
  multipliers of one down-converter per channel. Also per-bin power and ADC-clip reports, and a log encoder.
- **[amaranth-ieee802154](packages/amaranth-ieee802154)**: the IEEE 802.15.4 2.4 GHz O-QPSK PHY used by Thread
  and Zigbee. A non-coherent receiver with one multiplier (under 1 % PER at about 5 dB Ec/N0 with ±200 kHz offset,
  on the bit-exact model), a half-sine modulator, and the lower-MAC pieces an OpenThread radio co-processor needs
  from its radio: MAC header parser, source-match table for Frame Pending, unslotted CSMA-CA with CCA, and the ACK
  wait. Depends on amaranth-dsp.

Each package's README has its interface contract and headline numbers; its `docs/` directory holds the design
notes (derivations, latencies, resource estimates, test coverage, and the limitations and open questions).

Provenance: extracted from a private SDR station project, where these blocks ran on an AD9361-based Kintex-7 FPGA
board. Status: tested in simulation, gateware bit-exact against the numpy models; on that hardware they received
live Thread and Bluetooth LE traffic, the modulator's frames were acknowledged by commercial Thread devices, and the
MAC blocks served an OpenThread RCP that attached to a Thread network. Nothing has been measured against reference
test equipment. Version 0.1.0 of both; not on PyPI.

## Install

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr
pip install -e "packages/amaranth-dsp[test]" -e "packages/amaranth-ieee802154[test]"
```

Python 3.11 or newer. pip pulls in Amaranth 0.5 with its bundled Yosys (`amaranth[builtin-yosys]`, needed for
Verilog export, not for the tests), numpy and scipy.

## Test

```sh
(cd packages/amaranth-dsp && python -m pytest -q)                        # 47 tests, about 30 s
(cd packages/amaranth-ieee802154 && python -m pytest -q -m "not slow")   # 33 tests, under a minute
(cd packages/amaranth-ieee802154 && python -m pytest -q)                 # all 39, about 3 minutes
```

The tests run in Amaranth's Python simulator; no FPGA tools are needed. CI runs the fast set on Python 3.12
and 3.13.

## Licence

MIT; see [LICENSE](LICENSE).
