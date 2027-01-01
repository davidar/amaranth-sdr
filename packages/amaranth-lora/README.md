# amaranth-lora

LoRa (chirp spread spectrum) physical layer for [Amaranth HDL](https://amaranth-lang.org/) designs and for recorded
baseband: a gateware receiver and transmitter, the integer model they are bit-exact against, and a numpy modem.

It was written clean-room. One person wrote [a specification](docs/SPEC.md) of the air interface as facts, from
public documents and from recordings; another wrote this code from that specification and a set of recordings alone,
without reading gr-lora_sdr, rpp0/gr-lora, the Meshtastic firmware or any other GPL implementation. The other tools
were then run as black boxes to compare ([docs/INTEROP.md](docs/INTEROP.md)).

## What is in it

| module | what |
|---|---|
| `amaranth_lora.model` | the bit chain both ways: whitening, CRC, header, Hamming 4/5 to 4/8, interleavers, Gray mapping; `encode` / `decode` on chirp ids |
| `amaranth_lora.tx` | waveform synthesis at any sample rate |
| `amaranth_lora.rx` | float receiver for recorded complex baseband: `rx.receive(iq, fs, sf, bw)` returns the frames |
| `amaranth_lora.modem` | `Modem`: one radio configuration bundling those calls and the airtime |
| `amaranth_lora.frames` | Meshtastic and MeshCore air-frame fields (no decryption) |
| `amaranth_lora.fixed` | the integer model of the gateware |
| `amaranth_lora.gateware` | `LoraRx`, `LoraTx`, a streaming FFT with a run-time size, the receive bit chain |

Spreading factors 7 to 12, any bandwidth, coding rates 4/5 to 4/8, explicit and implicit header, low data rate
optimisation, both forms of the sync word (SX127x, and the signed form LR11x0 radios send), and the long interleaving
that LR11x0 and SX128x radios use.

```python
from amaranth_lora import rx
for frame in rx.receive(iq, fs=1.024e6, sf=11, bw=250e3):      # iq: complex samples centred on the channel
    print(frame.ok, frame.payload.hex(), frame.cfo_bins, frame.snr_db)
```

## Gateware

`LoraRx(sf_min=7, sf_max=12)` takes complex int16 samples at exactly two samples per chip, band-limited to about
0.6 of the bandwidth by whatever decimator is in front, and gives payload bytes with a CRC verdict, the header, and
the carrier and timing estimates. `LoraTx(sf_max=12, os_log=1)` takes payload bytes and gives constant-envelope int16
I/Q. Ports, the algorithm, the decisions beyond the specification and the cost are in
[docs/GATEWARE_NOTES.md](docs/GATEWARE_NOTES.md). Yosys counts for a Xilinx 7-series target: the receiver is about
6.5k LUT and 32 DSP48 at `sf_max=7`, 9.4k LUT, 52 DSP48 and 32 RAMB36 at `sf_max=12`; the transmitter about 1k LUT.

In a design whose clock is much faster than the channel (a 60 MS/s radio), `amaranth_lora.gateware.fit` has the two
pieces that were needed on hardware: `SlowRx` runs the receiver under a clock enable so its long logic paths get
several clock periods, and `TxPlayer` interpolates the transmitter's samples up to the converter's rate. Its module
text describes the receive chain in front (down-converter, holding register, enable).

The receiver needs at least 8 clocks per input sample. It has no sampling-frequency-offset tracking, so long frames
at large clock offsets are an open item.

## How far it has been tested

- **Against its specification:** the worked examples come out bit for bit.
- **Against recordings:** six recordings of real frames decoded with a good CRC, four of them long-interleaved
  frames from a commercial LR1110 radio (docs/NOTES.md). The recordings are not in this package: every frame carries
  its sender's identity. In the tests, long interleaving rests on the specification's worked example and on round
  trips through this package's own encoder ([tests/vectors/README.md](tests/vectors/README.md)).
- **Against other implementations:** gr-lora_sdr's transmitter and this receiver agree symbol for symbol on 1728 of
  1728 combinations; pyLoRaPHY agrees both ways. Where the other direction fails, it is at limits of those tools
  (docs/INTEROP.md lists each). Five frames as gr-lora_sdr's encoder sent them are in `tests/vectors`, as chirp ids.
- **Sensitivity:** the float receiver decodes at the SX1276 datasheet's demodulator limit for every spreading
  factor, in simulation with white noise.
- **Gateware against the model:** every reported value equal, in Amaranth's simulator.
- **On hardware:** on a Kintex-7 board with an AD9361, `LoraRx` received `LoraTx`'s frame in RF loopback at SF7, and
  received a commercial tracker's 62.5 kHz frames at 916.575 MHz with a good CRC. The transmitter has not been
  received by a commercial radio.

Open facts are listed in section 11 of the specification. The ones that matter: long interleaving together with low
data rate optimisation has never been recorded (both readings are implemented), and the CRC rule for one-byte
payloads and the implicit header rest on agreement with other implementations, not on a commercial radio.

## Tests

```sh
python -m pytest -q -m "not slow"     # host model, receiver, vectors, gateware at SF7 to SF9
python -m pytest -q                   # adds the SF11 and SF12 gateware simulations (long)
```

Independent of the other packages in this repository.
