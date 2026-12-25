# amaranth-vrt

[VITA 49](https://www.vita.com/) (VRT) packet streams for [Amaranth HDL](https://amaranth-lang.org/) designs: a gateware
packetiser that turns complex sample streams into VRT IF data and IF context packets, and the Python codec that builds
and parses the same bytes, so the gateware can be tested byte for byte and a host can read what it sends. Stock
Wireshark (`vrt` dissector) decodes every field.

| Module | What it does |
|---|---|
| `amaranth_vrt.codec` | VRT packets as bytes: `pack_data` / `pack_context` / `parse` (IF data with stream ID, IF context with RF reference, IF offset, gain, sample rate and payload format), `pack_ext_context` / `parse_ext_context` (extension context packets with an application payload), sc12 packing (`sc12_pack` / `sc12_unpack`), the fixed-point fields (`hz_fixed`, `gain_field`) and `LossTracker` (packets lost by the 4-bit count, samples lost by the timestamp jump, in the sample-counter and UTC domains) |
| `amaranth_vrt.stream` | `VrtStream`, the gateware packetiser (Amaranth): up to four sample sources, chunking into packets with whole-chunk drop on overflow, context packets in order with the data (start, settings change, request, period, takeover), sc16 and the optional sc12 link-efficient packing, optional UTC (TSI 1) timestamps, batching, and a `Framing` hook class for whatever carries the packets (bare packets by default) |
| `amaranth_vrt.read` | `read`, a tolerant reader for VITA 49 packets from other sources: packet types 0-5, class ID, any TSI / TSF, trailer, every CIF0 field located by size (frequencies, reference level, gain, temperature, payload format decoded; the rest raw), CIF1-7 words kept |
| `amaranth_vrt.difi` | DIFI profile packets (DIFI 1.2.1, sample-count classes): `pack_data`, `pack_context` (the 27-word DIFI context), `pack_version`; pass DIFI-Certification's checker |

`codec`, `read` and `difi` need only numpy; docs/INTEROP.md lists what eleven third-party VRT / DIFI tools make of these packets; `stream` needs Amaranth 0.5 (`pip install -e ".[gateware]"`), and the package's `__init__`
does not import it.

## Quick start

```sh
git clone https://github.com/davidar/amaranth-sdr && cd amaranth-sdr/packages/amaranth-vrt
pip install -e ".[test]"
python -m pytest -q                    # 28 tests, about 3 minutes (the stream runs in Amaranth's simulator)
```

```python
import numpy as np
from amaranth_vrt import codec

iq = np.array([[100, -100], [2000, 0]], dtype=np.int16)
pkt = codec.pack_data(count=0, sid=1, ts=123456, samples=iq)            # IF data, TSI 3 / TSF 1 (sample counter)
ctx = codec.pack_context(count=0, sid=1, ts=123456, sample_rate_hz=10e6, if_offset_hz=0,
                         rf_hz=2.4e9, gain=codec.gain_field(40))
d = codec.parse(pkt)
assert d["ts"] == 123456 and (d["iq"] == iq).all()
tracker = codec.LossTracker(clock_hz=60e6)                               # the timestamp's tick rate
for p in (ctx, pkt):
    tracker.on(codec.parse(p))
```

## Interface contract: `VrtStream`

Two clock domains: `fast` (the sample side) and `sync` (the output side); rename them with `DomainRenamer`.

Inputs, `fast`: `src_i[k]`, `src_q[k]` (signed 16), `src_stb[k]` (a strobe per sample, at most every second clock) for
`n_src` sources; `src` (which source streams; its value is the packet's stream ID), `time` (64-bit sample counter,
the timestamp of the sample on the bus), `enable` (rising edge starts a stream), `cont` (1 continuous, 0 a burst of
`nburst` samples), `chunk` (samples per packet; 0 or more than `max_samples` = `default_samples`), `fmt` (0 sc16,
1 sc12 when built with `sc12=True`), `tag` (4 bits carried with the context lookup), `brk` (the source's settings
changed: close the open packet, send a context); with `utc=True` also `utc_sec`, `utc_ticks`, `utc_ok` (the UTC label of
the sample `time` counts, and whether to use it).

Inputs, `sync`: `o_ready`, `may_start` (a batch starts only while 1), `peer_valid` (a consumer exists; without one
packets are discarded and counted), `peer_new` (a new consumer: lead the next batch with a context), `ctx_req` (send a
context), `ctx_rf` (64-bit RF reference field, 0 = unknown, which forces the change indicator), `ctx_gain` (32-bit gain
field), `ctx_rate` / `ctx_if` (64-bit sample rate and IF offset fields, a combinational lookup of the outputs `ctx_src`
/ `ctx_tag`), `max_dgram` (the largest packet the consumer takes, in bytes; 0 = no runtime cap).

Outputs, `sync`: `o_data` (32 bits, wire byte order `o_data[7:0]` first), `o_valid`, `o_last` (bare framing: the last
word of each packet); counters `frames`, `contexts`, `batches`, `nopeer` (packets), `gaps` (chunks dropped),
`refused` (samples dropped), `hwm` (data FIFO high-water mark). `fast` taps: `gap_stb`, `space`, `fmt_refused`.

Guarantees: a packet holds one chunk of one source in one format; a chunk that does not fit whole is dropped whole,
so the next packet's timestamp jumps by exactly the samples lost; contexts and data leave in the order they were
recorded; the 4-bit packet count runs per packet stream (packet type, stream ID), as VITA 49 defines it; every packet `codec.parse` reads and `pack_data` /
`pack_context` rebuild byte for byte.

`Framing`: the hooks a carrier implements (a per-packet prefix such as Ethernet + IP + UDP headers, a batch header and
index such as a USB network transfer block, a one's complement checksum per packet, a tail word). The tests include a
small length-prefix container that exercises every hook.

## Numbers

From the design this was extracted from, with a UDP/IPv6 framing and four sources (Yosys `synth_xilinx`, the
packetiser alone): about 2,400 LUTs, 1,600 flip-flops and 16 RAMB36 (the 16 K-sample data FIFO); sc12 adds about 470
LUTs and 80 flip-flops. On hardware it carried 240 MB/s of sc16 IQ (60 MS/s) to a Linux host. docs/VRT_NOTES.md has
the derivations, latencies, tests and limitations.

**Provenance.** Written from the published descriptions of the ANSI/VITA 49.0 and VITA 49.2 packet formats and
Wireshark's vrt dissector; the standards themselves are sold, not public, and were not consulted, so the points taken
from memory are listed in docs/VRT_NOTES.md. Nothing here is derived from other VRT implementations.

## Licence

MIT; see [LICENSE](LICENSE).
