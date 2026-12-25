# VRT notes

Design notes for `amaranth_vrt`: the packet formats as built, how `VrtStream` decides what to send, the framing
hooks, sizes and timing, tests, limitations and open questions.

## 1. Sources and what was taken from memory

The VITA 49.0 and 49.2 standards are sold documents and were not consulted. The formats here follow the published
descriptions of the packet layout and Wireshark's `vrt` dissector, which decodes every field these packets carry
(`tshark -d udp.port==N,vrt` on a capture of them). Points that rest on memory of the standards, not on a document at
hand:

- The packet count is per packet stream: one 4-bit counter per stream ID and packet type (VITA 49.0 rule 6.1.1-8,
  from memory), so a source's data packets and its context packets count separately. `VrtStream` keeps one counter
  per (packet type, stream ID) it can send (2 * n_src); `LossTracker` checks the count the same way. Both third-party
  checkers that track the count (the VITA 49.2 Lua dissector, DIFI-Certification) agree (docs/INTEROP.md).
- TSI 1 = UTC, TSI 3 = "other"; TSF 1 = sample count, whose fractional field rolls over to 0 at each integer-seconds
  step when TSI is 1 (VITA 49.2 semantics, from memory). With TSI 3 the integer field is 0 and the fractional field is
  a free-running 64-bit sample counter.
- CIF0 bit assignments: 31 change indicator, 27 RF reference frequency, 25 IF band offset, 23 gain, 21 sample rate,
  15 data packet payload format; frequencies are 64-bit two's complement with a 20-bit fraction; the gain field is two
  signed 16-bit stages in 1/128 dB. Wireshark agrees on all of these.
- Payload format word 1: [31] packing method (1 = link efficient), [29] real/complex type 01 = complex cartesian,
  [28:24] data item format 0 = signed fixed point, [11:6] item packing field size - 1, [5:0] data item size - 1.
  Bit 12 is reserved in 49.0 (49.2 uses the field for the data item fraction size) and is always 0 here. There is
  no byte-order field: the components are big-endian, and this package writes nothing else (an earlier development
  state had a little-endian option flagged in bit 12; it was removed because no VITA reader honours it).

## 2. Packet formats

IF data packet with stream ID (type 1): header, stream ID, integer timestamp, 64-bit fractional timestamp, payload, no
class ID, no trailer. sc16: one 32-bit word per sample, I then Q, each component big-endian. sc12: each sample a
24-bit item I[11:0] Q[11:0] (the top 12 bits of each rail), items packed MSB first with no gaps across the payload's
words: 4 samples in 3 words, the last word zero-filled. The receiver counts floor(payload bits / 24) items, which is
ambiguous only for n % 4 == 3 (72 bits in 3 words read as 4 items); the gateware never sends that length.

IF context packet (type 4): the same header (TSM 0), CIF0, then RF reference, IF offset, gain, sample rate and the
2-word payload format, 15 words in all. The change indicator is 1 for contexts sent at a start, a settings change, a
request or a takeover, 0 for the periodic repeat, and 1 whenever the RF reference is still 0 (not yet known).

Extension data packet (type 3, with stream ID): the header and then words whose meaning the application defines. The
codec packs and parses them; there is no gateware framer for them in this package (an application's framer only
needs `codec.vrt_header(PT_EXT_DATA, ...)` for its header word). Why not extension context (type 5): vrtigo and the
VITA 49.2 Lua dissector, two independent strict readers, parse a context packet's payload as CIF0 and its fields
(vrtigo refuses the packet when the words do not form a supported CIF structure; the Lua dissector walks the words as
CIF enables), and CIF0 has no field for an opaque block of application words. Extension data with the same payload
parses in vrtigo, libvrt (validated), vita49-rs (byte-identical re-serialisation), vrt-rs and the Lua dissector
("Extension Data", payload words). Settled by tool consensus, standard not consulted; the packets cost the same bytes.

## 3. VrtStream

**Writer (fast domain).** Samples of the selected source enter the data FIFO one 32-bit word each. The writer counts
them into chunks: the effective chunk is `chunk` (or `default_samples` when `chunk` is 0 or above `max_samples`),
capped at (max_dgram - 20) / 4 when `max_dgram` is set, rounded down to whole 4-sample groups in sc12. The effective
chunk and the room threshold are registers: their inputs are quasi-static, and registering them takes the decode off
the room -> keep -> metadata-write path, which was the slowest path in the design this came from. At a chunk's first
sample the writer decides to keep it only if the data FIFO has room for the whole chunk and the metadata FIFO for its
entry plus one context; a refused chunk is dropped whole (`gaps` + 1, `refused` + n), so the next packet's timestamp
jumps by exactly the samples lost and the receiver can account for them without a sequence number. After a kept
chunk's last sample its metadata entry goes into the metadata FIFO: first sample's timestamp, count, stream ID, tag,
and the 16-bit sum of the payload in the network byte view (for a checksumming framing; summed per sample as it
arrives, so the reader never re-reads the payload).

Context entries share the metadata FIFO, so order with the data is preserved. Triggers: the enable's rising edge,
`brk` (the open chunk closes first), a change of `src`, `ctx_req` (a sync-domain strobe carried as a toggle), every
`ctx_period` fast clocks (change indicator 0), and in sc12 builds a change of format. A context entry waits for a
chunk boundary.

sc12 (build option): the FIFO still holds sc16 words; the writer latches the format per chunk and sums each sample's
share of the packed 16-bit view (an item at an even position fills one half word and the top byte of the next, at an
odd position the low byte of one and the next half word). A chunk that closes early with n % 4 == 3 drops its last
sample from the packet (counted in `refused`, left out of the sum, still read out of the FIFO by the reader).

UTC (build option): `utc_ok` selects Cat(utc_ticks, utc_sec) as the timestamp and marks the entry; the reader then
writes TSI 1 with the seconds in word 2 and the ticks in word 4 (word 3 = 0). The 16-bit sum is the same four halves
either way, so the checksum needs no correction.

**Reader (sync domain).** When an entry is waiting, a consumer exists and `may_start`, the reader starts a batch if the
waiting entries would fill one (estimated from the head entry's size), the head is a context, or nothing new arrived
for `idle_clocks`. It gathers entries while they fit (`kmax`, the framing's `max_bytes`), passing each through a
4-stage pipeline (A: entry, B: partial sums and the context lookup, C: total, D: fold) that writes the packet's
complemented one's complement sum into a small memory when the framing asks for a checksum. Stage A also gives the
packet its stream's 4-bit count (one counter per packet type and stream ID, advanced as the entry is gathered: a
gathered batch is always sent whole) and stores it beside the entry's fields. Then it emits the
framing's batch states, and for each packet the framing's prefix, the VRT header (and the context fields), and the
payload straight from the data FIFO (sc12: through a 56-bit packer, one sample in and up to one word out per clock).

Takeover: `peer_new` sets a flag; the next batch starts with a context packet built from the head entry (its stream
ID, tag, timestamp; change indicator 1) unless the head is a context anyway. The context fields are looked up when the
entry passes stage A, so a context reports the registers at gather time, not at record time.

Without a consumer (`peer_valid` low) each entry is popped, its samples discarded, and `nopeer` counted.

## 4. Framing hooks

A `Framing` subclass sets `overhead` (prefix bytes per packet), `len_offset` (added to the packet length for the
framing's own length fields, e.g. 8 for a UDP length), `fixed` / `entry_bytes` / `tail_bytes` / `max_bytes` (batch
size bounds), `checksum`, `batch_last` (one `o_last` per batch, or per packet) and `first_state`, and implements the
hooks: `check`, `ports` (extra input ports, e.g. the consumer's address), `elab` (registers of its own), `latch`
(statements when a batch starts), `sum_packet` / `sum_const` (checksum terms beyond the VRT packet: a pseudo-header),
`flush` (batch layout registers once the batch is gathered, and the `tail` flag), `prefix` (the bytes before each VRT
header; receives the packet length and its checksum) and `container_states` (FSM states between the pipeline and the
first packet, e.g. a header and an index listing every packet's offset and length).

Why the batching is in the stream: a container whose index lists every packet before the first one needs all lengths
before word 0. The stream has them in its metadata FIFO; a downstream block would need a full batch of storage to
learn them.

The design this package was extracted from uses a framing that sends each batch as one USB network transfer block of
UDP/IPv6 datagrams (one VRT packet per datagram, real UDP checksums); with that framing the netlist is identical to
the block it replaced. The bare default suits a datagram or packet sink that takes one packet per frame.

## 5. Sizes and timing

- Packet sizes: 20 + 4 n bytes (sc16), 20 + 4 ceil(3 n / 4) (sc12); `max_samples` < 2048 (11-bit count). At a 1452-byte
  UDP payload (MTU 1500) n <= 358.
- Resources (Yosys `synth_xilinx`, the packetiser alone with a UDP/IPv6 + container framing, four sources, 16 K-word
  data FIFO): 2,382 LUT, 1,586 FF, 16 RAMB36; with sc12 2,854 LUT (+472), 1,669 FF (+83), +36 CARRY4, +1 RAM64M, the
  same block RAM. The bare framing has no checksum pipeline or memory and is smaller (not measured).
- Throughput: the reader sends one word per clock once a batch starts (sc12: one output word per clock from the
  packer); the writer takes a sample every second fast clock at most. On hardware: 60 MS/s sc16 (240 MB/s) through to
  a Linux host with no loss in the stream itself.
- Latency: a packet leaves after its last sample plus the batch decision (up to `idle_clocks` when the stream is
  sparse) plus gathering (one clock per entry) plus 4 clocks of pipeline.

## 6. Tests

- `tests/test_codec.py`: byte layouts of data, context, extension data and UTC packets; sc12 vectors; field subsets
  and refusals; `LossTracker` in both timestamp domains and per packet stream.
- `tests/test_stream.py`: Amaranth simulation with the bare framing; every packet rebuilt byte for byte with the codec;
  continuity of samples and timestamps; whole-chunk drops vs the timestamp jump and the counters; context cadence,
  RF-unknown change indicator, takeover; the packet count per (type, stream ID) on interleaved sources; no consumer; burst mode; sc12 rounding and the 3 mod 4 drop; UTC switching;
  a length-prefix container that exercises every framing hook including the checksum; option netlists (off = the
  default, every combination distinct).

## 7. Limitations and open questions

- `VrtStream` and `codec.pack_*` send no class ID, trailer, CIF1-7 or reference level field; `codec.parse` refuses
  context fields it does not decode (`read.read` and `difi` cover those).
- The context field set is fixed at elaboration (the five fields above); a build-time field list would make the
  context packet smaller for consumers that need less.
- sc12 is big-endian only (VITA's bit order).
- No VRT-in (depacketiser) side in this release.
- The plain packets are not DIFI packets: DIFI requires a class ID with the DIFI OUI, a 7-word data prologue, a
  27-word context with a fixed field set (adding bandwidth, IF reference, reference point, reference level, timestamp
  adjustment and calibration time, state / event), link-efficient packing and a version context packet. The `difi`
  module builds those packets in software (checked with DIFI-Certification, docs/INTEROP.md). `VrtStream` does not:
  a DIFI build option would add the two class ID words to every packet (header bit 27 + 8 bytes; the size fields and
  sc12 pad bits follow), a 27-word context template (12 more words, mostly constants), the link-efficient bit on sc16
  (bit-identical payload) and a version packet with the context, and needs a per-stream packet counter, since DIFI's
  checker tracks counts per stream and packet class (the per-stream count is built). Not built.
- Third-party tools disagree with each other in places (docs/INTEROP.md); this package follows the published
  descriptions and lists tool limitations there instead of copying them.
