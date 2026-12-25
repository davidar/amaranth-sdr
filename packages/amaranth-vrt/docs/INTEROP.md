# amaranth-vrt against other VITA 49 tools

What each third-party VITA 49 / DIFI tool makes of the packets this package builds, checked 25 Dec 2026 by feeding the
same packets to every tool (raw UDP payloads, pcaps, live UDP where the tool only listens). "Ours" below means the
plain packets (`codec.pack_data` / `pack_context` / `pack_ext_data`, which are what `VrtStream` sends); "DIFI"
means the `difi` profile packets. Where a tool and this package disagree the table says who departs from the
published descriptions; a tool that departs is listed as a tool limitation, not followed.

## Tools and versions

| Tool | Version / commit | Kind | How it was fed |
|---|---|---|---|
| Wireshark `vrt` dissector (tshark) | 4.6.4 | C dissector | pcap, `-d udp.port==N,vrt` |
| VITA 49.2 Lua dissector (Tomer-Harari/vita49.2-wireshark-dissector) | 2026-08-04 | Lua, tracks per-stream counts | pcap, `-X lua_script:` |
| DIFI Lua dissector (DIFI-Certification/wireshark-dissector) | 91fe9ff | Lua, DIFI OUI only | pcap |
| DIFI-Certification `certify_source.py` (DIFI 1.2.1 mode) | 91fe9ff | Python compliance checker | pcap |
| gr-difi `difi_source_cpp_fc32` | 330dd7f, GNU Radio 3.10 | GNU Radio source block | live UDP |
| SoapyVITA49 (`vita49-dump`, SoapySDR `readStream`) | 2026-11-23 | SoapySDR module + tools | pcap; live UDP into a SoapySDR client |
| libvrt (`vrt_read_packet`, validate on) | cde81df | C library | raw packets |
| vita49-rs (crate `vita49`) | 2.0.0 | Rust parser + writer | raw packets, parse + re-serialise |
| vrt-rs (crate `vrt`) | 0.2.3 | Rust parser | raw packets |
| vrtigo (`parse_packet`) | 2026-07-13 | C++20 header-only library | raw packets |
| vtivrt (PyPI) | 1.0.0 | Python, VTI instruments' TCP framing | packets through a socket |

Not testable here: Pentek, Keysight and NI VITA 49 software (licensed, tied to their hardware); REDHAWK's VITA49
component (needs a REDHAWK install). UHD's CHDR (RFNoC) is not VITA 49 and is out of scope; UHD's older VRT/VRL
transport is VITA 49-derived and uses header bits 25/24 as start/end of burst (see the note on reserved bits below).

## Results: the plain packets

| Tool | IF data sc16 | sc12 | IF context | TSI 1 (UTC) | Extension data (application payload) |
|---|---|---|---|---|---|
| tshark `vrt` | header + timestamps, payload as bytes | as sc16 | every field right; repeat count and vector size shown as stored (0 = 1) | right | header ("Extension data packet with stream ID") + payload bytes |
| VITA 49.2 Lua | right | right | right | right | "Extension Data", payload words |
| DIFI Lua | ignored (not DIFI) | ignored | ignored | ignored | ignored |
| DIFI certify | data parse assumes the DIFI prologue | | **raises** "Packet size 60 does not match expected size 108" (stops the run instead of reporting noncompliance) | | |
| gr-difi | reads the payload from byte 28 (DIFI prologue): first 2 samples lost, timestamps garbage; **reads 16-bit components in host order** (little-endian on x86; the departure is gr-difi's, see below) | not supported | behaviour 0 throws (size not 108); 1/2 pass data; 3 drops all | garbage (as data) | |
| SoapyVITA49 dump | header + timestamps | "ci12 link-efficient" | RF, rate, gain, format right; **IF band offset not reported** | right, UTC sanity check | "context did not decode" |
| SoapyVITA49 `readStream` (CS16) | samples exact, time from the counter | right (the 12-bit values, i.e. the sample with its low 4 bits cleared) | rate, frequency, gain picked up | samples exact, time in ns from UTC | not tried (not a sample stream) |
| libvrt | right | right | every field right | right | right (validated) |
| vita49-rs | right, byte-identical re-serialisation | right | every field right (raw) | right | right, byte-identical re-serialisation |
| vrt-rs | right | right | **stream ID read as the timestamp** (tool bug: it treats context packets as SID-less) | as context | right |
| vrtigo | right | right | right | right | right (payload size checked) |
| vtivrt | framed; no CIF decode; TSF 1 timestamp read as 0 (honours picoseconds only); payload as int32 words | | raw words | | |

The packet count: the VITA 49.2 Lua dissector and DIFI's checker track the 4-bit count per (packet type, stream ID),
as the published descriptions require. `VrtStream` and the codec keep it that way (since 0.1.0; an earlier
development state kept one counter over all packets and was flagged with a "packet count gap" on every interleaved
stream). Checked again on two interleaved data streams with their contexts: the Lua dissector reports no gap. The
other tools do not check the count.

## Results: the DIFI profile packets (`difi`)

Version + context + 4 data packets, sc16 and sc12, TSI 1:

| Tool | Result |
|---|---|
| DIFI certify (1.2.1) | **PASS**: 2/2 context, 4/4 data, 1/1 version compliant (sc16 and sc12); its `--create-iq-recording` SigMF file holds the samples exactly |
| DIFI Lua | decodes every packet, every context field right |
| VITA 49.2 Lua, tshark `vrt` | right |
| libvrt | data + context right; **version packet refused** "reserved bits set" (libvrt implements VITA 49.0, which reserves the CIF1 enable and TSF-in-context use DIFI's version packet relies on) |
| vita49-rs | every packet right, byte-identical re-serialisation, version packet's CIF1 decoded |
| vrtigo | every packet parses, context fields right |
| SoapyVITA49 | dump: class ID, every context field right; version packet "context did not decode"; `readStream`: samples exact, time from UTC |
| gr-difi | 1424 of 1424 samples, timestamps right, version packet recognised and ignored; **components byte-swapped** (host-order reading: gr-difi's departure from every other DIFI implementation, see below) |

## Tool limitations found (not followed by this package)

- gr-difi (330dd7f) moves 16-bit sample components in host byte order both ways: its source unpacks them with
  `memcpy` into `int16_t` (lib/difi_source_cpp_impl.h `unpack_16`) and its sink packs them the same way
  (lib/difi_sink_cpp_impl.cc `pack_T`), so two gr-difi blocks agree with each other and put little-endian samples on
  the wire on x86. Everything else on the DIFI side reads and writes big-endian: the consortium's own certification
  tools (DIFI-Certification `certify_sink.py` packs 16-bit as `>i2` and 12-bit MSB first, `certify_source.py` unpacks
  `>i2`, DIFI_101_Tutorial.md does both), and libvrt, vita49-rs, vrtigo, SoapyVITA49 and the Wireshark dissectors
  agree for VRT. The consortium's example captures (Example1-3, and the gr-difi capture in the dissector's tests) are
  8-bit or 12-bit, where gr-difi either has no byte order to get wrong (8-bit) or no support (12-bit), which is how a
  gr-difi-to-gr-difi link with 8-bit hardware captures never shows the swap. Settled by that consensus (the standards
  were not consulted): big-endian is the format and this package writes nothing else; a gr-difi receiver of 16-bit
  data from any other DIFI source needs a byte swap on its side (measured: scripts in the interop rig feed the same
  64 samples both ways; gr-difi reproduces them exactly only when they are sent little-endian).
- DIFI-Certification raises an exception on a well-formed non-DIFI context packet instead of reporting it
  noncompliant. Its context construct reads the reference level from [31:16] of its word and the gain stages in the
  reverse order (marked TODO in its source); libvrt, Wireshark, gr-difi and this package use [15:0] (VITA's layout).
  Our DIFI packets carry reference level 0 and gain 0, so the order makes no difference to its verdict.
- vrt-rs parses IF and extension context packets without a stream ID (extension data is read right).
- SoapyVITA49 does not use the IF band offset: a client tunes to the RF reference, so a stream whose band is offset
  from the RF reference (a DDC channel) appears off-centre by that offset.
- Extension context (type 5) is not a home for an opaque application payload in practice: vrtigo refuses such a
  packet ("fields not supported by this implementation") and the VITA 49.2 Lua dissector walks its words as CIF
  enables; both read a context payload as CIF0 and fields, and CIF0 has no opaque block. This package therefore
  packs application words as extension data (type 3), which all of the tools above pass through (settled by tool
  consensus, standard not consulted).
- vtivrt implements VTI's instrument framing over TCP; it is not a general reader.

## This package's own departures

- `codec.parse` refuses anything `VrtStream` does not send (class ID, other TSI/TSF, fields it does not decode), on
  purpose; `read.read` is the tolerant reader for packets from other sources. It decodes the DIFI-Certification
  example captures (8-bit and 12-bit, data + context + version), the plain packets and the DIFI packets.
