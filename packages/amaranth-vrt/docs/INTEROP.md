# amaranth-vrt against other VITA 49 tools

What each third-party VITA 49 / DIFI tool makes of the packets this package builds, checked 25 Dec 2026 by feeding the
same packets to every tool (raw UDP payloads, pcaps, live UDP where the tool only listens). "Ours" below means the
plain packets (`codec.pack_data` / `pack_context` / `pack_ext_context`, which are what `VrtStream` sends); "DIFI"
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

| Tool | IF data sc16 | sc16 `PFMT_LE` | sc12 | IF context | TSI 1 (UTC) | Extension context |
|---|---|---|---|---|---|---|
| tshark `vrt` | header + timestamps, payload as bytes | as sc16 (bit 12 shown raw) | as sc16 | every field right; repeat count and vector size shown as stored (0 = 1) | right | header only |
| VITA 49.2 Lua | right | right | right | right | right | header right; application words walked as CIF words (tool assumption) |
| DIFI Lua | ignored (not DIFI) | ignored | ignored | ignored | ignored | ignored |
| DIFI certify | data parse assumes the DIFI prologue | | | **raises** "Packet size 60 does not match expected size 108" (stops the run instead of reporting noncompliance) | | |
| gr-difi | reads the payload from byte 28 (DIFI prologue): first 2 samples lost, timestamps garbage; **reads 16-bit components in host order** | samples exact apart from the 2 lost (host order = little-endian on x86) | not supported | behaviour 0 throws (size not 108); 1/2 pass data; 3 drops all | garbage (as data) | |
| SoapyVITA49 dump | header + timestamps | not flagged | "ci12 link-efficient" | RF, rate, gain, format right; **IF band offset not reported** | right, UTC sanity check | "context did not decode" |
| SoapyVITA49 `readStream` (CS16) | samples exact, time from the counter | **samples byte-swapped** (the module warns: "try data_endian=little") | right (the 12-bit values, i.e. the sample with its low 4 bits cleared) | rate, frequency, gain picked up | samples exact, time in ns from UTC | |
| libvrt | right | **refused**: "reserved bits set" (bit 12) | right | every field right | right | right |
| vita49-rs | right, byte-identical re-serialisation | right | right | every field right (raw) | right | right |
| vrt-rs | right | right | right | **stream ID read as the timestamp** (tool bug: it treats context packets as SID-less) | as context | as context |
| vrtigo | right | right | right | right | right | refused unless the application payload parses as CIF words (tool assumption) |
| vtivrt | framed; no CIF decode; TSF 1 timestamp read as 0 (honours picoseconds only); payload as int32 words | | | raw words | | |

The packet count: the VITA 49.2 Lua dissector and DIFI's checker track the 4-bit count per (packet type, stream ID),
as the published descriptions require, and flag a "packet count gap" on every interleaved stream, because `VrtStream`
keeps one counter over all its packets (VRT_NOTES section 1). The other tools do not check it.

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
| gr-difi | 1424 of 1424 samples, timestamps right, version packet recognised and ignored; **components byte-swapped** (host-order reading, the same limitation as above). `difi.pack_data(..., big_endian=False)` writes the order it expects |

## Tool limitations found (not followed by this package)

- gr-difi reads 16-bit sample components in host byte order (memcpy, little-endian on x86) and does not normalise;
  DIFI's own checker and VITA read them big-endian. `difi.pack_data(big_endian=False)` exists for a gr-difi receiver
  and says nothing in the packet; prefer fixing the receiver.
- DIFI-Certification raises an exception on a well-formed non-DIFI context packet instead of reporting it
  noncompliant. Its context construct reads the reference level from [31:16] of its word and the gain stages in the
  reverse order (marked TODO in its source); libvrt, Wireshark, gr-difi and this package use [15:0] (VITA's layout).
  Our DIFI packets carry reference level 0 and gain 0, so the order makes no difference to its verdict.
- vrt-rs parses IF and extension context packets without a stream ID.
- SoapyVITA49 does not use the IF band offset: a client tunes to the RF reference, so a stream whose band is offset
  from the RF reference (a DDC channel) appears off-centre by that offset.
- The VITA 49.2 Lua dissector and vrtigo read an extension context packet's payload as CIF words; extension context
  payloads are application-defined.
- vtivrt implements VTI's instrument framing over TCP; it is not a general reader.

## This package's own departures

- One packet counter over every stream and packet type (VRT_NOTES section 1, section 7): flagged by the per-stream
  checkers. A per-stream counter is an open option.
- `PFMT_LE` (bit 12 of the payload format) is a reserved bit used for little-endian components, off by default;
  libvrt refuses it, SoapySDR byte-swaps (it warns and has a `data_endian=little` argument).
- `codec.parse` refuses anything `VrtStream` does not send (class ID, other TSI/TSF, fields it does not decode), on
  purpose; `read.read` is the tolerant reader for packets from other sources. It decodes the DIFI-Certification
  example captures (8-bit and 12-bit, data + context + version), the plain packets and the DIFI packets.
