# LoRa PHY: the specification this package was written from

This is the first half of a clean-room pass (25 Dec 2026). This document and the author's recordings (not published: tests/vectors/README.md) were
everything the implementer of this package was given. The implementer did not open the author's earlier, unpublished
LoRa code (written with GPL references open), nor gr-lora_sdr, rpp0/gr-lora, the Meshtastic firmware and protobufs,
gr-lora-samples, RadioLib or any SX126x driver source. The equivalence check against the earlier code (section 12)
was run by someone other than the implementer, as a black box (inputs in, bytes out).

Method: specification first; implementation written from the specification only; black-box pair test against the
earlier code; every refinement traced to a failing test row, not to reading code.

Notation: N = 2^SF chips per symbol. "Chirp id" k in 0..N-1 = the cyclic shift a symbol carries (the FFT bin it
lands on after dechirping, with the receiver aligned). Bit 0 = least significant. A nibble is 4 bits. Byte order of
multi-byte air fields is stated per table. Each fact carries a source tag:

- **[D]** stated in a public document (section 1.1 names which, by section or page);
- **[C]** settled by the author's earlier unpublished code (written in December 2026 with GPL references open) AND checked against
  real air frames (named); given here as a fact, never as code;
- **[C*]** from the earlier code, checked only by round trip through its own encoder/decoder or against GPL-licensed
  captures we are replacing: treat as a strong hypothesis;
- **[O]** OPEN: not settled; section 11 lists candidates and the test that settles it.

## 0. Contents

1. Provenance
2. Parameters
3. Waveform and frame timing
4. Bit chain (transmit order)
5. Long interleaving (LR11x0 / SX128x nodes)
6. Worked examples
7. Receive algorithm outline
8. Transmit side
9. Meshtastic air frame
10. MeshCore air frame
11. OPEN facts
12. Test vectors and the equivalence check
13. What the implementer still decides
14. Host requirements
15. Interop evidence

## 1. Provenance

### 1.1 Documents read

| Document | Where from (fetched 25 Dec 2026) | Used for |
|---|---|---|
| Semtech SX1276/77/78/79 datasheet, Rev. 4, March 2015 (`Semtech-SX1276-77-78-79-DS-rev4.pdf`) | https://cdn-shop.adafruit.com/product-files/3179/sx1276_77_78_79.pdf (Semtech's own URL now redirects to a search page) | 4.1.1.2 SF table, 4.1.1.3 CR table, 4.1.1.5 symbol rate Rs = BW / 2^SF, 4.1.1.6 packet structure (preamble, explicit/implicit header, header always CR 4/8 with its own CRC, CRC-on rules, LowDataRateOptimize "mandated when the symbol duration exceeds 16 ms"), 4.1.1.7 time on air (T_preamble = (n_preamble + 4.25) T_sym and the n_payload formula), register table RegSyncWord 0x39 default 0x12 |
| Semtech AN1200.22 "LoRa Modulation Basics", Revision 2, May 2015 (`Semtech-AN1200.22-LoRa-Modulation-Basics.pdf`) | https://www.stderr.nl/static/files/Hardware/Electronics/LoRa/AN1200.22.pdf (mirror; Semtech copy unreachable) | chirp spread spectrum principle, SF / BW / CR definitions, processing gain; nothing at bit level |
| Patent EP2763321 A1 "Low power long range transmitter" (Seller, Sornin; Semtech) (`patent-EP2763321A1.txt`, HTML text) | https://patents.google.com/patent/EP2763321A1/en | Gray indexing of symbols; Hamming (8,4) parity-extended, shortened (6,4)/(7,4), plain parity 4/5; diagonal interleaver spanning SF codewords and (4+CR) symbols; reduced modulation set (header, robustness); frame = preamble, two frame-synchronisation symbols (modulated chirps), frequency-synchronisation symbols = conjugate (down) chirps, header with its own CRC, payload |
| Patent US7791415 B2 "Fractional-N synthesized chirp generator" (`patent-US7791415B2.txt`) | https://patents.google.com/patent/US7791415B2/en | chirp generation only (background; no bit-level facts) |
| Knight & Seeber, "Decoding LoRa: Realizing a Modern LPWAN with SDR", GRCon 2016 paper (`Knight-Seeber-Decoding-LoRa-GRCon2016.pdf`) | https://pubs.gnuradio.org/index.php/grcon/article/download/8/7 | section 2 (dechirp + FFT, SFD down-chirps, overlapping FFTs only to frame the SFD), 3.1 Gray indexing is the INVERSE Gray at TX, 3.2 whitening XOR, 3.3 diagonal interleaver "with the most significant two bits reversed", 3.4 Hamming with non-standard bit order; it states the interleaver/whitening were found by blind analysis |
| Robyns, Quax, Lamotte, Thenaers, "A Multi-Channel Software Decoder for the LoRa Modulation Scheme", IoTBDS 2018 pp. 41-51 (paper only; its code was NOT opened) (`Robyns-2018-Multi-Channel-LoRa-Decoder.pdf`) | https://www.scitepress.org/Papers/2018/66684/66684.pdf | 2.1 symbol = Gray^-1(i) time shift, demod = Gray(argmax FFT(x . conj(base))); 2.2 interleaving matrix SF x (4+CR), diagonal "upwards in practice, in contrast to the patent"; reduced-rate mode drops two rows (SF-2) and the LSBs; header always reduced rate; 2.3 "9-bit LFSR" whitening (citing the SX1276 FSK section: see O-list, conflict); 2.4 frame fields incl. two conjugate base chirps plus a quarter chirp; 2.4.1 header = 5 codewords of 8 bits in an (SF-2) x 8 block at SF 7, order Length byte, CR+CRC nibble, checksum high nibble, low nibble, only 5 checksum LSBs used |
| Tapparel, Afisiadis, Mayoraz, Balatsoukas-Stimming, Burg, "An Open-Source LoRa Physical Layer Prototype on GNU Radio", 2020 (arXiv 2002.08208; paper only) (`Tapparel-2020-Open-Source-LoRa-PHY.pdf`) | https://arxiv.org/pdf/2002.08208 | II.B: whitening first in the TX chain, CR 4/5 = even parity over the whitened nibble, 4/6 punctured (7,4), 4/8 extended (7,4); diagonal interleaver; reverse Gray mapping; II.C: preamble default 8 (6..65535), two network-identifier symbols, 2.25 down-chirps, header, payload + optional CRC-16, payload max 255 bytes; III: STO/CFO estimation outline |
| Meshtastic documentation: "Mesh Broadcast Algorithm", "Radio Settings", "Encryption", "LoRa configuration" (`meshtastic-docs-*-20261225.txt`) | https://meshtastic.org/docs/overview/mesh-algo/ , .../radio-settings/ , .../encryption/ , https://meshtastic.org/docs/configuration/radio/lora/ | 16-byte packet header table (offsets, little-endian), flag bits, sync word 0x2B, preamble 16 below 1 GHz, preset table (SF/CR/BW), AES-CTR with the channel PSK, default PSK "AQ==", AEAD option (AES-CCM, 12-byte tag, firmware 2.8.1+), slot rule "hash of the primary channel's name" |
| MeshCore documentation, `docs/packet_format.md`, `payloads.md`, `radio_presets.md`, `number_allocations.md` at meshcore-dev/MeshCore 0ec9083 (`meshcore-docs-*-0ec9083.md`) | https://github.com/meshcore-dev/MeshCore/tree/main/docs | packet format table, header bit fields, route / payload types, path_length encoding, preset list format |

Not obtained: Vangelista, "Frequency Shift Chirp Modulation: The LoRa Modulation", IEEE Signal Processing Letters 24(12), 2017 (IEEE paywall; the university repository refused). Its content (FSCM model, FFT-based optimum demodulator) is covered by Robyns 2.1 and Tapparel II.

### 1.2 The author's own sources (allowed to the spec writer only: a clean room bars the implementer, not the spec writer)

Read by the spec writer: the earlier unpublished LoRa model, its notes and its logs. Facts taken from them are
tagged [C] / [C*] and are written here as equations, tables and worked examples, never as code or code structure.
That earlier code was itself written with gr-lora_sdr (GPL-3), rpp0/gr-lora and the Meshtastic firmware open, so a
[C] fact is a fact about the air interface (each checked against real frames: RN2483 captures in 2016-era
gr-lora-samples and, for this spec, our own recordings of a Seeed T1000-E and of an SDR transmitter), not an
expression of their code. The spec writer did not open the GPL trees.

Worked examples (section 6) were generated by running the earlier encoder; they are numbers, the implementer
reproduces them from the rules in section 4.

## 2. Parameters

| Parameter | Values | Source |
|---|---|---|
| SF | 7..12 (SF 6 implicit-header only on SX127x: out of scope) | [D] SX1276 4.1.1.2, 4.1.1.6 |
| N | 2^SF chips per symbol | [D] SX1276 4.1.1.2 |
| BW | 62.5, 125, 250, 500 kHz used here (SX127x also 7.8..41.7 kHz) | [D] SX1276 4.1.1.4 |
| Chip rate | = BW (one chip per second per Hz) | [D] SX1276 4.1.1.5 |
| Symbol time | T_sym = N / BW (SF7/62.5 kHz 2.048 ms; SF11/250 kHz 8.192 ms; SF12/125 kHz 32.768 ms) | [D] SX1276 4.1.1.5 |
| CR | 1..4 = 4/5, 4/6, 4/7, 4/8 (codeword 4+CR bits) | [D] SX1276 4.1.1.3 |
| Header | explicit (default) or implicit | [D] SX1276 4.1.1.6 |
| CRC | optional CRC-16 on the payload; explicit mode: the TX's flag rides in the header | [D] SX1276 4.1.1.6 |
| Payload length | 1..255 bytes | [D] SX1276 4.1.1.7, Tapparel II.C |
| Preamble | n_preamble programmed up-chirps (6..65535); Meshtastic 16, SX127x default 12 (datasheet text), Tapparel says default 8 | [D] |
| Sync word | one byte; SX127x default 0x12 ("private"), 0x34 LoRaWAN, 0x2B Meshtastic, MeshCore 0x12 | [D] SX1276 RegSyncWord; Meshtastic docs; [C] 0x34 RN2483, 0x12 MeshCore (a T1000-E's advert) |
| LDRO | on when T_sym > 16 ms (automatic in Meshtastic: (2^SF / BW_kHz) >= 16); must match TX and RX | [D] SX1276 4.1.1.6 "mandated when the symbol duration exceeds 16 ms"; Meshtastic rule [C*] (from the earlier notes). No standard SF/BW pair lands on exactly 16 ms, so > vs >= never differs: SF11/125, SF12/125, SF12/250(16.4 ms), SF10/62.5 (16.4 ms) and above are LDRO-on |

## 3. Waveform and frame timing

### 3.1 Chirp (symbol) definition [C, checked on real frames; principle D: Robyns 2.1, EP2763321]

At one sample per chip, time t = 0..N-1 (chips), an up-chirp with id k has instantaneous frequency
f(t) = ((k + t) mod N) / N x BW - BW/2. That is, it starts at (k/N - 1/2) BW, rises linearly at BW^2/N per second
(BW per symbol) and wraps from +BW/2 to -BW/2 once, at t = N - k. Phase (continuous within the symbol, radians):

    phi(t) = 2 pi ( t^2 / (2N) + (k/N - 1/2) t ) - 2 pi (t - (N - k)) for t >= N - k, else without the last term

(the wrap term keeps the phase continuous while the frequency jumps down by BW). Each symbol starts at phase 0 (the
receiver must not rely on phase continuity across symbols). A down-chirp is the complex conjugate of the id-0 up-chirp.
At os samples per chip, evaluate at t = n / os.

Demodulation of one aligned symbol: multiply by the conjugate of the id-0 up-chirp (a down-chirp) and take the N-point
FFT (at one sample per chip); the peak bin is k. [D] Robyns eq. (2), Knight section 2.

### 3.2 Frame [D for the structure; C for the ids and the quarter]

| Part | Length (symbols) | Content |
|---|---|---|
| Preamble | n_preamble | up-chirps id 0 |
| Sync (network identifier) | 2 | up-chirps with ids s1, s2 from the sync word (3.3) |
| SFD | 2.25 | two full down-chirps, then the first N/4 chips of a down-chirp [C: the earlier modulator; the T1000-E vectors decode with the payload grid exactly 2.25 symbols after the second sync chirp] |
| Payload | n_payload | header block first (explicit mode), then data (section 4) |

[D] SX1276 4.1.1.7: T_preamble = (n_preamble + 4.25) T_sym, the 4.25 = 2 sync + 2.25 SFD (Robyns 2.4, Tapparel II.C
"two and a quarter" down-chirps). Total T_packet = T_preamble + n_payload x T_sym.

### 3.3 Sync word to chirp ids [C: RN2483 0x34 -> 24, 32; Meshtastic SX127x-form 0x2B -> 16, 88 (recordings of an SDR transmitter, not shipped); LR11x0 0x2B -> 16, -40 (T1000-E recordings)]

s1 = 8 x (sync >> 4), s2 = 8 x (sync & 0xF), both mod N. ("SX127x form", unsigned nibbles.)

LR11x0 nodes send the nibbles as signed 4-bit numbers (nibble >= 8 means nibble - 16): 0x2B -> s1 = 8 x 2 = 16,
s2 = 8 x (11 - 16) = -40 = N - 40 (2008 at SF11). At SF 7 the two forms coincide (-40 mod 128 = 88). An SX127x
receiver of the "wrong" form drops the frame; this package's receiver does not check sync ids at all (it logs them).
Patent EP2763321 suggests values like 4 and N-4; Tapparel quotes {x, N-x} and {x, x} from other papers: neither
matches the observed 8 x nibble rule, which wins.

| Sync | SX127x form (s1, s2) | LR11x0 form (SF >= 8) |
|---|---|---|
| 0x12 | 8, 16 | 8, 16 |
| 0x34 | 24, 32 | 24, 32 |
| 0x2B | 16, 88 | 16, N - 40 |

### 3.4 Payload symbol count [D] SX1276 4.1.1.7, with the long-interleaving variant [C]

Block interleaving (every SX127x frame, and LR11x0 frames with CR 4/7):

    n_payload = 8 + max( ceil( (8 PL - 4 SF + 28 + 16 CRC - 20 IH) / (4 (SF - 2 DE)) ) x (CR + 4), 0 )

PL bytes, CRC 1/0, IH 1 = implicit, DE 1 = LDRO on. Equivalent nibble form [C]: nibbles = 2 PL + 4 CRC + 5 (1 - IH);
the header block carries SF - 2 of them; rest = max(nibbles - (SF - 2), 0); n_payload = 8 + ceil(rest / (SF - 2 DE))
x (4 + CR). Long interleaving: section 5.3.

Examples: Meshtastic LongFast text of 42 bytes, CR 4/5 block = 48 symbols; long-interleaved (T1000-E) = 47
[C: the recordings]. The SDR-transmitted frame of 46 bytes, CR 4/5 block = 53 [C: the recordings].

## 4. Bit chain (transmit order)

    payload bytes -> whiten -> nibbles (low nibble first) ++ CRC nibbles (not whitened)
    explicit header: 5 nibbles in front
    -> Hamming (4, 4+CR) per nibble: header block at 4/8, the rest at CR
    -> diagonal interleaver per block -> (reduced-rate symbols: header block and LDRO)
    -> inverse Gray -> + 1 mod N -> chirp id

### 4.1 Whitening [C, checked on real frames; documents conflict, see O-W]

The payload bytes (only them: not the header nibbles, not the CRC) are XORed byte for byte with a fixed sequence
W[0], W[1], ... (byte i with W[i]). W is an 8-bit Fibonacci LFSR, polynomial x^8 + x^6 + x^5 + x^4 + 1, seed 0xFF,
one shift per byte: W[0] = 0xFF and W[i+1] = ((W[i] << 1) | (b7 ^ b5 ^ b4 ^ b3)) & 0xFF where b = bits of W[i].
Period 255. First 32 values:

    ff fe fc f8 f0 e1 c2 85 0b 17 2f 5e bc 78 f1 e3 c6 8d 1a 34 68 d0 a0 40 80 01 02 04 08 11 23 47

values 248..254: `09 13 27 4f 9f 3f 7f`; W[255] = W[0]. After whitening, each byte becomes two nibbles, LOW nibble
first. [D] Tapparel II.B: whitening is the first block (the 4/5 parity is computed over the whitened nibble).
Robyns 2.3 instead says "9-bit LFSR", citing the SX1276 datasheet's FSK-mode whitening (PN9), which is a different
modem: the 8-bit sequence is what decodes every real frame.

### 4.2 Payload CRC [C, checked on real frames]

CRC-16, polynomial 0x1021, initial value 0x0000, MSB-first (non-reflected), no final XOR, computed over all payload
bytes except the LAST TWO; the transmitted value is that CRC XOR (p[L-2] << 8) XOR p[L-1] (the last two payload bytes
as a big-endian word). Check value of the plain CRC over ASCII "123456789" = 0x31C3. Payloads shorter than 2 bytes:
the missing bytes count as zero, so a 1-byte payload sends p[0] [C*: checked only on GPL-licensed RN2483 captures,
see O-S]. The 16-bit value is sent as 4 nibbles, least significant nibble first, NOT whitened, after the payload
nibbles. Example: payload 0x48 0x69 ("Hi") -> CRC 0x4869 (CRC over zero bytes is 0) -> nibbles 9, 6, 8, 4.
[D] SX1276 4.1.1.6 / Tapparel II.C: an optional 16-bit CRC of the payload exists; the polynomial and XOR rule are not
in any document read.

### 4.3 Explicit header [D structure: Robyns 2.4.1, SX1276; C values, checked on real frames]

Five nibbles, in this order:

| Nibble | Content |
|---|---|
| h0 | length >> 4 |
| h1 | length & 0xF |
| h2 | (CR field << 1) \| CRC flag; CR field 1..4 = 4/5..4/8 (5, 6, 7 = long interleaving, section 5) |
| h3 | checksum bit c4 (in bit 0; bits 3..1 zero) |
| h4 | checksum bits c3 c2 c1 c0 (c3 in bit 3) |

Checksum bits (x_i = bit i of nibble x, XOR):

| bit | equation |
|---|---|
| c4 | h0_3 ^ h0_2 ^ h0_1 ^ h0_0 |
| c3 | h0_3 ^ h1_3 ^ h1_2 ^ h1_1 ^ h2_0 |
| c2 | h0_2 ^ h1_3 ^ h1_0 ^ h2_3 ^ h2_1 |
| c1 | h0_1 ^ h1_2 ^ h1_0 ^ h2_2 ^ h2_1 ^ h2_0 |
| c0 | h0_0 ^ h1_1 ^ h2_3 ^ h2_2 ^ h2_1 ^ h2_0 |

Robyns: "only the 5 LSBs of the checksum byte appear to be used" (matches: h3 carries one bit). Examples:

| length, CR field, CRC | h0..h4 |
|---|---|
| 2, 1, on | 0, 2, 3, 0, 5 |
| 42, 1, on | 2, 10, 3, 1, 11 |
| 46, 1, on | 2, 14, 3, 1, 1 |
| 1, 4, on | 0, 1, 9, 0, 8 |
| 255, 4, off | 15, 15, 8, 0, 3 |

A receiver accepts the header when the checksum matches, length > 0 and the CR field is 1..4 (or 5..7 with long
interleaving support). Implicit mode: no header nibbles; length / CR / CRC are configured.

### 4.4 Nibble stream and blocks [C]

Stream = header nibbles (explicit) ++ whitened payload nibbles ++ CRC nibbles. It is cut into blocks:

- the FIRST block (the "header block", present in both modes) takes SF - 2 nibbles, is coded at 4/8 and sent as 8
  reduced-rate symbols [D: SX1276 "header transmitted with 4/8"; Robyns "header always reduced rate"; that the first
  block also carries payload nibbles when SF > 7 is D: Robyns 2.4.1 "remaining bits used for the payload"];
- every following block takes SF - 2 DE nibbles (DE = LDRO), is coded at the frame's CR and sent as 4 + CR symbols
  (reduced-rate when LDRO is on);
- the last block is padded with zero nibbles. (Padding nibbles are coded like data.)

At SF 7 the header block holds exactly the 5 header nibbles; at SF 11 it holds the header and the first 4 payload
nibbles.

### 4.5 Hamming codes [D families: EP2763321, Tapparel II.B; C bit order, checked on real frames]

A nibble d with bits d0 (LSB) .. d3 maps to a codeword of 4 + CR bits written MSB first as
d0 d1 d2 d3 p0 [p1 [p2 [p3]]] (so d0 is the codeword's most significant bit), with

| CR | parity bits |
|---|---|
| 4/5 | p0 = d0 ^ d1 ^ d2 ^ d3 (even parity) |
| 4/6 | p0 = d0^d1^d2, p1 = d1^d2^d3 |
| 4/7 | p0, p1 as 4/6, p2 = d0^d1^d3 |
| 4/8 | p0, p1, p2 as 4/7, p3 = d0^d2^d3 |

Codebook (nibble: 4/5 4/6 4/7 4/8 as bit strings, leftmost = MSB = d0):

| n | 4/5 | 4/6 | 4/7 | 4/8 |
|---|---|---|---|---|
| 0 | 00000 | 000000 | 0000000 | 00000000 |
| 1 | 10001 | 100010 | 1000101 | 10001011 |
| 2 | 01001 | 010011 | 0100111 | 01001110 |
| 3 | 11000 | 110001 | 1100010 | 11000101 |
| 4 | 00101 | 001011 | 0010110 | 00101101 |
| 5 | 10100 | 101001 | 1010011 | 10100110 |
| 6 | 01100 | 011000 | 0110001 | 01100011 |
| 7 | 11101 | 111010 | 1110100 | 11101000 |
| 8 | 00011 | 000101 | 0001011 | 00010111 |
| 9 | 10010 | 100111 | 1001110 | 10011100 |
| 10 | 01010 | 010110 | 0101100 | 01011001 |
| 11 | 11011 | 110100 | 1101001 | 11010010 |
| 12 | 00110 | 001110 | 0011101 | 00111010 |
| 13 | 10111 | 101100 | 1011000 | 10110001 |
| 14 | 01111 | 011101 | 0111010 | 01110100 |
| 15 | 11110 | 111111 | 1111111 | 11111111 |

4/7 and 4/8 can correct one bit error per codeword (minimum distance 3 / 4); 4/5 and 4/6 detect only. Decoding policy
(hard nearest-codeword, soft, erasures) is the implementer's choice (section 13).

### 4.6 Diagonal interleaver [D principle: EP2763321, Robyns 2.2, Knight 3.3; C exact index rule, checked on real frames]

A block of R = sf_app codewords (sf_app = SF - 2 for the header block and under LDRO, else SF), each of
L = 4 + cr bits (cr = 4 for the header block), becomes L symbol values of sf_app bits each. Index the codewords
r = 0..R-1 (stream order) and their bits by position c = 0..L-1 counted from the codeword's MSB (c = 0 is d0).
Symbol value i (i = 0..L-1, in transmit order) has, in its bit position (sf_app - 1 - j) for j = 0..R-1 (j = 0 is
the value's MSB), the bit at position c = i of codeword r = (i - j - 1) mod R.

Equivalently: symbol i is built from bit column i of the codeword matrix, read along a diagonal that starts at
codeword (i - 1) mod R for the value's MSB and steps backwards through the codewords for lower bits. (Knight's
"most significant two bits reversed" and Robyns' "upwards in practice" describe this same matrix seen from different
corners; the index rule above is the one that decodes real frames.) De-interleaving inverts it: codeword r, bit
position c, is bit (sf_app - 1 - ((c - r - 1) mod R)) of symbol value c.

### 4.7 Reduced-rate symbols (header block, LDRO) [D principle: EP2763321 "reduced set", Robyns "top two rows discarded"; C exact mapping, checked on real frames]

A reduced-rate symbol carries sf_app = SF - 2 bits x. Before the Gray step it becomes the SF-bit value
v = 4 x + 2 p, p = parity (popcount mod 2) of x. Effect: inverse Gray of v is exactly 4 x inverse Gray(x), so after
the + 1 of 4.8 the chirp id is always 4 m + 1, and a +-1 bin demodulation error rounds away. Receive side: from the
chirp id k compute v' = (k - 1) mod N, then x' = ((v' + 2) >> 2) mod (N / 4), then Gray(x').

Example: x = 0..7 -> v = 0, 6, 10, 12, 18, 20, 24, 30 -> inverse Gray 0, 4, 12, 8, 28, 24, 16, 20.

### 4.8 Gray mapping and the +1 [D: Knight 3.1 (TX applies the INVERSE Gray), Tapparel II.B4 "reverse Gray"; C the +1, checked on real frames]

Transmit: chirp id = (inverseGray(v) + 1) mod N, where Gray(x) = x ^ (x >> 1) and inverseGray is its inverse
(inverseGray(v) = v ^ (v >> 1) ^ (v >> 2) ^ ...). Receive: v = Gray((k - 1) mod N) for full-rate symbols, and as in
4.7 for reduced-rate symbols. inverseGray(0..15) = 0 1 3 2 7 6 4 5 15 14 12 13 8 9 11 10.

## 5. Long interleaving (LR11x0 / SX128x nodes) [C, measured on air from known-plaintext T1000-E frames for CR field 5]

Meshtastic nodes on LR1110/LR1121 and SX128x radios send long-interleaved payloads for every CR except 4/7 (from the earlier notes; [C*]). No public document read describes the layout; it was measured
bit by bit from 25 known-plaintext frames (21 Dec 2026, the T1000-E recordings are of those frames' kind).

### 5.1 Signalling

Header CR field 5, 6, 7 = long interleaving at 4/5, 4/6, 4/8 (field 5 measured; 6 and 7 [C*], see O-LI). The header
block is unchanged (5 header nibbles + SF - 7 payload nibbles, 4/8, 8 reduced-rate symbols, diagonal interleaver).

### 5.2 Layout of the rest

1. Whitening RESTARTS: the first payload nibbles inside the header block are whitened from the start of W as usual
   (nibble j uses the low nibble of W[j/2] for even j, the high nibble for odd j); the first long-interleaved nibble
   uses W from the start again (nibble j' = 0, 1, ... counted from there). The CRC nibbles are not whitened.
2. The R remaining nibbles (payload rest + 4 CRC nibbles) are Hamming-coded at the frame's CR (codeword bits in the
   order of 4.5: d0 d1 d2 d3 then parity, c = 0 first).
3. Write the codewords as rows, read by columns: bit c of nibble n goes to stream position R x c + n.
4. Pack the stream into symbols LSB first, SF bits per symbol (no LDRO; LDRO: O-LI), the last symbol zero-padded.
5. Gray step and +1 as 4.8 (full-rate).

### 5.3 Symbol count

n_payload = 8 + ceil(R x (4 + CR) / bits_per_symbol), with R = 2 PL + 4 CRC + 5 (1 - IH) - (SF - 2) and
bits_per_symbol = SF (no LDRO). LI frames are 0 or 1 symbols shorter than block-interleaved ones (42 bytes SF11 4/5:
47 vs 48 [C: the recordings]). Under LDRO the count depends on O-LI: for a 42-byte frame

| | 4/5 | 4/6 | 4/8 |
|---|---|---|---|
| SF11 reduced (SF-2 bits) / full (SF bits) / block | 55 / 47 / 58 | 64 / 54 / 68 | 83 / 70 / 88 |
| SF12 reduced / full / block | 50 / 43 / 53 | 58 / 50 / 62 | 75 / 64 / 80 |

## 6. Worked examples [generated with the earlier encoder; the implementer must reproduce them]

### 6.1 SF 7, BW 125 kHz, CR 4/5, CRC on, explicit, payload 48 69 ("Hi")

| Step | Value |
|---|---|
| whitened bytes | b7 97 (0x48 ^ 0xFF, 0x69 ^ 0xFE) |
| header nibbles | 0 2 3 0 5 |
| payload nibbles (low first) | 7 11 7 9 |
| CRC 0x4869 nibbles | 9 6 8 4 |
| block 0 (header, 5 nibbles, 4/8) codewords | 00000000 01001110 11000101 00000000 10100110 |
| block 0 inverse Gray of the reduced values -> ids | 96 8 28 0 28 108 56 4 -> 97 9 29 1 29 109 57 5 |
| block 0 values after the 4.7 reduction (7 bits) | 1010000 0001100 0010010 0000000 0010010 1011010 0100100 0000110 |
| block 1 nibbles (7, 4/5) | 7 11 7 9 9 6 8 |
| block 1 codewords | 11101 11011 11101 10010 10010 01100 00011 |
| block 1 interleaver values (7 bits) | 0011111 1010011 0101001 0101011 0111100 |
| block 1 inverse Gray -> ids | 21 98 49 50 40 -> 22 99 50 51 41 |
| block 2 nibbles (padded) | 4 0 0 0 0 0 0 |
| block 2 codewords | 00101 00000 00000 00000 00000 00000 00000 |
| block 2 values -> ids | 0000000 0000000 0100000 0000000 0001000 -> 1 1 64 1 16 |
| all 18 payload ids | 97 9 29 1 29 109 57 5 22 99 50 51 41 1 1 64 1 16 |

Frame: 8 preamble id 0, sync ids 8, 16 (0x12), 2.25 down-chirps, then the 18 ids.

### 6.2 SF 8, BW 125 kHz, CR 4/8, CRC on, LDRO forced on, payload 48 69

24 payload ids: 157 69 33 253 73 33 13 1 41 197 225 217 189 69 133 65 1 1 125 1 29 13 1 253 (every id = 4 m + 1:
all blocks are reduced-rate). Header block = 6 nibbles: header 0 2 9 0 7 (length 2, CR field 4, CRC on, checksum
0x07) + the first whitened payload nibble 7; its codewords 00000000 01001110 10011100 00000000 11101000 11101000.
Data blocks: 6 nibbles each (SF - 2 under LDRO), 8 symbols each (4/8): 4 + 4 - 1 = 7 remaining nibbles -> 2 blocks.

### 6.3 SF 11, BW 250 kHz, CR field 5 (long interleaving, 4/5), CRC on, payload 48 69

10 payload ids: 1309 373 193 1853 433 193 133 1 | 962 270 (8 header-block ids, then 2 LI symbols: R = 4 + 4 + 5 - 9
= 4 nibbles, 4 x 5 = 20 bits, 2 symbols of 11 bits).

## 7. Receive algorithm outline [D principles: Knight 2, Robyns 3, Tapparel III, EP2763321; C the earlier receiver's design]

Input: complex baseband centred on the channel. The earlier design runs at 2 samples per chip (fractional timing
needs it: at one sample per chip a fractional misalignment leaves a phase step at the chirp's wrap that a frequency
shift cannot remove); 1 sample per chip works for a first implementation at high SNR.

1. **Detect**: consecutive non-overlapping N-chip windows, dechirp (x . conj(up_0)), N-point FFT magnitude. A preamble
   = K (earlier design: 4) consecutive windows whose peaks agree within +-1 bin (mod N). [D: Knight 2.1; Robyns uses
   Schmidl-Cox autocorrelation instead.]
2. **Regrid**: shift the window grid by the preamble peak bin so the preamble lands on bin 0.
3. **Find the SFD**: step one symbol at a time; the first two consecutive windows whose down-dechirp (x . up_0)
   peak beats the up-dechirp peak are the two full down-chirps. The two windows before them hold the sync ids.
4. **Coarse CFO / STO**: an up-chirp's dechirped peak sits at u = CFO - tau, a down-chirp's at d = CFO + tau (bins;
   tau = timing offset in chips). tau = (d - u)/2, CFO = (u + d)/2, with the N/2 ambiguity of tau resolved by
   |tau| < N/4. Fractional parts from the FFT peak's neighbours (magnitude-ratio interpolation). [D principle:
   Tapparel III, EP2763321 "frequency synchronisation symbols"; C the equations.]
5. **Refine** (earlier design): re-measure the two down-chirps on the corrected grid (residual dCFO + dtau) and the
   8 header-block symbols (residual dCFO - dtau). Because header ids are 4 m + 1, their residual is known modulo
   4 bins, not just its fraction: this removes a failure floor when the coarse estimate is half a bin off.
6. **Payload**: the first payload symbol starts 2.25 symbols after the start of the first down-chirp. Demodulate
   each window (dechirp, derotate by the measured offset, FFT, argmax). Sampling-clock drift: one crystal drives
   carrier and chip clock, so drift = -CFO x BW / f_carrier chips per symbol per bin of CFO; step windows N + drift.
7. **Header**: decode the first 8 symbols (4.7, de-interleave at SF - 2, Hamming 4/8, checksum). Bad header = stop.
   Good header: number of symbols from 3.4 / 5.3, keep demodulating, de-interleave, decode, de-whiten, check CRC.
8. **Quality**: SNR estimate = peak bin power against the mean of the other bins (the earlier definition; any is fine).

## 8. Transmit side [C]

Encode per section 4 (or 5), emit n_preamble id-0 up-chirps, the two sync chirps, 2.25 down-chirps, the payload
chirps, at the wanted sample rate (os samples per chip), constant envelope. LR11x0 receivers need the signed sync form (3.3).

## 9. Meshtastic air frame

PHY [D Meshtastic docs]: explicit header, CRC on, sync word 0x2B, preamble 16 below 1 GHz, LDRO automatic. Presets
[D Radio Settings table]:

| Preset | SF | CR | BW kHz |
|---|---|---|---|
| ShortTurbo | 7 | 4/5 | 500 |
| ShortFast | 7 | 4/5 | 250 |
| ShortSlow | 8 | 4/5 | 250 |
| MediumTurbo | 9 | 4/5 | 500 |
| MediumFast | 9 | 4/5 | 250 |
| MediumSlow | 10 | 4/5 | 250 |
| LongTurbo | 11 | 4/8 | 500 |
| LongFast (default) | 11 | 4/5 | 250 |
| LongModerate | 11 | 4/8 | 125 |
| LongSlow [C*: in the earlier preset table, not on the docs page read] | 12 | 4/8 | 125 |

Frequency slot [D: "hash of the primary channel's name" when channel_num = 0; C the hash]: slot = djb2(name) mod
n_slots, djb2 = h := 5381, h := h x 33 + byte (32-bit unsigned); name = channel name, or the preset's display name
("LongFast") when blank; n_slots = floor((f_end - f_start) / BW); centre = f_start + BW/2 + slot x BW. ANZ: 915.0-928.0
MHz, 52 slots at 250 kHz, LongFast slot 19 (app shows 20) = 919.875 MHz [C: a T1000-E was heard there]. Docs
cross-check: US LongFast slot 20 = 906.875 MHz.

Packet = 16-byte header + payload [D Mesh Broadcast Algorithm table]:

| Offset | Size | Field |
|---|---|---|
| 0x00 | 4 | destination node id, little-endian (0xFFFFFFFF broadcast) |
| 0x04 | 4 | sender node id, little-endian |
| 0x08 | 4 | packet id, little-endian |
| 0x0C | 1 | flags: [2:0] hop limit, [3] want ack, [4] via MQTT, [7:5] hop start |
| 0x0D | 1 | channel hash |
| 0x0E | 1 | next hop |
| 0x0F | 1 | relay node |
| 0x10 | <= 239 | encrypted Data protobuf (+12 bytes tag with PKC or AEAD) |

Example: `ffffffff 78563412 50792d51 c6 e3 00 78 ...` = to broadcast, from
!12345678, id 0x512d7950, hop limit 6, hop start 6, channel hash 0xe3, next hop 0, relay 0x78.

Channel hash [C*]: XOR of the channel name's bytes XOR the XOR of the expanded key's bytes; default channel = 0x08.
Encryption [D: AES-CTR with the channel key, 16 bytes = AES-128, 32 = AES-256; default key "AQ=="]; key expansion
[C*]: "AQ==" (one byte 0x01 = index 1) expands to d4f1bb3a20290759f0bcffabcf4e6901, index n adds n - 1 to the last
byte; nonce [C*] = packet id (u32 LE) | 0 (u32) | sender (u32 LE) | 0 (u32), standard 128-bit big-endian counter.
AEAD (AES-CCM, 12-byte tag, 2.8.1+) [D]: layout of nonce and tag not in the docs read: O-MA. The Data protobuf
schema is out of scope for the PHY.

## 10. MeshCore air frame [D: MeshCore docs packet_format.md]

PHY: sync word 0x12 [C: a recorded advert], explicit header, CRC on. Preset "Australia (Narrow)" 916.575 MHz, SF 7,
BW 62.5 kHz; CR: the docs' example JSON says CR 7, a public map (22 Dec 2026) says CR 8, and a T1000-E's advert
decoded with header CR field 4 (= 4/8) on 22 Dec, while two of its adverts recorded on 25 Dec carry CR field 3
(= 4/7): O-MC. Receivers read CR from the header, so it only matters for TX.

| Field | Size | Content |
|---|---|---|
| header | 1 | [1:0] route type (0 transport-flood, 1 flood, 2 direct, 3 transport-direct), [5:2] payload type, [7:6] payload version (0 = v1: 1-byte hashes, 2-byte MAC) |
| transport codes | 4, route types 0 and 3 only | two uint16 (LE [C]) |
| path_length | 1 | [5:0] hop count, [7:6] hash size - 1 (3 = reserved) |
| path | count x size, <= 64 | hashes |
| payload | <= 184 | per payload type (payloads.md) |

Payload types: 0 REQ, 1 RESPONSE, 2 TXT_MSG, 3 ACK, 4 ADVERT, 5 GRP_TXT, 6 GRP_DATA, 7 ANON_REQ, 8 PATH, 9 TRACE,
10 MULTIPART, 11 CONTROL, 15 RAW_CUSTOM. Examples (a T1000-E, 22 Dec 2026): `12 00 ...` = header 0x12 (route 2 direct, type 4 ADVERT, v1), path_length 0 (zero-hop), advert
payload; and `2e 00 80 ...` = header 0x2e (route 2 direct, type 11 CONTROL, v1), path_length 0, control
flags 0x80 (discover request).

## 11. OPEN facts (8)

| Id | Fact | Candidates / what is known | Settles it |
|---|---|---|---|
| O-LI | LDRO + long interleaving packing; CR fields 6 and 7 never measured | (a) "reduced": SF-2 bits per LI symbol, each sent as 4.7's 4x + 2p; (b) "full": SF bits per symbol, LDRO ignored. Fields 6/7 assumed like 5 (4/6, 4/8 codewords) | a T1000-E on LongModerate / LongSlow (CR field 7, LDRO on) and a custom CR 4/6 config; the symbol count alone tells (table 5.3) |
| O-LW | whitening restart and CRC rule under LDRO + LI | as 5.2 (measured without LDRO only) | same capture |
| O-S | CRC of 0- and 1-byte payloads (missing bytes as zero) | measured only on GPL-licensed RN2483 captures; 25 Dec: two independent implementations (gr-lora_sdr, pyLoRaPHY) transmit 1-byte CRCs this rule accepts, section 15 | one short frame from a commercial radio (length 1) |
| O-IH | implicit header mode | never seen on air here; 25 Dec: gr-lora_sdr matches symbol for symbol both ways, pyLoRaPHY on every data nibble (section 15) | not needed by Meshtastic / MeshCore; settle with an SX127x |
| O-SY | sync-word register forms of SX126x / LR11x0 (two-byte registers) vs the on-air ids | only the on-air ids of 3.3 are known | not needed for RX; needed only to configure a commercial TX |
| O-W | the documents' whitening description (Robyns: 9-bit LFSR) | 4.1 decodes every real frame; the 9-bit claim cites the FSK section | settled for implementation by the recordings; documents stay in conflict |
| O-MC | MeshCore Australia (Narrow) coding rate | docs example CR 7; a public map CR 8; a T1000-E sent 4/8 (22 Dec) and 4/7 (25 Dec) | ask the local mesh / map; RX unaffected |
| O-MA | Meshtastic AEAD (AES-CCM) frame layout | docs: 12-byte tag, 2.8.1+ | outside the PHY; a capture of an AEAD channel |

Items the documents leave silent but the real-frame checks settle (tagged [C] above, no longer open): whitening
polynomial and seed, CRC polynomial / init / XOR rule / nibble order, header checksum equations, Hamming bit order,
interleaver index rule (direction), reduced-rate 4x + 2p mapping, the + 1 offset, sync-word x 8 mapping and LR11x0
signed form, the quarter down-chirp being the first N/4 chips, long interleaving (CR field 5, no LDRO), block interleaving of full SF-row payload blocks from a commercial radio
(O-B, settled 25 Dec by two recordings of a T1000-E's MeshCore adverts: SF7, CR 4/7, 111 bytes, CRC good. Those two recordings
are not in this package, since an advert carries its device's identity; `grlora-sf7-bw62k5-cr47-111b` in tests/vectors has the
same shape from gr-lora_sdr's encoder).

## 12. Test vectors and the equivalence check

The implementer was given excerpts of the author's RTL-SDR recordings, each with a sidecar giving rate, modulation,
header, expected payload bytes and where that expectation came from. They are not published (every frame carries its
sender's identity); `tests/vectors/` holds frames as gr-lora_sdr's encoder sent them, as chirp ids.

The equivalence check (run by someone who was not the implementer): every recording then on hand, the GPL-licensed
RN2483 captures the earlier code had used, and a randomised synthetic set went through both the earlier model and the
new one as black boxes; chirp ids from the encoders and payload bytes + CRC verdict from the decoders were compared.
Result in docs/NOTES.md ("Host pass"). The earlier model and the GPL captures were then deleted. O-S stays open for
a commercial radio.

## 13. What the implementer still decides

- Receiver structure: detection method (FFT peak agreement vs autocorrelation), oversampling (1 or 2 samples per
  chip), fractional timing method, drift tracking, SNR definition, max frames per buffer.
- Hamming decoding policy (hard / soft / erasure); whether to try both LDRO + LI readings on a CRC failure (the old
  model does: it reports which reading decoded).
- Whether to check sync ids (and which forms) or only log them.
- Implicit-header support (O-IH).
- API and bit-exact fixed-point design for gateware (outside this spec; the gateware in this package was a second
  clean-room pass that reused sections 3-5 and 7 unchanged: docs/GATEWARE_NOTES.md).
- File/vector formats beyond the excerpts given.

## 14. Host requirements (added 25 Dec 2026, from the first application)

Written when the first application (an SDR station's band census, listener and transmitter) moved onto this
package. Facts and requirements only, no code; each item says where it came from. The changes made from them are
listed in docs/NOTES.md ("Host pass").

### 14.1 Frame time base [C: the application's logs]

Every log row carries one time per frame: `t` (seconds since the epoch, or since the capture start for
offline tools) and `offset_s` (seconds from the start of the decoded buffer). Both mean **the start of the first
payload symbol**, i.e. the start of the first down-chirp + 2.25 symbols (2.25 N / BW seconds). Seconds come from
chips by dividing by BW.

### 14.2 Logged SNR [C: measured in this pass against synthetic AWGN]

`snr_db` is logged per frame and shown to the operator. Requirement: SNR in the channel
bandwidth (signal power over noise power within BW). On synthetic frames with white Gaussian noise of known in-band
power (SF 7-11, any BW) the reported value must be within 1 dB of the truth from -5 to +5 dB and 1.5 dB at +10 dB, rise monotonically, and
be within 4 dB at +20 dB (receivers lose a little at high SNR to residual timing / frequency error; the earlier
receiver read 16.9 dB at a true 20 dB). Finding: the 2-samples-per-chip folded-power spectrum is not usable for this,
because the dechirped symbol at 2 samples per chip is two gated tones whose gating side lobes spread over every bin;
an SNR taken from it saturated near +3 dB. Measured to work: take each payload window's chip-aligned samples (one per
chip, the grid the receiver has already aligned), dechirp, N-point FFT; signal = energy of the peak bin and its two
neighbours minus their share of the noise floor; noise floor = mean energy per bin of the other N - 3 bins; SNR =
signal / (noise floor x N), averaged over the payload windows before taking the log. Second finding: the low-pass used before
that grid matters; at 0.55 BW (edge from 0.44 BW) it clips the chirp's frequency extremes and leaves a distortion floor
that capped SF7 readings near +15 dB at a true +20 / +30 dB; 0.6 BW meets the requirement (wider lets the noise
between 0.5 and the cut-off alias into the chip-rate grid and under-reads at +10 dB). On real 8-bit RTL-SDR frames the
reading follows an independent in-channel power ratio near +17 dB and saturates near +26 dB for 36-46 dB frames (the
earlier receiver saturated near +20 dB): no requirement above +25 dB.

### 14.3 Header fields of every frame [C: the application's logs]

The application logs, for every frame whose first 8 payload symbols were demodulated, the header as received even when its
checksum fails: length, CR field (raw, 5-7 = long interleaving), CRC flag, checksum verdict, and the header block's
remaining payload nibbles (SF - 7 of them, before de-whitening). Under LDRO + long interleaving it also logs which
reading (O-LI: "reduced" or "full") produced a CRC-good payload, and flags the frame when that was not the
first reading tried ("reduced").

### 14.4 Sensitivity floor on recorded air [C: equivalence run of this pass]

On the author's RTL-SDR recordings (21-22 Dec 2026: T1000-E frames, Meshtastic and MeshCore), a
replacement receiver must find and CRC-decode every frame the earlier receiver did. See docs/NOTES.md
("Host pass") for the table.

## 15. Interop evidence (added 25 Dec 2026, interop pass; detail and numbers in docs/INTEROP.md)

Facts from running other implementations as black boxes (their output only; no source read). Tag [I]: agrees with an
independent implementation's output; not a commercial radio unless it says so.

- [I] Bit chain: gr-lora_sdr's transmitter produces, for every combination of SF 7-12, BW 125/250/500 kHz, CR 4/5-4/8,
  explicit/implicit header, CRC on/off and LDRO auto/off/on, exactly the chirp ids of sections 4.1-4.8 (padding
  nibbles of the last block included). pyLoRaPHY's encoder agrees on every data-bearing nibble; its padding nibbles in
  the last block differ and it emits more blocks than 3.4's count (the extra symbols carry nothing).
- [I] 4.2 / O-S: both independent transmitters send the CRC of a 1-byte payload that the "missing bytes as zero"
  rule accepts (gr-lora_sdr's receiver itself refuses CRC frames shorter than 2 bytes: a tool limit, not a fact).
- [I] 4.2: the payload CRC is not whitened (gr-lora_sdr both ways, pyLoRaPHY; rpp0/gr-lora reports the CRC bytes
  XORed with the whitening sequence, which is that tool's reading, contradicted by the T1000-E recordings).
- [I] 3.4: the symbol count equals the SX1276 datasheet formula everywhere (48,960 combinations), and gr-lora_sdr's
  frames have that count.
- [I] 3.3: gr-lora_sdr sends and expects the SX127x (unsigned) form of the sync ids and drops frames whose ids
  differ (tested: 0x12 vs 0x34 at SF 7 and 11; LR11x0 signed 0x2B and 0xF2 at SF 11). At SF 7 the forms coincide for
  0x2B (8 x 16 = N). rpp0/gr-lora decoded frames under a mismatched sync word in 5 of 6 cases and pyLoRaPHY has
  no sync setting: neither checks (nor does this package, 13).
- [I] O-IH: implicit header frames (first block SF-2 payload nibbles at 4/8, reduced rate) match gr-lora_sdr
  symbol for symbol both ways, and pyLoRaPHY's data nibbles. Still never seen from a commercial radio.
- [I] LDRO automatic rule (symbol > 16 ms) matches gr-lora_sdr's and pyLoRaPHY's automatic choice.
- Long interleaving (section 5): no third-party tool implements it (gr-lora_sdr decodes the header, reports CR field
  5-7 as valid, and fails the payload CRC; rpp0 drops the frame). The T1000-E recordings stay the only evidence.
