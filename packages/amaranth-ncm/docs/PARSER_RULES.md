# NTB acceptance rules (the device's check of host -> device NTBs)

What `NcmOutParser` accepts, refuses and counts. The ids (F1, H2, ...) are cited in the gateware and in
tests/test_parser_rules.py, which holds the same rules as a Python model.

Source: USB CDC Subclass Specification for Network Control Model Devices, Revision 1.0 with Errata 1 (usb.org
`NCM10_012011.zip`); section, table and figure numbers below are that document's. Rules marked **[policy]** are choices
of this device where the specification leaves it free.

## Terms

- *Word*: one 32-bit word of the input stream, bytes little-endian (byte 4k+b of the stream = bits [8b+7:8b] of word k).
  *Buffer*: the words up to and including one with `i_last`.
- *N*: `max_ntb_bytes`, a power of two, the dwNtbOutMaxSize the device advertises. The parser stores at most N/4 words
  of one NTB.
- *rx*: the bytes of the NTB actually received = 4 x the number of words received for it.
- *bound*: min(wBlockLength, rx). Every "inside" test below is against bound.

## NTB framing

| # | rule | basis |
|---|------|-------|
| F1 | An NTB starts at the first word of a buffer, or at the word after the previous NTB's last word when that NTB ended before `i_last`. | 3.2.1 / Table 3-1 wBlockLength: an NTB of exactly the maximum size ends without a short packet, so the next NTB follows in the same transfer. Word granularity: device policy (the stream is words). |
| F2 | An NTB ends after ceil(wBlockLength / 4) words, or at the word with `i_last`, whichever comes first. The bytes of the last word past wBlockLength are ignored. | Table 3-1 wBlockLength = the NTB's length; `i_last` = the end of the transfer (the host's transfer ends the NTB). |
| F3 | Words left in a buffer after an NTB are the next NTB (F1): padding or garbage after an NTB therefore reads as a bad NTH16 (H2) and counts `ntb_errors`. | [policy] |

## NTH16 (Table 3-1)

| # | rule | on failure | basis |
|---|------|-----------|-------|
| H1 | The NTB holds at least the 12-byte NTH16 (3 words). | `ntb_errors` += 1; the NTB is discarded (its buffer has ended). | Table 3-1 (wHeaderLength 0x000C). |
| H2 | dwSignature == 0x484D434E ("NCMH"). | `ntb_errors` += 1; every word up to and including the buffer's `i_last` is discarded. | Table 3-1 dwSignature. |
| H3 | wHeaderLength == 12. | as H2 | Table 3-1 wHeaderLength. |
| H4 | wBlockLength <= N. | as H2 | Table 3-1 wBlockLength, 3.4, Table 6-3 dwNtbOutMaxSize: the host shall not send an NTB longer than the device's dwNtbOutMaxSize. |
| H5 | wBlockLength >= 12. In particular wBlockLength = 0 is refused. | as H2 | Table 3-1 allows 0 for a block ended by a short packet; this device frames NTBs by wBlockLength (F1, F2), so a block length shorter than the header is refused. [policy] |
| H6 | wSequence is not checked. | - | Table 3-1 wSequence: the effect of an out-of-sequence block on the receiver is not specified. |
| H7 | An NTH16 that passes H1-H5 counts `ntbs` += 1, whatever its NDPs hold. | - | [policy]: an NTB whose NDP is refused still counts in `ntbs`. |

## NDP16 chain (Table 3-1 wNdpIndex, Table 3-3)

Walk: the first NDP16 offset is wNdpIndex; each later one is the previous NDP16's wNextNdpIndex.

| # | rule | on failure | basis |
|---|------|-----------|-------|
| D1 | Offset 0 ends the walk without error: wNextNdpIndex = 0 after the last NDP16, and also wNdpIndex = 0 in the NTH16 (an NTB with no NDP16: counted in `ntbs`, no datagram, no error). | - | Figure 3-1 "index(next NDP)": link to next NDP16, or zero if none (Table 3-3 itself lists wNextNdpIndex as "Reserved for use as a link to the next NDP16"). wNdpIndex = 0 itself has no spec meaning (Table 3-1 wants >= 0x000C): [policy], treated like the end of the chain. |
| D2 | At most 8 NDP16s per NTB: a 9th offset (non-zero wNextNdpIndex of the 8th NDP16) is a failure. A chain that loops ends here too. | `ndp_errors` += 1; the walk ends (datagrams already passed stay passed; no `dgram_errors`). | [policy]: bounded work per NTB. |
| D3 | Offset is a multiple of 4 and >= 12. | as D2 | Table 3-1 wNdpIndex: a multiple of 4, >= 0x000C (NDPs sit after the NTH16 on the NDP alignment, Table 6-3 wNdpOutAlignment >= 4). |
| D4 | offset + 16 <= bound (the smallest NDP16 is inside the NTB). | as D2 | Table 3-3 wLength >= 16. (Implied by D5 + D7; checked first so no header past the data is read.) |
| D5 | dwSignature == 0x304D434E ("NCM0"). "NCM1" (CRC-32 appended) is refused like any other value. | as D2 | Table 3-3 / 3-5; the device never selects CRC mode (6.2.10-6.2.11). |
| D6 | wLength >= 16 and a multiple of 4. | as D2 | Table 3-3 wLength. |
| D7 | offset + wLength <= bound. | as D2 | the table lies inside the NTB (Table 3-1 wBlockLength). |

## Datagram entries (Table 3-3, 3.7)

The NDP16 holds (wLength - 8) / 4 entry slots, each (wDatagramIndex, wDatagramLength). Slots are read in order.

| # | rule | on failure | basis |
|---|------|-----------|-------|
| E1 | wDatagramIndex == 0 or wDatagramLength == 0: a Null entry; it ends this NDP16 (later slots ignored); not an error. | - | 3.7: an entry with index 0, or length 0, or both, is a Null entry; the first Null entry means all following entries in the NDP are ignored (receivers MAY ignore non-Null entries after it). Table 3-3 / 3.3.1: every NDP16 ends with a terminating zero entry. Note: 3.7 also says an NTB whose NDP has only Null entries shall be ignored; this device ignores that NDP16 and still walks the NTB's other NDP16s. |
| E2 | Every slot up to (wLength - 8) / 4 is read, including the last one, which the spec reserves for the terminator: a non-Null last slot is a datagram like the others (there is no separate check that the table ends in a Null entry). | - | 3.7: an NDP without a terminating Null entry is a transmitter error and receivers MAY discard it entirely, so keeping its datagrams is the receiver's choice the spec allows (Table 3-3: the last slot "Always zero"). |
| E3 | wDatagramLength >= 14. | `dgram_errors` += 1; this NDP16 ends; the walk goes on with wNextNdpIndex. | Table 3-3 wDatagramLength: "For Ethernet frames, this value must be >= 14"; 3.3.3: every datagram starts with a 14-byte 802.3 header. |
| E4 | wDatagramIndex + wDatagramLength <= bound, summed without wrap (17 bits). | as E3 | the datagram lies inside the NTB (Table 3-1 wBlockLength) and inside what arrived. |
| E5 | wDatagramIndex is not otherwise bounded: an index below 12 (inside the NTH16 / NDP16) is accepted if E3-E4 hold. | - | [policy]. The spec wants the datagram after the header (Table 3-3 wDatagramIndex); the device does not enforce it. |
| E6 | No limit on entries per NDP16 other than wLength and bound. | - | Table 6-3 wNtbOutMaxDatagrams is a host limit; [policy]. |
| E7 | A datagram that passes counts `dgrams` += 1 and goes out (O1-O3). | - | |

## Output

| # | rule |
|---|------|
| O1 | Each datagram goes out as words: two zero bytes, then the frame's wDatagramLength bytes, then zero bytes to the end of the word; (wDatagramLength + 5) / 4 words (integer division); `o_last` on the last; valid / ready handshake (`o_valid`, `o_ready`). |
| O2 | `o_len` = wDatagramLength, held for the whole datagram. |
| O3 | Datagrams leave in NDP16 order, entry order within an NDP16, NTB order. |

## Counters (32 bits, never reset)

`ntbs` (H7), `dgrams` (E7), `ntb_errors` (H1-H5), `ndp_errors` (D2-D7), `dgram_errors` (E3-E4).

## A deviation

3.7 says receivers shall ignore an NTB whose NDP holds only Null entries. The parser ignores that NDP16 and still walks
the NTB's other ones (E1).
