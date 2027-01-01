"""Models of a USB CDC-NCM host and reference NTB builders and parsers, for testing NCM gateware. Pure Python.

  usb_transfers()          USB bulk rules: the device's bytes arrive as max-size packets; a host transfer of
                           rx_urb_size bytes completes on a short packet or when full; a packet that crosses the
                           transfer's end is babble (UsbOverflow).
  CdcNcmRx.rx_fixup()      parse one IN transfer as an NTB-16 (spec 3.2.1, 3.3.1, 3.7). Checks, in order: length,
                           NTH16 signature, header length, wBlockLength <= the host's NTB input size (3.2.1, 3.4),
                           sequence (counted only: 3.2.1 leaves it to the receiver), wNdpIndex; per NDP16: placement,
                           wLength, signature, entries. Host policy (no spec basis): every bound is the transfer's
                           length, not wBlockLength; an NDP16 with an unknown signature, or whose first entry is Null,
                           is skipped (on to wNextNdpIndex) and the NTB still counts as received; a bad datagram entry
                           ends that NDP; at most 51 NDPs per NTB.
  build_ntb()              a 16-bit NTB holding the given frames.
  LinuxNcmTx               OUT NTBs as a host lays them out under the device's NTB parameters (3.3.4, Table 6-3).
  parse_out_ntb()          a device-side reference parse of an OUT NTB.

Provenance: written from USB CDC NCM 1.0 (Revision 1.0 with Errata 1, usb.org's NCM10_012011.zip) sections 3.1, 3.2.1,
3.3.1, 3.3.3, 3.3.4, 3.4, 3.6, 3.7, 6.2.1 (Table 6-3), 6.2.7 (Table 6-4) and 7.2, without consulting kernel code. It
replaced an earlier model that had been ported from Linux's driver, and keeps that model's interface (names and
signatures). Where it follows a Linux host behaviour the specification does not define, the code says "host policy, no
spec basis"; those points come from the earlier model's tests and from what stock Linux did on hardware.
"""
import struct
from dataclasses import dataclass, field

# ---- CDC NCM 1.0 constants ----------------------------------------------------------------------------------------
NTH16_SIGN = 0x484D434E          # "NCMH", Table 3-1 dwSignature
NDP16_NOCRC_SIGN = 0x304D434E    # "NCM0", Table 3-3 / Table 3-5: 802.3 frames without CRC-32
NDP16_CRC_SIGN = 0x314D434E      # "NCM1", Table 3-5: with CRC-32 (needs SetCrcMode, 6.2.11; never selected here)
SIZEOF_NTH16 = 12                # Table 3-1 wHeaderLength
SIZEOF_NDP16 = 8                 # Table 3-3: the fixed part (dwSignature, wLength, wNextNdpIndex)
SIZEOF_DPE16 = 4                 # Table 3-3: one (wDatagramIndex, wDatagramLength) entry
NDP16_LENGTH_MIN = 16            # Table 3-3 wLength: "must be at least 16" (one entry + the Null terminator)
ETH_HLEN = 14                    # 3.3.3: every datagram starts with a 14-byte 802.3 header

NDP_LIMIT = 51                   # host policy, no spec basis: NDPs followed per NTB


def _u16(b, o):
    return struct.unpack_from("<H", b, o)[0]


def _u32(b, o):
    return struct.unpack_from("<I", b, o)[0]

# ---- USB transfers ------------------------------------------------------------------------------------------------

class UsbOverflow(Exception):
    """A packet crossed the end of the host's transfer buffer (USB babble; the transfer is lost)."""


def usb_transfers(stream_chunks, rx_urb_size, max_packet=1024):
    """Cut a device's IN data into host transfers.

    stream_chunks: a list of (bytes, short_end) as the device's USB controller commits them (named after the EZ-USB
    FX3): a DMA buffer goes either full (short_end False: max-size packets, the URB keeps filling) or by PKTEND
    (short_end True: its last packet is short, unless its length is a multiple of max_packet, in which case a real FX3
    would hold it: ValueError). Returns a list of transfers (bytes; None at the end for a transfer still open).
    A URB completes when full: data past rx_urb_size lands in the NEXT URB (no error when rx_urb_size is a multiple of
    the max packet, as cdc_ncm's sizes are; that is how an NTB longer than rx_max shows up: two transfers, both
    rejected by cdc_ncm). A packet that crosses the URB's end is babble: UsbOverflow (-EOVERFLOW, usbnet drops it).
    """
    out = []
    cur = bytearray()
    for data, short_end in stream_chunks:
        data = bytes(data)
        if short_end and len(data) % max_packet == 0:
            raise ValueError("PKTEND on a buffer of %d bytes (a multiple of the %d-byte max packet): the FX3 would "
                             "hold it" % (len(data), max_packet))
        if not short_end and len(data) % max_packet:
            raise ValueError("a full buffer of %d bytes is not a whole number of %d-byte packets"
                             % (len(data), max_packet))
        for pos in range(0, len(data), max_packet):
            pkt = data[pos:pos + max_packet]
            if len(cur) + len(pkt) > rx_urb_size:
                raise UsbOverflow("packet of %d bytes at %d crosses the %d-byte transfer"
                                  % (len(pkt), len(cur), rx_urb_size))
            cur += pkt
            if len(pkt) < max_packet or len(cur) == rx_urb_size:     # short packet or full: the transfer ends
                out.append(bytes(cur))
                cur = bytearray()
    if cur:
        out.append(None)
    return out


# ---- host receive: NTB-16 parse -----------------------------------------------------------------------------------

@dataclass
class RxStats:
    rx_ntbs: int = 0             # NTBs accepted (rx_fixup returned True)
    rx_errors: int = 0           # transfers refused (rx_fixup False, short, overflowed)
    rx_length_errors: int = 0    # transfers too short to hold an NTH16
    rx_overflows: int = 0        # transfers lost to babble / left incomplete
    seq_glitches: int = 0        # wSequence not the expected one (3.2.1: counted only)
    ignored_frames: int = 0      # datagram entries refused (each ends its NDP)
    bad_ndp_sign: int = 0        # NDP16s skipped for their signature
    empty_ndp: int = 0           # NDP16s whose first entry is Null (3.7)
    frames: int = 0              # datagrams passed up
    log: list = field(default_factory=list)


class CdcNcmRx:
    """A host's NTB-16 receive state for one bound device (16-bit NTBs: 3.5 makes them mandatory).

    rx_max: the NTB input size the host selected with SetNtbInputSize (6.2.7, Table 6-4 dwNtbInMaxSize); also the
    size of the host's IN transfers. rx_seq: the last wSequence seen (callers may preset it)."""

    def __init__(self, rx_max=16384):
        self.rx_max = rx_max
        self.rx_seq = 0
        self.stats = RxStats()

    def _log(self, msg):
        self.stats.log.append(msg)

    def verify_nth16(self, skb):
        """Check the NTH16 at byte 0 of the transfer `skb`. Returns the first NDP16's offset, or None (logged)."""
        n = len(skb)
        # 3.1: an NTB begins with the NTH; 3.3.1 Table 3-3: an NDP16 is at least 16 bytes. Anything shorter than
        # NTH16 + the smallest NDP16 cannot be an NTB.
        if n < SIZEOF_NTH16 + NDP16_LENGTH_MIN:
            self._log("NTB too short: %d bytes" % n)
            return None
        sig, hlen, seq, blen, ndp = struct.unpack_from("<IHHHH", skb, 0)
        # Table 3-1 dwSignature: "NCMH".
        if sig != NTH16_SIGN:
            self._log("bad NTH16 signature 0x%08x" % sig)
            return None
        # Table 3-1 wHeaderLength: 0x000C.
        if hlen != SIZEOF_NTH16:
            self._log("bad NTH16 wHeaderLength %d" % hlen)
            return None
        # Table 3-1 wBlockLength / 3.4: an IN NTB shall not exceed the size the host selected (dwNtbInMaxSize).
        # wBlockLength 0 = ended by a short packet (Table 3-1). Host policy, no spec basis: wBlockLength is not
        # compared with the transfer's length and does not bound the parse; the transfer's length does.
        if blen > self.rx_max:
            self._log("wBlockLength %d exceeds rx_max %d" % (blen, self.rx_max))
            return None
        # Table 3-1 wSequence: incremented per NTB, reset to 0 by a function reset (7.2); "the effect of an
        # out-of-sequence block on the receiver is not specified": counted, never refused. 0 is always accepted
        # (a reset, or the wrap from 0xffff).
        if seq != ((self.rx_seq + 1) & 0xFFFF) and seq != 0:
            self.stats.seq_glitches += 1
            self._log("sequence glitch: %d after %d" % (seq, self.rx_seq))
        self.rx_seq = seq
        # Table 3-1 wNdpIndex: a multiple of 4, >= 0x000C; the NDP16 header must lie inside the transfer.
        if ndp % 4 or ndp < SIZEOF_NTH16 or ndp + SIZEOF_NDP16 > n:
            self._log("bad wNdpIndex %d (transfer %d bytes)" % (ndp, n))
            return None
        return ndp

    @staticmethod
    def verify_ndp16(skb, ndpoffset, log=None):
        """Check the NDP16 at `ndpoffset`: placement and wLength only (the signature is the caller's). Returns the
        number of datagram entries before the Null terminator slot, or None (reason appended to `log`)."""
        def bad(msg):
            if log is not None:
                log.append(msg)
            return None
        n = len(skb)
        # Table 3-1 wNdpIndex: a multiple of 4, >= 0x000C; later NDP16s (Figure 3-1 / Table 3-3 wNextNdpIndex) sit on
        # the NDP alignment modulus, a power of 2 and at least 4 (6.2.1 Table 6-3 wNdpInAlignment / wNdpOutAlignment).
        if ndpoffset % 4 or ndpoffset < SIZEOF_NTH16:
            return bad("NDP16 at %d: not after the NTH16 on a 4-byte boundary" % ndpoffset)
        if ndpoffset + SIZEOF_NDP16 > n:
            return bad("NDP16 at %d: header past the transfer (%d bytes)" % (ndpoffset, n))
        wlen = _u16(skb, ndpoffset + 4)
        # Table 3-3 wLength: a multiple of 4, at least 16.
        if wlen < NDP16_LENGTH_MIN or wlen % 4:
            return bad("NDP16 at %d: bad wLength %d" % (ndpoffset, wlen))
        # the whole table must be inside the transfer
        if ndpoffset + wlen > n:
            return bad("NDP16 at %d: wLength %d runs past the transfer (%d bytes)" % (ndpoffset, wlen, n))
        # 3.3.1: the last entry slot is the required Null terminator; the entries before it may carry datagrams.
        return (wlen - SIZEOF_NDP16) // SIZEOF_DPE16 - 1

    def rx_fixup(self, skb):
        """Returns (ok, frames): ok False = rx_fixup returned 0 (the whole transfer counted as an rx error; frames
        already passed up before the error stay delivered, as in the kernel).
        """
        skb = bytes(skb)
        frames = []
        ndp = self.verify_nth16(skb)
        if ndp is None:
            self.stats.rx_errors += 1
            return False, frames
        for _ in range(NDP_LIMIT):
            count = self.verify_ndp16(skb, ndp, self.stats.log)
            if count is None:
                self.stats.rx_errors += 1
                return False, frames
            sig = _u32(skb, ndp)
            # Table 3-3 / 3-5: "NCM0" is the only format this host selects (no SetCrcMode, 6.2.10-6.2.11).
            # Host policy, no spec basis: such an NDP is skipped, not an error.
            if sig != NDP16_NOCRC_SIGN:
                self.stats.bad_ndp_sign += 1
                self._log("NDP16 at %d: bad signature 0x%08x" % (ndp, sig))
            elif _u16(skb, ndp + 8) == 0 or _u16(skb, ndp + 10) == 0:
                # 3.7: an NDP whose entries are all Null: "receivers shall ignore such NTBs".
                self.stats.empty_ndp += 1
                self._log("NDP16 at %d: first entry Null" % ndp)
            else:
                for k in range(count):
                    idx, ln = struct.unpack_from("<HH", skb, ndp + SIZEOF_NDP16 + SIZEOF_DPE16 * k)
                    # 3.7: index 0 or length 0 = Null: it ends the NDP, later entries are ignored.
                    if idx == 0 or ln == 0:
                        break
                    # Table 3-3 wDatagramIndex >= wHeaderLength; Table 3-3 wDatagramLength >= 14 for Ethernet frames
                    # (the 14-byte 802.3 header, 3.3.3);
                    # the datagram must be inside the transfer (host policy: the transfer bounds it, not
                    # wBlockLength) and fit the NTB input size (3.4).
                    if idx < SIZEOF_NTH16 or ln < ETH_HLEN or idx + ln > len(skb) or ln > self.rx_max:
                        self.stats.ignored_frames += 1
                        self._log("NDP16 at %d entry %d: bad datagram (%d, %d)" % (ndp, k, idx, ln))
                        break                       # host policy: a bad entry ends its NDP
                    frames.append(skb[idx:idx + ln])
                    self.stats.frames += 1
            # Figure 3-1 "index(next NDP)": link to the next NDP16, or zero if none (Table 3-3 lists wNextNdpIndex as
            # reserved for that link)
            ndp = _u16(skb, ndp + 6)
            if ndp == 0:
                break
        self.stats.rx_ntbs += 1
        return True, frames

    def receive(self, transfers):
        """The host driver for a list of transfers (None = an overflowed / incomplete transfer). Returns frames."""
        out = []
        for t in transfers:
            if t is None:
                self.stats.rx_overflows += 1
                self.stats.rx_errors += 1
                self._log("transfer lost (overflow / incomplete)")
                continue
            if len(t) < SIZEOF_NTH16:
                self.stats.rx_length_errors += 1
                self.stats.rx_errors += 1
                self._log("transfer of %d bytes: shorter than an NTH16" % len(t))
                continue
            _, frames = self.rx_fixup(t)
            out += frames
        return out

# ---- NTB builders -------------------------------------------------------------------------------------------------

def build_ntb(seq, frames, block_len=None, offsets=None):
    """A 16-bit NTB holding `frames`: NTH16 at 0, one NDP16 at 12, frame k at offsets[k] (default: packed from the
    end of the NDP, each frame preceded by 2 zero bytes so it starts at 2 mod 4 and its
    IP header is word aligned). block_len: wBlockLength and the total length (zero padded); default = end of the last
    frame rounded up to 4.
    """
    frames = [bytes(f) for f in frames]
    ndp_len = SIZEOF_NDP16 + SIZEOF_DPE16 * (len(frames) + 1)      # Table 3-3: entries + the Null terminator
    end = SIZEOF_NTH16 + ndp_len
    if offsets is None:
        offsets = []
        for f in frames:
            o = (end + 3) // 4 * 4 + 2
            offsets.append(o)
            end = o + len(f)
    else:
        offsets = list(offsets)
        end = max([end] + [o + len(f) for o, f in zip(offsets, frames)])
    if block_len is None:
        block_len = (end + 3) // 4 * 4
    if block_len < end:
        raise ValueError("block_len %d shorter than the content (%d)" % (block_len, end))
    b = bytearray(block_len)
    struct.pack_into("<IHHHH", b, 0, NTH16_SIGN, SIZEOF_NTH16, seq & 0xFFFF, block_len & 0xFFFF, SIZEOF_NTH16)
    struct.pack_into("<IHH", b, SIZEOF_NTH16, NDP16_NOCRC_SIGN, ndp_len, 0)
    for k, (o, f) in enumerate(zip(offsets, frames)):
        struct.pack_into("<HH", b, SIZEOF_NTH16 + SIZEOF_NDP16 + SIZEOF_DPE16 * k, o, len(f))
        b[o:o + len(f)] = f
    return bytes(b)

# ---- host transmit: OUT NTBs --------------------------------------------------------------------------------------

class LinuxNcmTx:
    """Host -> device NTBs as a host lays them out under the device's NTB parameters (spec 3.3.4 and Table 6-3), for
    the 16-bit NTB, one NDP16:
      NTH16 at 0; one NDP16 at the next wNdpOutAlignment boundary after it (12); room for the NDP16 of the most
      datagrams an NTB may hold, 8 + 4 (max_datagrams + 1) bytes, reserved and zeroed; each datagram placed so that
      its PAYLOAD offset (datagram offset + 14) satisfies offset mod wNdpOutDivisor == wNdpOutPayloadRemainder
      (Table 6-3); the NTB ends after the last datagram, then: longer than min_tx_pkt -> zero padded to tx_max; else,
      a length that is a max-packet multiple below tx_max gets one zero byte (so a short packet ends the transfer:
      3.2.1 wBlockLength). wBlockLength = final length; wSequence counts NTBs from 0 (3.2.1).
    Host policy, no spec basis (Linux's figures): min_tx_pkt = clamp((tx_max - 3 * maxpacket) mod 2^16, 512, tx_max) (with tx_max 2048 and maxpacket 1024
    that is tx_max: never padded, only the 1-byte rule applies); wNtbOutMaxDatagrams 0 ("no limit", Table 6-3) is
    taken as 40.
    Datagrams per NTB: until max_datagrams, or the next datagram would not fit in tx_max (Table 6-3 dwNtbOutMaxSize).
    """

    DEFAULT_MAX_DATAGRAMS = 40   # host policy, no spec basis

    def __init__(self, tx_max=2048, ndp_out_divisor=4, ndp_out_remainder=0, ndp_out_alignment=4, max_datagrams=0,
                 maxpacket=1024):
        if ndp_out_alignment < 4 or ndp_out_alignment & (ndp_out_alignment - 1):
            raise ValueError("wNdpOutAlignment must be a power of 2, at least 4 (Table 6-3)")
        if ndp_out_divisor < 1:
            raise ValueError("wNdpOutDivisor must be >= 1")
        self.tx_max = self.tx_curr_size = tx_max
        self.tx_modulus = ndp_out_divisor
        # Table 6-3: (payload offset) mod divisor = remainder; the payload follows the 14-byte Ethernet header.
        self.tx_remainder = (ndp_out_remainder - ETH_HLEN) % ndp_out_divisor
        self.tx_ndp_modulus = ndp_out_alignment
        self.tx_max_datagrams = max_datagrams or self.DEFAULT_MAX_DATAGRAMS
        self.max_ndp_size = SIZEOF_NDP16 + SIZEOF_DPE16 * (self.tx_max_datagrams + 1)
        self.maxpacket = maxpacket
        self.min_tx_pkt = min(max((tx_max - 3 * maxpacket) & 0xFFFF, 512), tx_max)
        self.seq = 0

    @staticmethod
    def _align_tail(b, modulus, remainder, mx):
        """Zero-pad bytearray `b` in place until len(b) mod modulus == remainder, never past mx bytes."""
        pad = (remainder - len(b)) % modulus
        pad = max(0, min(pad, mx - len(b)))
        b += bytes(pad)
        return b

    def build(self, frames):
        """One NTB from as many of `frames` as fit. Returns (ntb bytes, number of frames taken)."""
        b = bytearray(SIZEOF_NTH16)
        self._align_tail(b, self.tx_ndp_modulus, 0, self.tx_curr_size)
        ndp_off = len(b)
        b += bytes(self.max_ndp_size)
        entries = []
        for f in frames:
            f = bytes(f)
            if len(entries) >= self.tx_max_datagrams:
                break
            pad = (self.tx_remainder - len(b)) % self.tx_modulus
            if len(b) + pad + len(f) > self.tx_curr_size:
                break
            self._align_tail(b, self.tx_modulus, self.tx_remainder, self.tx_curr_size)
            entries.append((len(b), len(f)))
            b += f
        if frames and not entries:
            raise ValueError("a datagram of %d bytes does not fit an NTB of %d" % (len(frames[0]), self.tx_curr_size))
        if len(b) > self.min_tx_pkt:
            b += bytes(self.tx_curr_size - len(b))
        elif len(b) < self.tx_curr_size and len(b) % self.maxpacket == 0:
            b += b"\0"
        struct.pack_into("<IHHHH", b, 0, NTH16_SIGN, SIZEOF_NTH16, self.seq, len(b) & 0xFFFF, ndp_off)
        struct.pack_into("<IHH", b, ndp_off, NDP16_NOCRC_SIGN, SIZEOF_NDP16 + SIZEOF_DPE16 * (len(entries) + 1), 0)
        for k, (o, ln) in enumerate(entries):
            struct.pack_into("<HH", b, ndp_off + SIZEOF_NDP16 + SIZEOF_DPE16 * k, o, ln)
        self.seq = (self.seq + 1) & 0xFFFF
        return bytes(b), len(entries)

    def build_all(self, frames):
        frames = list(frames)
        out = []
        while frames:
            ntb, n = self.build(frames)
            out.append(ntb)
            frames = frames[n:]
        return out


MAX_OUT_NDPS = 8


def parse_out_ntb(ntb):
    """Device-side reference parse of a host NTB: the datagrams in NDP order, bounded by wBlockLength and the data length, stopping at the first null or bad entry; follows
    wNextNdpIndex (at most 8 NDPs). Returns a list of frames, or None if the NTH16 / first NDP16 is bad.
    """
    ntb = bytes(ntb)
    if len(ntb) < SIZEOF_NTH16:
        return None
    sig, hlen, _seq, blen, ndp = struct.unpack_from("<IHHHH", ntb, 0)
    if sig != NTH16_SIGN or hlen != SIZEOF_NTH16:                  # Table 3-1
        return None
    bound = len(ntb) if blen == 0 else min(blen, len(ntb))         # Table 3-1 wBlockLength (0: short packet ends it)
    frames = []
    for i in range(MAX_OUT_NDPS):
        ok = ndp % 4 == 0 and ndp >= SIZEOF_NTH16 and ndp + NDP16_LENGTH_MIN <= bound
        if ok:
            nsig, wlen, nxt = struct.unpack_from("<IHH", ntb, ndp)
            # Table 3-3 / 3-5: "NCM0" (the device selects no CRC mode); wLength a multiple of 4, >= 16, inside
            ok = nsig == NDP16_NOCRC_SIGN and wlen >= NDP16_LENGTH_MIN and wlen % 4 == 0 and ndp + wlen <= bound
        if not ok:
            return None if i == 0 else frames
        for k in range((wlen - SIZEOF_NDP16) // SIZEOF_DPE16):
            idx, ln = struct.unpack_from("<HH", ntb, ndp + SIZEOF_NDP16 + SIZEOF_DPE16 * k)
            if idx == 0 or ln == 0:                                # 3.7 Null entry
                break
            if idx < SIZEOF_NTH16 or ln < ETH_HLEN or idx + ln > bound:   # Table 3-3, 3.3.3; inside the block
                break
            frames.append(ntb[idx:idx + ln])
        if nxt == 0:
            break
        ndp = nxt
    return frames
