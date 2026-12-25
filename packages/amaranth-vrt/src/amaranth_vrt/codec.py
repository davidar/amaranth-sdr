"""VITA 49 (VRT) packets as pure Python: pack / parse, no Amaranth, no hardware. The gateware stream
(`amaranth_vrt.stream.VrtStream`) emits exactly the bytes `pack_data` / `pack_context` build, and the benches compare
against them. Stock `tshark -d udp.port==N,vrt` decodes every field of these packets.

Packets are big-endian 32-bit words:

    word 0   header: [31:28] packet type (1 IF data with stream ID, 4 IF context, 5 extension context), [27] C 0 (no
             class ID), [26] T 0 (no trailer, data) / TSM 0 (context), [25:24] 0, [23:22] TSI, [21:20] TSF 0b01
             (sample count), [19:16] packet count (4 bits, mod 16, one counter per packet stream: per packet type
             and stream ID, so a source's data packets and its context packets count separately), [15:0] packet size
             in 32-bit words (header included)
    word 1   stream ID
    word 2   integer-seconds timestamp: 0 with TSI 3 ("other": a free-running sample counter), POSIX seconds with
             TSI 1 (UTC)
    word 3-4 fractional timestamp, 64 bits: with TSI 3 the 64-bit sample counter of the first sample (data) / of the
             newest sample when the context was taken (context); with TSI 1 the samples since that UTC second (TSF 1
             rolls over at the second, so word 3 is 0)
    data:    N samples, sc16 (one 32-bit word each: I then Q, each component big-endian by default) or sc12 (the
             link-efficient 12-bit packing, below). No trailer.
    context: word 5 CIF0, then the fields in descending CIF0 bit order:
             [31] change indicator
             [27] RF reference frequency, 64-bit Hz with a 20-bit fraction
             [25] IF band offset, 64-bit signed Hz with a 20-bit fraction
             [23] gain, 1 word: [15:0] stage 1, [31:16] stage 2, each signed 1/128 dB
             [21] sample rate, 64-bit Hz with a 20-bit fraction
             [15] data packet payload format, 2 words (payload_format)
    extension context (pack_ext_context): words 0-4 as above with packet type 5, then the user's words; the meaning
             of the payload is the application's (VITA leaves it to the stream's definition).

Loss: the 4-bit count (mod 16) plus the timestamp jump, which gives the exact samples lost (LossTracker).

Written from the published descriptions of ANSI/VITA 49.0 and VITA 49.2 (the standards themselves are sold, not
public, and were not consulted): the field layout matches what Wireshark's vrt dissector decodes; docs/VRT_NOTES.md
lists the points taken from memory.
"""
import struct

import numpy as np

__all__ = [
    "PT_DATA_SID", "PT_CONTEXT", "PT_EXT_CONTEXT", "TSI_UTC", "TSI_OTHER", "TSF_SAMPLES", "VRT_HDR_WORDS",
    "VRT_HDR_BYTES", "HDR_BYTES", "CIF_CHANGE", "CIF_RF_REF", "CIF_IF_OFFSET", "CIF_GAIN", "CIF_SAMPLE_RATE",
    "CIF_PAYLOAD_FMT", "CIF0", "CTX_FIELD_WORDS", "CTX_VRT_WORDS", "CTX_PAYLOAD_BYTES", "PFMT_LE", "RADIX",
    "VrtError", "max_samples", "hz_fixed", "fixed_hz", "payload_format", "is_sc12", "sc12_words", "sc12_samples",
    "sc12_pack", "sc12_unpack", "vrt_header", "ts_words", "iq_array", "pack_data", "gain_field", "gain_db",
    "pack_context", "parse", "LossTracker", "pack_ext_context", "parse_ext_context",
]

PT_DATA_SID, PT_CONTEXT, PT_EXT_CONTEXT = 1, 4, 5
TSI_UTC, TSI_OTHER, TSF_SAMPLES = 1, 3, 1        # TSI 1 = UTC, 3 = other; TSF 1 = sample count
VRT_HDR_WORDS = 5                # header, stream ID, integer ts, fractional ts (2)
VRT_HDR_BYTES = 4 * VRT_HDR_WORDS
HDR_BYTES = VRT_HDR_BYTES        # 20: packet bytes before the first sample

CIF_CHANGE = 1 << 31
CIF_RF_REF = 1 << 27
CIF_IF_OFFSET = 1 << 25
CIF_GAIN = 1 << 23
CIF_SAMPLE_RATE = 1 << 21
CIF_PAYLOAD_FMT = 1 << 15
CIF0 = CIF_RF_REF | CIF_IF_OFFSET | CIF_GAIN | CIF_SAMPLE_RATE | CIF_PAYLOAD_FMT        # without the change bit
CTX_FIELD_WORDS = 1 + 2 + 2 + 1 + 2 + 2           # CIF0, RF reference, IF offset, gain, rate, payload format
CTX_VRT_WORDS = VRT_HDR_WORDS + CTX_FIELD_WORDS                 # 15
CTX_PAYLOAD_BYTES = 4 * CTX_VRT_WORDS                           # 60

# the fields parse() decodes, in wire order: (CIF0 bit, words)
_CTX_FIELDS = ((CIF_RF_REF, 2), (CIF_IF_OFFSET, 2), (CIF_GAIN, 1), (CIF_SAMPLE_RATE, 2), (CIF_PAYLOAD_FMT, 2))

PFMT_LE = 1 << 12                # payload format word 1, a bit VITA 49.0 reserves: payload components little-endian
RADIX = 20                       # frequency fields: Hz * 2^20


class VrtError(ValueError):
    pass


def max_samples(max_bytes):
    """sc16 samples in one data packet of at most `max_bytes` bytes (e.g. 1452: a UDP payload at MTU 1500)."""
    return (max_bytes - HDR_BYTES) // 4


def hz_fixed(hz):
    """A frequency in Hz as the 64-bit two's complement VRT field (20-bit fraction)."""
    return int(round(hz * (1 << RADIX))) & ((1 << 64) - 1)


def fixed_hz(v):
    if v >> 63: v -= 1 << 64
    return v / (1 << RADIX)


def payload_format(big_endian=True, sc12=False):
    """The 2-word data packet payload format field: processing-efficient packing, complex cartesian, signed fixed
    point, no event / channel tags, item packing field 16 bits, data item 16 bits, repeat count 1, vector size 1.
    big_endian False sets PFMT_LE (a bit VITA 49.0 reserves; Wireshark, following 49.2, shows it as "data item fraction
    size" 1): the payload components are little-endian, a non-standard option for hosts that want the bus order.
    sc12: link-efficient packing (word 1 [31]), item packing field 12 bits, data item 12 bits (the I then Q components
    of each sample packed MSB first across the big-endian 32-bit words, sc12_pack); big-endian only."""
    if sc12:
        assert big_endian, "sc12 is big-endian (VITA's bit order) only"
        return (1 << 31) | (1 << 29) | (0 << 24) | ((12 - 1) << 6) | (12 - 1), 0
    w1 = (0 << 31) | (1 << 29) | (0 << 24) | ((16 - 1) << 6) | (16 - 1) | (0 if big_endian else PFMT_LE)
    return w1, 0


def is_sc12(w1):
    """A payload format word 1 that states the sc12 packing (link-efficient, 12-bit items)."""
    return bool(w1 >> 31 & 1) and (w1 & 0x3F) == 11


# sc12: each sample is a 24-bit item I[11:0] Q[11:0] (the top 12 bits of each 16-bit rail), items packed MSB first
# with no gaps across the payload's big-endian 32-bit words (link-efficient packing): 4 samples in 3 words; the last
# word of a packet is zero-filled. The sample count is floor(payload bits / 24), which is unambiguous unless
# n % 4 == 3 (72 bits in 3 words = 96 bits would read as 4 items): VrtStream never sends that length (full chunks are
# multiples of 4 samples; a chunk closed early with n % 4 == 3 drops its last sample, counted in `refused`, and the
# next packet's timestamp jumps by it).
def sc12_words(n):
    return (3 * n + 3) // 4


def sc12_samples(nwords):
    return (32 * nwords) // 24


def sc12_pack(iq):
    """(n, 2) int16 -> payload bytes (sc12, n % 4 != 3)."""
    iq = iq_array(iq)
    n = len(iq)
    if n % 4 == 3: raise VrtError("sc12 packet of %d samples (n %% 4 == 3 is ambiguous)" % n)
    v = 0
    for i, q in iq.astype(np.int32):
        v = (v << 24) | (((int(i) >> 4) & 0xFFF) << 12) | ((int(q) >> 4) & 0xFFF)
    nw = sc12_words(n)
    v <<= 32 * nw - 24 * n
    return v.to_bytes(4 * nw, "big")


def sc12_unpack(body):
    """sc12 payload bytes -> (n, 2) int16 at the sc16 scale (12-bit value << 4)."""
    b = np.frombuffer(bytes(body), dtype=np.uint8)
    n = sc12_samples(len(b) // 4)
    t = b[:3 * n].reshape(-1, 3).astype(np.int32)
    i = (t[:, 0] << 4) | (t[:, 1] >> 4)
    q = ((t[:, 1] & 0xF) << 8) | t[:, 2]
    out = np.stack([i, q], axis=1) << 4
    return out.astype(np.uint16).view(np.int16).reshape(-1, 2)


def vrt_header(ptype, count, size_words, tsi=TSI_OTHER):
    """Header word 0: no class ID, no trailer / TSM 0, TSF 1 (sample count)."""
    return (ptype << 28) | (tsi << 22) | (TSF_SAMPLES << 20) | ((count & 15) << 16) | (size_words & 0xFFFF)


def ts_words(ts, utc_sec=None):
    """Words 2-4: (integer, fractional hi, fractional lo). utc_sec None: 0 + the 64-bit sample counter `ts` (TSI 3);
    else UTC seconds + `ts` = the ticks (samples since that second, < 2^32) (TSI 1)."""
    if utc_sec is None:
        return 0, (ts >> 32) & 0xFFFFFFFF, ts & 0xFFFFFFFF
    assert 0 <= ts < 1 << 32, ts
    return utc_sec & 0xFFFFFFFF, 0, ts


def iq_array(samples):
    """(n, 2) int16 from (n, 2) values or from n bus words Cat(I, Q) (I in [15:0], Q in [31:16])."""
    a = np.asarray(samples)
    if a.ndim == 1:
        w = a.astype(np.uint32)
        a = np.stack([(w & 0xFFFF).astype(np.uint16).view(np.int16), (w >> 16).astype(np.uint16).view(np.int16)],
                     axis=1)
    return a.astype(np.int16).reshape(-1, 2)


def pack_data(count, sid, ts, samples, big_endian=True, utc_sec=None, sc12=False):
    """An IF data packet with stream ID. samples: (n, 2) int16 (I, Q) or n bus words Cat(I, Q). utc_sec: TSI 1 with
    these seconds, ts = the first sample's ticks (ts_words). sc12: the 12-bit packing (the top 12 bits of each rail;
    sc12_pack)."""
    iq = iq_array(samples)
    body = sc12_pack(iq) if sc12 else iq.astype(">i2" if big_endian else "<i2").tobytes()
    vrt = struct.pack(">IIIII", vrt_header(PT_DATA_SID, count, VRT_HDR_WORDS + len(body) // 4,
                                           TSI_OTHER if utc_sec is None else TSI_UTC), sid, *ts_words(ts, utc_sec))
    return vrt + body


def gain_field(stage1_db, stage2_db=0.0):
    """The 1-word gain field: stage 1 in [15:0], stage 2 in [31:16], each signed 16-bit 1/128 dB."""
    def q(db):
        v = int(round(db * 128))
        if not -32768 <= v <= 32767: raise VrtError("gain %r dB outside the field" % db)
        return v & 0xFFFF
    return (q(stage2_db) << 16) | q(stage1_db)


def gain_db(field):
    """(stage1_db, stage2_db) of a gain field."""
    def s(v): return (v - 0x10000 if v & 0x8000 else v) / 128
    return s(field & 0xFFFF), s((field >> 16) & 0xFFFF)


def pack_context(count, sid, ts, sample_rate_hz, if_offset_hz, change=True, big_endian=True, raw_fields=False,
                 rf_hz=0, gain=0, utc_sec=None, sc12=False):
    """An IF context packet with VrtStream's field set (CIF0). raw_fields: rate / offset / rf_hz already in the 64-bit
    fixed form. gain: the raw gain field (gain_field). An RF reference of 0 (not yet known) forces the change bit, as
    the gateware does. sc12: the payload format states the sc12 packing."""
    rate = sample_rate_hz if raw_fields else hz_fixed(sample_rate_hz)
    off = if_offset_hz if raw_fields else hz_fixed(if_offset_hz)
    rf = (rf_hz if raw_fields else hz_fixed(rf_hz)) & ((1 << 64) - 1)
    w1, w2 = payload_format(big_endian, sc12)
    vrt = struct.pack(">IIIII", vrt_header(PT_CONTEXT, count, CTX_VRT_WORDS, TSI_OTHER if utc_sec is None else TSI_UTC),
                      sid, *ts_words(ts, utc_sec))
    vrt += struct.pack(">IQQIQII", CIF0 | (CIF_CHANGE if change or rf == 0 else 0), rf, off & ((1 << 64) - 1),
                       gain & 0xFFFFFFFF, rate & ((1 << 64) - 1), w1, w2)
    return vrt


def _header(b, ptypes):
    if len(b) < HDR_BYTES: raise VrtError("runt packet of %d bytes" % len(b))
    hdr, sid, ints, th, tl = struct.unpack_from(">IIIII", b, 0)
    ptype, size = hdr >> 28, hdr & 0xFFFF
    if ptype not in ptypes: raise VrtError("packet type %d" % ptype)
    if 4 * size != len(b): raise VrtError("VRT size %d words but %d bytes" % (size, len(b)))
    tsi = (hdr >> 22) & 3
    if tsi not in (TSI_OTHER, TSI_UTC) or (hdr >> 20) & 3 != TSF_SAMPLES or (hdr >> 24) & 0xF:
        raise VrtError("unexpected header bits %08x" % hdr)
    if tsi == TSI_UTC and th:
        raise VrtError("UTC timestamp with %d ticks: a sample-count fraction rolls over at the second" % ((th << 32) | tl))
    # ts: the 64-bit fractional field = the sample counter (TSI 3) or the ticks since UTC second int_ts (TSI 1);
    # utc: (seconds, ticks) or None
    return dict(ptype=ptype, count=(hdr >> 16) & 15, size=size, sid=sid, tsi=tsi, tsf=(hdr >> 20) & 3,
                int_ts=ints, ts=(th << 32) | tl, utc=(ints, tl) if tsi == TSI_UTC else None)


def parse(buf, big_endian=True, sc12=False):
    """An IF data or context packet -> dict (ptype, count, size, sid, tsi, tsf, int_ts, ts, utc; data: iq ((n, 2)
    int16, decoded with `big_endian` / `sc12`, which the stream's context packet states; sc12 comes back at the sc16
    scale, value << 4); context: cif0, change, and for each field present (None when absent): rf_hz, if_offset_hz,
    gain (raw field), gain_db (stage 1, stage 2), sample_rate_hz (+ the raw 64-bit fields rf_raw, if_offset_raw,
    sample_rate_raw), payload_format, big_endian, sc12). Only the CIF0 fields listed in the module docstring are
    decoded; another CIF0 bit (or CIF1-7) is a VrtError. VrtError if malformed."""
    b = bytes(buf)
    d = _header(b, (PT_DATA_SID, PT_CONTEXT))
    body = b[HDR_BYTES:]
    if d["ptype"] == PT_DATA_SID:
        d["iq"] = sc12_unpack(body) if sc12 else \
            np.frombuffer(body, dtype=">i2" if big_endian else "<i2").astype(np.int16).reshape(-1, 2)
        return d
    if len(body) < 4: raise VrtError("context packet of %d bytes" % len(b))
    cif = struct.unpack_from(">I", body, 0)[0]
    known = CIF_CHANGE | CIF0
    if cif & ~known: raise VrtError("CIF0 %08x: fields not decoded here" % cif)
    want = 4 + 4 * sum(n for bit, n in _CTX_FIELDS if cif & bit)
    if len(body) != want: raise VrtError("context packet of %d bytes for CIF0 %08x" % (len(b), cif))
    f, p = {}, 4
    for bit, n in _CTX_FIELDS:
        if cif & bit:
            f[bit] = struct.unpack_from(">Q" if n == 2 else ">I", body, p)[0] if bit != CIF_PAYLOAD_FMT else \
                struct.unpack_from(">II", body, p)
            p += 4 * n
    rf, off, gain, rate, pf = (f.get(b_) for b_ in (CIF_RF_REF, CIF_IF_OFFSET, CIF_GAIN, CIF_SAMPLE_RATE,
                                                     CIF_PAYLOAD_FMT))
    d.update(cif0=cif, change=bool(cif & CIF_CHANGE),
             if_offset_hz=None if off is None else fixed_hz(off),
             sample_rate_hz=None if rate is None else fixed_hz(rate),
             rf_hz=None if rf is None else fixed_hz(rf), gain=gain, gain_db=None if gain is None else gain_db(gain),
             if_offset_raw=off, sample_rate_raw=rate, rf_raw=rf, payload_format=pf,
             big_endian=None if pf is None else not (pf[0] & PFMT_LE), sc12=None if pf is None else is_sc12(pf[0]))
    return d


def pack_ext_context(count, sid, ts, words, utc_sec=None):
    """An extension context packet (type 5, no class ID, TSM 0, TSF 1): the header words 0-4 and `words` (32-bit,
    big-endian on the wire) as its payload, whose meaning the application defines."""
    w = np.asarray(words, dtype=">u4")
    if VRT_HDR_WORDS + len(w) > 0xFFFF: raise VrtError("%d words: the packet size field is 16 bits" % len(w))
    hdr = vrt_header(PT_EXT_CONTEXT, count, VRT_HDR_WORDS + len(w), TSI_OTHER if utc_sec is None else TSI_UTC)
    return struct.pack(">IIIII", hdr, sid, *ts_words(ts, utc_sec)) + w.tobytes()


def parse_ext_context(buf):
    """An extension context packet -> dict (the header fields as parse, and words: the payload as a uint32 array)."""
    b = bytes(buf)
    d = _header(b, (PT_EXT_CONTEXT,))
    d["words"] = np.frombuffer(b, dtype=">u4", offset=HDR_BYTES).astype(np.uint32)
    return d


class LossTracker:
    """Host-side loss accounting for one port's packets: packets missed by the 4-bit count (kept per packet stream:
    one counter per (packet type, stream ID), as VITA 49 defines it; a stream's first packet sets its counter), samples
    missed by the timestamp jump. The timestamp counts `clock_hz` ticks for every
    stream, so a decimated stream's samples are clock_hz / rate ticks apart; the rate comes from the last context packet
    of that stream ID (1 tick per sample until one arrives).

    Two timestamp domains: TSI 3 = the 64-bit sample counter; TSI 1 = UTC (seconds, ticks since the second). In UTC the
    expected next timestamp rolls over at the second, whose length in ticks only a PPS measurement knows:
    `flat_of_utc(sec, ticks)` maps both onto the sample counter, exactly; without it each second counts `period` ticks
    (default clock_hz: a jump across a second boundary is then off by the clock error; within a second it is exact). A
    change of domain (UTC set or cleared) is a timestamp event, never loss (`domain_changes`)."""

    def __init__(self, clock_hz, flat_of_utc=None, period=None):
        self.clock_hz = clock_hz
        self.count = {}; self.next_ts = {}; self.ticks = {}
        self.flat_of_utc = flat_of_utc; self.period = clock_hz if period is None else period
        self.packets = 0; self.count_gaps = 0; self.lost_ticks = 0; self.lost_samples = 0; self.ts_events = 0
        self.domain_changes = 0

    def flat(self, d):
        """A data packet's first-sample timestamp on one axis: the sample counter, or UTC mapped as above."""
        utc = d.get("utc")
        if utc is None: return d["ts"]
        if self.flat_of_utc is not None: return self.flat_of_utc(*utc)
        return utc[0] * self.period + utc[1]

    def on(self, d):
        self.packets += 1
        sid = d["sid"]
        key = (d["ptype"], sid)
        prev = self.count.get(key)
        if prev is not None and d["count"] != (prev + 1) & 15:
            self.count_gaps += 1
        self.count[key] = d["count"]
        if d["ptype"] == PT_CONTEXT:
            if d["sample_rate_hz"]: self.ticks[sid] = self.clock_hz / d["sample_rate_hz"]
            return
        t = self.ticks.get(sid, 1)
        u = d.get("utc") is not None
        f = self.flat(d)
        nx = self.next_ts.get(sid)                       # (utc domain, next expected flat)
        if nx is not None and nx[0] != u:
            self.domain_changes += 1; self.ts_events += 1
        elif nx is not None and abs(f - nx[1]) >= t / 2:
            self.ts_events += 1
            if f > nx[1]:
                self.lost_ticks += f - nx[1]; self.lost_samples += int(round((f - nx[1]) / t))
        self.next_ts[sid] = (u, f + len(d["iq"]) * t)
