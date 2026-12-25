"""A tolerant VITA 49 reader for packets from other sources: any packet type (0-5), with or without a class ID, any
TSI / TSF, data packets with a trailer, and context packets with any CIF0 field. `codec.parse` stays the strict
reader of the packets `VrtStream` sends (it refuses anything else on purpose, so a malformed packet from the gateware
is never read silently); `read` is for the other direction: a DIFI source, a third-party VRT radio, a capture.

    from amaranth_vrt import read
    p = read.read(datagram)
    p["ptype"], p["sid"], p["class_id"], p["fields"]["sample_rate"], p["payload"]

Context fields: every CIF0 field is located by its size, so the ones after an unknown-but-sized field are still
found; the radix-20 frequencies, the reference level, the two gain stages, the payload format and the state / event
word are decoded, the rest are returned as raw words. A context packet that enables CIF1, CIF2, CIF3 or CIF7 has its
CIF0 fields decoded only when the extra CIF words come before them (VITA 49.2's order: CIF0, then the enabled CIF1,
CIF2, CIF3, CIF7 words, then the fields of CIF0, CIF1, ...); the CIF1+ fields themselves are left raw in
`p["rest"]`.

Field sizes and positions follow the published descriptions of VITA 49.0 / 49.2 that Wireshark's vrt dissector,
libvrt and vita49-rs implement (the standards themselves were not consulted); docs/INTEROP.md lists the tools this
was checked against.
"""
import struct

from . import codec as C

__all__ = ["CIF0_FIELDS", "read", "payload_format_fields", "ReadError"]


class ReadError(C.VrtError):
    pass


# CIF0 bit -> (name, words); None words = a field whose length it carries itself
CIF0_FIELDS = (
    (30, "reference_point", 1), (29, "bandwidth", 2), (28, "if_reference", 2), (27, "rf_reference", 2),
    (26, "rf_reference_offset", 2), (25, "if_band_offset", 2), (24, "reference_level", 1), (23, "gain", 1),
    (22, "over_range_count", 1), (21, "sample_rate", 2), (20, "timestamp_adjustment", 2),
    (19, "timestamp_calibration", 1), (18, "temperature", 1), (17, "device_id", 2), (16, "state_event", 1),
    (15, "payload_format", 2), (14, "formatted_gps", 11), (13, "formatted_ins", 11), (12, "ecef_ephemeris", 13),
    (11, "relative_ephemeris", 13), (10, "ephemeris_ref_id", 1), (9, "gps_ascii", None),
    (8, "context_association_lists", None),
)
_RADIX20_UNSIGNED = ("bandwidth", "rf_reference", "sample_rate")
_RADIX20_SIGNED = ("if_reference", "rf_reference_offset", "if_band_offset")
_CIF_EXTRA_BITS = (1, 2, 3, 7)          # CIF1, CIF2, CIF3, CIF7 enables in CIF0


def _s16(v): return v - 0x10000 if v & 0x8000 else v


def payload_format_fields(w1, w2):
    """The data packet payload format (2 words) as named fields; sizes as stored (the `_minus_1` ones are one less than
    the size they describe, as in the packet)."""
    return dict(packing_link_efficient=bool(w1 >> 31 & 1), real_complex=(w1 >> 29) & 3, item_format=(w1 >> 24) & 0x1F,
                repeat_indicator=bool(w1 >> 23 & 1), event_tag_size=(w1 >> 20) & 7, channel_tag_size=(w1 >> 16) & 0xF,
                item_fraction_size=(w1 >> 12) & 0xF, item_packing_size_minus_1=(w1 >> 6) & 0x3F,
                item_size_minus_1=w1 & 0x3F, repeat_count_minus_1=(w2 >> 16) & 0xFFFF, vector_size_minus_1=w2 & 0xFFFF)


def _words(b, n, at):
    if at + 4 * n > len(b): raise ReadError("field runs past the packet (%d words at byte %d of %d)" % (n, at, len(b)))
    return struct.unpack_from(">%dI" % n, b, at)


def _context_fields(b, at, end):
    cif0 = _words(b, 1, at)[0]; at += 4
    extra = [k for k in _CIF_EXTRA_BITS if cif0 >> k & 1]
    cifs = {}
    for k in extra:                       # 49.2: the enabled CIF words follow CIF0 before any field
        cifs[k] = _words(b, 1, at)[0]; at += 4
    fields, raw = {}, {}
    for bit, name, n in CIF0_FIELDS:
        if not cif0 >> bit & 1: continue
        if n is None:
            # GPS ASCII: OUI word, then a word count, then that many words; association lists: two words of counts
            if name == "gps_ascii":
                hdr = _words(b, 2, at); n = 2 + hdr[1]
            else:
                hdr = _words(b, 2, at)
                src, sys_ = hdr[0] & 0x1FF, hdr[0] >> 16 & 0x1FF
                vec, asy = hdr[1] & 0xFFFF, hdr[1] >> 16 & 0x7FFF
                n = 2 + src + sys_ + vec + asy * (2 if hdr[1] >> 31 & 1 else 1)
        w = _words(b, n, at); at += 4 * n
        raw[name] = w
        if name in _RADIX20_UNSIGNED: fields[name] = ((w[0] << 32) | w[1]) / (1 << C.RADIX)
        elif name in _RADIX20_SIGNED: fields[name] = C.fixed_hz((w[0] << 32) | w[1])
        elif name == "reference_level": fields[name] = _s16(w[0] & 0xFFFF) / 128
        elif name == "gain": fields[name] = C.gain_db(w[0])
        elif name == "temperature": fields[name] = _s16(w[0] & 0xFFFF) / 64
        elif name == "payload_format": fields[name] = payload_format_fields(*w)
        elif name in ("reference_point", "over_range_count", "timestamp_calibration", "state_event",
                      "ephemeris_ref_id"):
            fields[name] = w[0]
        elif name == "timestamp_adjustment": fields[name] = (w[0] << 32) | w[1]
        else: fields[name] = w
    if at > end: raise ReadError("context fields run past the packet")
    return dict(cif0=cif0, change=bool(cif0 >> 31 & 1), cifs=cifs, fields=fields, raw=raw, rest=b[at:end])


def read(buf):
    """One VITA 49 packet (bytes, big-endian words, exactly one packet) -> dict: ptype, class_id (None or dict oui,
    info_class, packet_class, pad_bits), count, size, tsi, tsf, tsm (context) or indicators (data: bits 26-24 as
    trailer, bit 25, bit 24), sid (None for types 0 / 2), int_ts, frac_ts (None when absent), trailer (data, None when
    absent), payload (data: the sample bytes; extension context: the application words as bytes), and for IF context
    (type 4): cif0, change, cifs, fields, raw, rest. ReadError if the packet is malformed."""
    b = bytes(buf)
    if len(b) < 4 or len(b) % 4: raise ReadError("packet of %d bytes" % len(b))
    hdr = struct.unpack_from(">I", b, 0)[0]
    ptype, size = hdr >> 28, hdr & 0xFFFF
    if ptype > 5: raise ReadError("packet type %d (command packets are not read here)" % ptype)
    if 4 * size != len(b): raise ReadError("VRT size %d words but %d bytes" % (size, len(b)))
    has_c, tsi, tsf = bool(hdr >> 27 & 1), (hdr >> 22) & 3, (hdr >> 20) & 3
    d = dict(ptype=ptype, count=(hdr >> 16) & 15, size=size, tsi=tsi, tsf=tsf, header=hdr)
    if ptype <= 3:
        d["trailer_bit"] = bool(hdr >> 26 & 1); d["bit25"] = bool(hdr >> 25 & 1); d["bit24"] = bool(hdr >> 24 & 1)
    else:
        d["tsm"] = bool(hdr >> 24 & 1)
    at = 4
    d["sid"] = None
    if ptype not in (0, 2):
        d["sid"] = _words(b, 1, at)[0]; at += 4
    d["class_id"] = None
    if has_c:
        w0, w1 = _words(b, 2, at); at += 8
        d["class_id"] = dict(pad_bits=w0 >> 27, oui=w0 & 0xFFFFFF, info_class=w1 >> 16, packet_class=w1 & 0xFFFF)
    d["int_ts"] = None
    if tsi:
        d["int_ts"] = _words(b, 1, at)[0]; at += 4
    d["frac_ts"] = None
    if tsf:
        hi, lo = _words(b, 2, at); at += 8; d["frac_ts"] = (hi << 32) | lo
    end = len(b)
    d["trailer"] = None
    if ptype <= 3 and d["trailer_bit"]:
        if end - 4 < at: raise ReadError("trailer bit set in a packet with no room for one")
        d["trailer"] = struct.unpack_from(">I", b, end - 4)[0]; end -= 4
    if ptype == 4:
        if end - at < 4: raise ReadError("context packet without CIF0")
        d.update(_context_fields(b, at, end))
        d["payload"] = b""
    else:
        d["payload"] = b[at:end]
    return d
