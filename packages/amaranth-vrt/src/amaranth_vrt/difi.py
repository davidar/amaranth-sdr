"""DIFI profile packets (IEEE-ISTO Std 4900, DIFI 1.2.1, sample-count classes) as bytes, beside the plain VRT packets
of `codec`. DIFI is a constrained VITA 49.2 profile: every packet carries a class ID with the DIFI OUI 0x6A621E, the
context packet has a fixed field set (27 words), and a version context packet is sent alongside. This module builds
the sample-count flavour, which fits a free-running sample counter: information class 0x0002 (data plane, sample
count timestamps), data packet class 0x0002 (TSF 1), context packet class 0x0003 (TSF 1, TSM 0), and the version
context packet (information class 0x0001, packet class 0x0004, TSF 2 picoseconds, TSM 1).

What differs from `codec.pack_data` / `pack_context` on the wire:

  data      word 0 C = 1 (class ID present), words 2-3 the class ID (pad bits, OUI; information class, packet
            class), then the timestamps and the payload as before (7-word prologue instead of 5). The payload format
            declares link-efficient packing, which for sc16 is bit-identical to processing-efficient (two 16-bit
            items fill each word exactly); sc12 was link-efficient already.
  context   class ID, CIF0 0xFBB98000 (change) / 0x7BB98000 with the fields reference point, bandwidth, IF
            reference frequency, RF reference frequency, IF band offset, reference level, gain, sample rate,
            timestamp adjustment, timestamp calibration time, state / event indicators, payload format: 27 words.
  version   11 words: CIF0 0x80000002 / 0x00000002 (CIF1 enabled), CIF1 0x0000000C, V49 spec version 4, the
            version information word (year - 2000, day of year, revision, type 0, ICD version 0).

The DIFI standard is a free document behind a registration form and was not at hand when this was written: the
layouts and value rules here are the ones the DIFI Consortium's own tools check (DIFI-Certification's
packet_definitions/difi_*_v1_2_1.py, its Wireshark dissector, gr-difi), and every packet built here passes
DIFI-Certification's certify_source.py (docs/INTEROP.md). Field encodings shared with plain VRT (radix-20
frequencies, the gain word, the payload format) are codec's.
"""
import struct

from . import codec as C

__all__ = ["DIFI_OUI", "INFO_SAMPLE_COUNT", "INFO_VERSION", "PCC_DATA_SAMPLE_COUNT", "PCC_CONTEXT_SAMPLE_COUNT",
           "PCC_VERSION", "CIF0_DIFI", "CONTEXT_WORDS", "VERSION_WORDS", "REF_POINTS", "class_id_words",
           "pack_data", "pack_context", "pack_version", "payload_format"]

DIFI_OUI = 0x6A621E
INFO_SAMPLE_COUNT, INFO_VERSION = 0x0002, 0x0001
PCC_DATA_SAMPLE_COUNT, PCC_CONTEXT_SAMPLE_COUNT, PCC_VERSION = 0x0002, 0x0003, 0x0004
# reference point, bandwidth, IF ref, RF ref, IF band offset, reference level, gain, sample rate, timestamp
# adjustment, timestamp calibration time, state / event indicators, payload format
CIF0_DIFI = 0x7BB98000
CONTEXT_WORDS = 27
VERSION_WORDS = 11
REF_POINTS = {"if": 100, "rf": 75, "antenna": 25, "air": 15}      # the values DIFI's checkers accept
TSF_PICOSECONDS = 2


def class_id_words(info_class, packet_class, pad_bits=0, oui=DIFI_OUI):
    """The two class ID words: [31:27] pad bits, [23:0] OUI; [31:16] information class, [15:0] packet class."""
    assert 0 <= pad_bits < 32
    return (pad_bits << 27) | (oui & 0xFFFFFF), ((info_class & 0xFFFF) << 16) | (packet_class & 0xFFFF)


def _header(ptype, count, size_words, tsi, tsf, tsm=False):
    if tsi == 0: raise C.VrtError("DIFI packets carry an integer timestamp (TSI 0 is not allowed)")
    return (ptype << 28) | (1 << 27) | (int(tsm) << 24) | (tsi << 22) | (tsf << 20) | ((count & 15) << 16) | \
        (size_words & 0xFFFF)


def payload_format(sc12=False):
    """DIFI's payload format: link-efficient packing (required), complex cartesian, signed fixed point, item packing
    field size = data item size (16 or 12 bits), repeat count and vector size 1 (stored as 0)."""
    n = 12 if sc12 else 16
    return (1 << 31) | (1 << 29) | ((n - 1) << 6) | (n - 1), 0


def pack_data(count, sid, ts, samples, utc_sec=None, sc12=False, big_endian=True):
    """A DIFI sample-count data packet (information class 0x0002, packet class 0x0002): `codec.pack_data`'s payload and
    timestamps behind a 7-word prologue. utc_sec: TSI 1 with these seconds and ts the samples since that second;
    else TSI 3 (other) with the 64-bit sample counter. sc16 components are big-endian (DIFI and VITA both);
    big_endian False writes them little-endian with nothing in the packet saying so, which is only for a receiver
    known to read them in host order on a little-endian host (gr-difi's source block does: docs/INTEROP.md)."""
    iq = C.iq_array(samples)
    assert big_endian or not sc12, "sc12 is big-endian only"
    body = C.sc12_pack(iq) if sc12 else iq.astype(">i2" if big_endian else "<i2").tobytes()
    pad = (32 * (len(body) // 4) - 24 * len(iq)) if sc12 else 0
    n = 7 + len(body) // 4
    tsi = C.TSI_OTHER if utc_sec is None else C.TSI_UTC
    vrt = struct.pack(">IIII", _header(C.PT_DATA_SID, count, n, tsi, C.TSF_SAMPLES), sid,
                      *class_id_words(INFO_SAMPLE_COUNT, PCC_DATA_SAMPLE_COUNT, pad))
    return vrt + struct.pack(">III", *C.ts_words(ts, utc_sec)) + body


def pack_context(count, sid, ts, sample_rate_hz, if_offset_hz=0.0, rf_hz=0.0, change=True, bandwidth_hz=None,
                 ref_level_dbm=0.0, gain=0, ref_point="if", if_reference_hz=0.0, state_event=0, utc_sec=None,
                 sc12=False):
    """A DIFI sample-count context packet (information class 0x0002, packet class 0x0003), 27 words. bandwidth_hz
    defaults to the sample rate; gain is codec's raw gain word (DIFI asks for 0 there and the reference level used
    instead); ref_point one of REF_POINTS (or the raw value). The reference level sits in [15:0] of its word, as VITA
    defines it (see docs/INTEROP.md for a checker that reads [31:16])."""
    rp = REF_POINTS.get(ref_point, ref_point)
    bw = sample_rate_hz if bandwidth_hz is None else bandwidth_hz
    lvl = int(round(ref_level_dbm * 128))
    if not -32768 <= lvl <= 32767: raise C.VrtError("reference level %r dBm outside the field" % ref_level_dbm)
    tsi = C.TSI_OTHER if utc_sec is None else C.TSI_UTC
    vrt = struct.pack(">IIII", _header(C.PT_CONTEXT, count, CONTEXT_WORDS, tsi, C.TSF_SAMPLES), sid,
                      *class_id_words(INFO_SAMPLE_COUNT, PCC_CONTEXT_SAMPLE_COUNT))
    vrt += struct.pack(">III", *C.ts_words(ts, utc_sec))
    m64 = (1 << 64) - 1
    vrt += struct.pack(">IIQQQQIIQQIIII", CIF0_DIFI | (C.CIF_CHANGE if change else 0), rp, C.hz_fixed(bw) & m64,
                       C.hz_fixed(if_reference_hz) & m64, C.hz_fixed(rf_hz) & m64, C.hz_fixed(if_offset_hz) & m64,
                       lvl & 0xFFFF, gain & 0xFFFFFFFF, C.hz_fixed(sample_rate_hz) & m64, 0, 0, state_event & 0xFFFFFFFF,
                       *payload_format(sc12))
    assert len(vrt) == 4 * CONTEXT_WORDS
    return vrt


def pack_version(count, sid, utc_sec, picoseconds=0, year=2026, day=1, revision=0, change=False, tsi=C.TSI_UTC):
    """A DIFI version context packet (information class 0x0001, packet class 0x0004), 11 words: TSF 2 (picoseconds),
    TSM 1 (coarse), CIF1 0x0000000C, V49 spec version 4 (VITA 49.2), the version word for the sender's build (year,
    day of year 1-366, revision 0-63; type 0, ICD version 0)."""
    if not (2000 <= year < 2128 and 1 <= day <= 366 and 0 <= revision < 64): raise C.VrtError("version fields")
    hdr = _header(C.PT_CONTEXT, count, VERSION_WORDS, tsi, TSF_PICOSECONDS, tsm=True)
    vw = ((year - 2000) << 25) | (day << 16) | (revision << 10)
    return struct.pack(">IIIIIQIIII", hdr, sid, *class_id_words(INFO_VERSION, PCC_VERSION), utc_sec & 0xFFFFFFFF,
                       picoseconds, (C.CIF_CHANGE if change else 0) | 0x2, 0x0000000C, 0x00000004, vw)
