"""The tolerant reader (`read`) and the DIFI profile packers (`difi`): layouts word for word, and every packet the
codec or the DIFI packers build reads back with the right fields."""
import struct

import numpy as np
import pytest

from amaranth_vrt import codec as V, difi as D, read as R


def _tone(n):
    k = np.arange(n)
    return np.stack([np.round(8000 * np.cos(2 * np.pi * k / 16)), np.round(8000 * np.sin(2 * np.pi * k / 16))],
                    1).astype(np.int16)


def test_read_takes_every_codec_packet():
    iq = _tone(8)
    d = R.read(V.pack_data(3, 7, 1 << 40, iq))
    assert (d["ptype"], d["sid"], d["class_id"], d["tsi"], d["tsf"], d["int_ts"], d["frac_ts"], d["trailer"]) == \
        (1, 7, None, 3, 1, 0, 1 << 40, None)
    assert d["payload"] == iq.astype(">i2").tobytes()
    c = R.read(V.pack_context(4, 7, 9, 2e6, -1.5e6, rf_hz=2.4e9, gain=V.gain_field(40.5), change=False))
    assert c["cif0"] == V.CIF0 and not c["change"] and c["rest"] == b""
    f = c["fields"]
    assert (f["rf_reference"], f["if_band_offset"], f["sample_rate"], f["gain"]) == (2.4e9, -1.5e6, 2e6, (40.5, 0.0))
    pf = f["payload_format"]
    assert not pf["packing_link_efficient"] and pf["real_complex"] == 1 and pf["item_size_minus_1"] == 15
    assert R.read(V.pack_context(0, 0, 0, 1, 0, sc12=True))["fields"]["payload_format"]["packing_link_efficient"]
    e = R.read(V.pack_ext_context(1, 0x100, 5, [1, 2, 3]))
    assert e["ptype"] == 5 and e["payload"] == struct.pack(">III", 1, 2, 3)
    u = R.read(V.pack_data(0, 1, 77, iq, utc_sec=1_700_000_000))
    assert (u["tsi"], u["int_ts"], u["frac_ts"]) == (1, 1_700_000_000, 77)


def test_read_untimed_trailer_class_id_and_reserved_bits():
    # untimed data packet with a trailer, the header bits 25/24 set (as UHD's SOB/EOB): reported, not refused
    hdr = (1 << 28) | (1 << 26) | (1 << 25) | (1 << 24) | (5 << 16) | 5
    b = struct.pack(">IIIII", hdr, 9, 0x00010002, 0x00030004, 0xDEADBEEF)
    d = R.read(b)
    assert (d["tsi"], d["tsf"], d["int_ts"], d["frac_ts"]) == (0, 0, None, None)
    assert d["trailer"] == 0xDEADBEEF and d["bit25"] and d["bit24"] and d["payload"] == bytes.fromhex("0001000200030004")
    # type 0 (no stream ID) with a class ID
    hdr = (0 << 28) | (1 << 27) | 4
    d = R.read(struct.pack(">IIII", hdr, 0x0812345F, 0x00020003, 0x11112222))
    assert d["sid"] is None and d["class_id"] == dict(pad_bits=1, oui=0x12345F, info_class=2, packet_class=3)
    assert d["payload"] == bytes.fromhex("11112222")
    with pytest.raises(R.ReadError):
        R.read(b[:-4])
    with pytest.raises(R.ReadError):
        R.read(struct.pack(">I", (6 << 28) | 1))                     # command packets are not read here


def test_read_context_with_unknown_sized_fields_and_cif1():
    # bandwidth (29), temperature (18), state/event (16) around the known fields: positions found by size
    cif0 = (1 << 29) | (1 << 27) | (1 << 18) | (1 << 16)
    body = struct.pack(">IQQII", cif0, V.hz_fixed(5e6), V.hz_fixed(915e6), 0x0000_0640, 0xA00A0000)
    hdr = V.vrt_header(V.PT_CONTEXT, 0, 5 + len(body) // 4)
    c = R.read(struct.pack(">IIIII", hdr, 1, 0, 0, 0) + body)["fields"]
    assert c["bandwidth"] == 5e6 and c["rf_reference"] == 915e6 and c["temperature"] == 25.0
    assert c["state_event"] == 0xA00A0000
    # CIF1 enabled: its word sits right after CIF0, the CIF0 fields after it, the CIF1 fields in `rest`
    cif0 = (1 << 21) | (1 << 1)
    body = struct.pack(">IIQI", cif0, 0x0000000C, V.hz_fixed(1e6), 0x4)
    hdr = V.vrt_header(V.PT_CONTEXT, 0, 5 + len(body) // 4)
    d = R.read(struct.pack(">IIIII", hdr, 1, 0, 0, 0) + body)
    assert d["cifs"] == {1: 0x0000000C} and d["fields"]["sample_rate"] == 1e6 and d["rest"] == struct.pack(">I", 4)


def test_difi_data_layout():
    iq = _tone(356)
    b = D.pack_data(5, 1, 1000, iq, utc_sec=1_798_000_000)
    hdr, sid, c0, c1, ints, fh, fl = struct.unpack_from(">7I", b)
    assert hdr == (1 << 28) | (1 << 27) | (1 << 22) | (1 << 20) | (5 << 16) | 363 and sid == 1
    assert (c0, c1) == (D.DIFI_OUI, 0x00020002) and (ints, fh, fl) == (1_798_000_000, 0, 1000)
    assert b[28:] == V.pack_data(5, 1, 1000, iq)[20:]                # the payload is codec's
    d = R.read(b)
    assert d["class_id"] == dict(pad_bits=0, oui=D.DIFI_OUI, info_class=2, packet_class=2)
    # sc12: zero-fill bits recorded in the class ID's pad field (5 samples = 120 bits in 4 words: 8 bits)
    s = R.read(D.pack_data(0, 1, 0, iq[:5], sc12=True))
    assert s["class_id"]["pad_bits"] == 8 and s["tsi"] == V.TSI_OTHER and len(s["payload"]) == 16
    assert D.pack_data(0, 1, 0, iq[:2], big_endian=False)[28:32] == iq[:1].astype("<i2").tobytes()


def test_difi_context_layout():
    b = D.pack_context(2, 1, 1000, 60e6, 1.25e6, 2440e6, change=True, utc_sec=7, ref_level_dbm=-10, gain=0)
    assert len(b) == 4 * D.CONTEXT_WORDS == 108
    hdr = struct.unpack_from(">I", b)[0]
    assert hdr >> 28 == 4 and hdr >> 27 & 1 and not hdr >> 24 & 1 and (hdr >> 20) & 3 == 1 and hdr & 0xFFFF == 27
    assert struct.unpack_from(">II", b, 8) == (D.DIFI_OUI, 0x00020003)
    assert struct.unpack_from(">I", b, 28)[0] == 0xFBB98000
    d = R.read(b)
    f = d["fields"]
    assert d["change"] and f["reference_point"] == 100 and f["bandwidth"] == 60e6 and f["if_reference"] == 0
    assert (f["rf_reference"], f["if_band_offset"], f["sample_rate"]) == (2440e6, 1.25e6, 60e6)
    assert f["reference_level"] == -10 and f["gain"] == (0.0, 0.0) and f["timestamp_adjustment"] == 0
    assert f["payload_format"]["packing_link_efficient"] and f["payload_format"]["item_packing_size_minus_1"] == 15
    assert d["rest"] == b""
    assert struct.unpack_from(">I", D.pack_context(0, 1, 0, 1e6, change=False), 28)[0] == 0x7BB98000
    assert R.read(D.pack_context(0, 1, 0, 1e6, sc12=True))["fields"]["payload_format"]["item_size_minus_1"] == 11


def test_difi_version_layout():
    b = D.pack_version(1, 1, 1_798_000_000, year=2026, day=359, revision=3)
    w = struct.unpack(">11I", b)
    assert w[0] == (4 << 28) | (1 << 27) | (1 << 24) | (1 << 22) | (2 << 20) | (1 << 16) | 11
    assert (w[2], w[3]) == (D.DIFI_OUI, 0x00010004) and w[4] == 1_798_000_000
    assert w[7:10] == (0x2, 0x0000000C, 0x4) and w[10] == (26 << 25) | (359 << 16) | (3 << 10)
    d = R.read(b)
    assert d["tsm"] and d["cifs"] == {1: 0xC} and d["rest"] == struct.pack(">II", 4, w[10])
    with pytest.raises(V.VrtError):
        D.pack_version(0, 1, 0, day=0)
