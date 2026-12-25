"""The pure-Python VRT codec: header and field layout byte for byte, sc12 packing, parse of every field and of field
subsets, extension context packets, the loss tracker in both timestamp domains."""
import struct

import numpy as np
import pytest

from amaranth_vrt import codec as V

FS = 60_000_000


def test_data_packet_layout_and_round_trip():
    iq = np.array([[1, -2], [32767, -32768], [0x1234, 0x5678]], dtype=np.int16)
    b = V.pack_data(5, 3, 1 << 40, iq)
    # type 1, TSI 3, TSF 1, count 5, size 5 + 3; I then Q, each big-endian
    assert b[:4] == bytes.fromhex("10d50008") and len(b) == 20 + 12 and b[20:24] == bytes.fromhex("0001fffe")
    assert b[4:8] == (3).to_bytes(4, "big") and b[8:12] == bytes(4) and b[12:20] == (1 << 40).to_bytes(8, "big")
    p = V.parse(b)
    assert (p["ptype"], p["count"], p["sid"], p["ts"], p["int_ts"], p["utc"]) == (1, 5, 3, 1 << 40, 0, None)
    assert np.array_equal(p["iq"], iq)
    le = V.pack_data(5, 3, 7, iq, big_endian=False)
    assert le[20:24] == bytes.fromhex("0100feff") and np.array_equal(V.parse(le, big_endian=False)["iq"], iq)
    words = (iq[:, 0].astype(np.uint16).astype(np.uint32) | (iq[:, 1].astype(np.uint16).astype(np.uint32) << 16))
    assert V.pack_data(5, 3, 1 << 40, words) == b                      # bus words Cat(I, Q) give the same packet
    with pytest.raises(V.VrtError):
        V.parse(b[:-4])
    with pytest.raises(V.VrtError):
        V.parse(b[:12])


def test_context_packet_fields():
    c = V.parse(V.pack_context(6, 2, 99, 2e6, -3.5e6, change=False, rf_hz=2400e6 + 0.5, gain=V.gain_field(40.25)))
    assert c["cif0"] == V.CIF0 == 0x0AA08000 and not c["change"] and c["sample_rate_hz"] == 2e6
    assert c["if_offset_hz"] == -3.5e6 and c["big_endian"] and not c["sc12"]
    assert c["rf_hz"] == 2400e6 + 0.5 and c["gain"] == 0x00001420 and c["gain_db"] == (40.25, 0.0)
    assert len(V.pack_context(0, 0, 0, 1, 0)) == V.CTX_PAYLOAD_BYTES == 60
    assert V.gain_db(V.gain_field(-3.5, 1)) == (-3.5, 1.0)
    with pytest.raises(V.VrtError):
        V.gain_field(300)
    z = V.parse(V.pack_context(0, 0, 0, 1, 0, change=False))          # RF reference unknown (0): change indicator
    assert z["change"] and z["rf_hz"] == 0 and z["gain"] == 0
    assert V.parse(V.pack_context(0, 0, 0, 1, 0, big_endian=False))["big_endian"] is False
    assert V.hz_fixed(-1) == (1 << 64) - (1 << 20) and V.fixed_hz(V.hz_fixed(-1.25)) == -1.25
    assert V.max_samples(1452) == 358


def test_context_field_subset_and_unknown_fields():
    """parse decodes any subset of its CIF0 fields (absent ones None) and refuses a field it does not know."""
    hdr = V.vrt_header(V.PT_CONTEXT, 1, V.VRT_HDR_WORDS + 1 + 2)
    pkt = struct.pack(">IIIIII", hdr, 9, 0, 0, 5, V.CIF_SAMPLE_RATE) + struct.pack(">Q", V.hz_fixed(1e6))
    c = V.parse(pkt)
    assert c["sample_rate_hz"] == 1e6 and c["rf_hz"] is None and c["payload_format"] is None and c["sc12"] is None
    bad = struct.pack(">IIIIII", V.vrt_header(V.PT_CONTEXT, 1, 7), 9, 0, 0, 5, 1 << 29) + bytes(4)
    with pytest.raises(V.VrtError):
        V.parse(bad)
    with pytest.raises(V.VrtError):                                    # length disagrees with the CIF0 fields
        V.parse(struct.pack(">IIIIII", V.vrt_header(V.PT_CONTEXT, 1, 6), 9, 0, 0, 5, V.CIF_SAMPLE_RATE))


def test_sc12_packing():
    """4 samples in 3 big-endian words, I then Q, top 12 bits of each rail, MSB first, zero fill; n % 4 == 3 is refused
    (it would read back as n + 1 items)."""
    iq = np.array([[0x7FF0, -0x8000], [0x1230, -16], [0x0010, 0x4560], [-0x7FF0, 0x0AB0]], dtype=np.int16)
    body = V.sc12_pack(iq)
    assert body == bytes.fromhex("7ff800123fff0014568010ab")
    assert np.array_equal(V.sc12_unpack(body), iq & ~0xF)
    for n in (1, 2, 4, 5, 6, 8, 9):
        x = (np.arange(2 * n, dtype=np.int32).reshape(-1, 2) * 4099 - 30000).astype(np.int16)
        b = V.sc12_pack(x)
        assert len(b) == 4 * V.sc12_words(n) and V.sc12_samples(len(b) // 4) == n
        assert np.array_equal(V.sc12_unpack(b), x & ~0xF)
    with pytest.raises(V.VrtError):
        V.sc12_pack(np.zeros((3, 2), np.int16))
    pkt = V.pack_data(1, 0, 5, iq, sc12=True)
    assert len(pkt) == 20 + 12 and pkt[:4] == bytes.fromhex("10d10008")
    c = V.parse(V.pack_context(0, 0, 0, 1, 0, sc12=True))
    assert c["sc12"] and V.is_sc12(c["payload_format"][0]) and not V.is_sc12(V.payload_format()[0])
    assert np.array_equal(V.parse(pkt, sc12=True)["iq"], iq & ~0xF)


def test_utc_timestamps():
    b = V.pack_data(2, 1, 123456, np.zeros((4, 2), np.int16), utc_sec=1_700_000_000)
    assert b[:4] == bytes.fromhex("10520009")           # TSI 1
    p = V.parse(b)
    assert p["utc"] == (1_700_000_000, 123456) and p["tsi"] == V.TSI_UTC and p["ts"] == 123456
    bad = bytearray(b); bad[12] = 1                     # a UTC sample-count fraction never reaches 2^32
    with pytest.raises(V.VrtError):
        V.parse(bytes(bad))
    c = V.parse(V.pack_context(3, 1, 5, 1e6, 0, utc_sec=7))
    assert c["utc"] == (7, 5)


def test_extension_context():
    w = np.arange(10, dtype=np.uint32) * 0x01020304
    d = V.pack_ext_context(7, 0x101, 0x123456789A, w)
    assert d[:4] == bytes([0x50, 0xD7, 0x00, 15]) and len(d) == 20 + 40
    assert d[4:8] == (0x101).to_bytes(4, "big") and d[12:20] == (0x123456789A).to_bytes(8, "big")
    assert d[20:24] == (0).to_bytes(4, "big") and d[24:28] == (0x01020304).to_bytes(4, "big")
    p = V.parse_ext_context(d)
    assert (p["ptype"], p["count"], p["sid"], p["ts"]) == (5, 7, 0x101, 0x123456789A) and (p["words"] == w).all()
    u = V.parse_ext_context(V.pack_ext_context(1, 2, 99, [1, 2], utc_sec=5))
    assert u["utc"] == (5, 99) and list(u["words"]) == [1, 2]
    with pytest.raises(V.VrtError):
        V.parse_ext_context(V.pack_data(0, 0, 0, np.zeros((1, 2), np.int16)))   # an IF data packet
    with pytest.raises(V.VrtError):
        V.parse(d)                                                              # parse takes IF data / context only


def test_loss_tracker_count_and_timestamp():
    t = V.LossTracker(FS)
    t.on(V.parse(V.pack_context(0, 2, 0, 2e6, 0)))                    # 30 ticks per sample
    for cnt, ts in ((1, 0), (2, 30 * 100), (4, 30 * 300)):
        t.on(V.parse(V.pack_data(cnt, 2, ts, np.zeros((100, 2), np.int16))))
    assert t.count_gaps == 1 and t.lost_samples == 100 and t.ts_events == 1 and t.lost_ticks == 3000


def test_loss_tracker_counts_per_packet_stream():
    """The 4-bit count runs per (packet type, stream ID): interleaved streams that each count 0, 1, 2 are no gap;
    a packet missing from one stream is one gap."""
    t = V.LossTracker(FS)
    z = np.zeros((10, 2), np.int16)
    for k in range(3):
        for sid in (0, 3):
            t.on(V.parse(V.pack_context(k, sid, 10 * k, FS, 0)))
            t.on(V.parse(V.pack_data(k, sid, 10 * k, z)))
    assert t.count_gaps == 0
    t.on(V.parse(V.pack_data(4, 3, 30, z)))                               # stream (data, 3): count 3 missing
    t.on(V.parse(V.pack_context(3, 3, 40, FS, 0)))                       # stream (context, 3): in order
    assert t.count_gaps == 1


def test_loss_tracker_utc_domain():
    """Across a UTC second: exact with a map of (seconds, ticks) onto the counter, `period` ticks per second without;
    a change of domain is an event, never loss."""
    per = 1000
    flat = lambda s, t: s * per + t
    for lt in (V.LossTracker(FS, flat_of_utc=flat), V.LossTracker(FS, period=per)):
        z = np.zeros((100, 2), np.int16)
        lt.on(V.parse(V.pack_data(0, 0, 900, z, utc_sec=1)))
        lt.on(V.parse(V.pack_data(1, 0, 100, z, utc_sec=2)))          # 1900 -> 2100: 100 samples lost
        assert lt.lost_samples == 100 and lt.ts_events == 1
        lt.on(V.parse(V.pack_data(2, 0, 5000, z)))                    # back to the sample counter
        assert lt.domain_changes == 1 and lt.lost_samples == 100
