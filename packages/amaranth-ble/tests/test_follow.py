"""The connection follower model (amaranth_ble.follow): the CONNECT_IND and control PDU parsers, the event predictor's
timing, re-anchoring, the two update procedures at their instants, and the receiver planner. Every vector is
hand-computed in the comment beside it."""
import struct

from amaranth_ble import follow as F
from amaranth_ble.csa import csa1, csa2


def test_rf_channel_maps():
    assert [F.rf_of(i) for i in (37, 0, 10, 38, 11, 26, 27, 36, 39)] == [0, 1, 11, 12, 13, 28, 29, 38, 39]
    assert all(F.idx_of(F.rf_of(i)) == i for i in range(40))


def connect_ind_pdu(aa=0x50C7A1D3, crc=0x9A3C5E, win_size=2, win_offset=3, interval=24, latency=0, timeout=72,
                    chm=(1 << 37) - 1, hop=7, sca=5, chsel=1):
    p = bytes([1, 2, 3, 4, 5, 6]) + bytes([0x11, 0x22, 0x33, 0x44, 0x55, 0xC6])
    p += struct.pack("<I", aa) + crc.to_bytes(3, "little") + bytes([win_size])
    p += struct.pack("<HHHH", win_offset, interval, latency, timeout) + chm.to_bytes(5, "little") + bytes([(sca << 5) | hop])
    return bytes([0x05 | (chsel << 5) | 0x40, len(p)]) + p


def test_parse_connect_ind():
    ci = F.parse_connect_ind(connect_ind_pdu())
    assert ci.init_a == "06:05:04:03:02:01" and ci.adv_a == "c6:55:44:33:22:11"
    assert (ci.tx_add, ci.rx_add, ci.chsel) == (1, 0, 1)
    assert (ci.aa, ci.crc_init) == (0x50C7A1D3, 0x9A3C5E)
    assert (ci.win_size, ci.win_offset, ci.interval, ci.latency, ci.timeout) == (2, 3, 24, 0, 72)
    assert (ci.interval_us, ci.timeout_us) == (30000, 720000)
    assert len(ci.used) == 37 and (ci.hop, ci.sca) == (7, 5)
    assert F.parse_connect_ind(connect_ind_pdu(chsel=0)).chsel == 0
    assert F.parse_connect_ind(connect_ind_pdu()[:-1]) is None                  # short
    assert F.parse_connect_ind(bytes([0x03, 12]) + bytes(12)) is None           # SCAN_REQ
    aux = bytearray(connect_ind_pdu(chsel=0)); aux[0] = (aux[0] & 0xF0) | 3
    a = F.parse_connect_ind(bytes(aux), aux=True)
    assert a.aux and a.chsel == 1                                                 # AUX_CONNECT_REQ: always CSA #2


def test_follower_timing_window_resync_and_timeout():
    ci = F.parse_connect_ind(connect_ind_pdu())
    f = F.ConnectionFollower(ci, 1000.0, covered=range(29))
    # window start 1000 + 352 + 1250 + 3 * 1250 = 6352, size 2 * 1250 -> [6352, 8852], middle 7602
    assert f.window == (6352.0, 8852.0)
    assert f.anchor(0) == 7602 and f.anchor(3) == 7602 + 90000
    assert f.csa == 2 and f.chan_id == 0x50C7 ^ 0xA1D3
    e = f.event(4)
    assert e.channel == csa2(4, 0xF114, list(range(37))) and e.rf == F.rf_of(e.channel)
    assert e.covered == (e.rf <= 28)
    assert all(x.covered for x in F.ConnectionFollower(ci, 1000.0).events(7602, 7602 + 40 * 30000))
    assert [x.counter for x in f.events(7602, 7602 + 3 * 30000)] == [0, 1, 2]
    # nothing heard: lost after 6 intervals past the window
    assert f.ended(8852 + 6 * 30000 - 1) is None and f.ended(8852 + 6 * 30000 + 1)
    # a packet 602 us before the window middle re-anchors event 0
    f.observe(7000.0, bytes([0x01, 0]), True)
    assert f.anchor(0) == 7000 and f.anchor(10) == 307000 and f.established
    # a response 400 us into event 0 does not move the anchor; a bad CRC only counts
    f.observe(7400.0, bytes([0x05, 0]), True); f.observe(37100.0, b"", False)
    assert f.anchor(0) == 7000 and (f.ok, f.bad) == (2, 1)
    assert f.ended(7400 + 720000 - 1) is None and "supervision" in f.ended(7400 + 720001)


def test_follower_connection_update_and_channel_map():
    ci = F.parse_connect_ind(connect_ind_pdu(chsel=0))
    f = F.ConnectionFollower(ci, 1000.0)
    f.observe(7000.0, bytes([0x01, 0]), True)
    assert f.csa == 1 and f.channel(0) == 7
    # at event 2 (anchor 67000) the central sends LL_CONNECTION_UPDATE_IND: WinSize 1, WinOffset 2, Interval 40
    # (50 ms), Latency 0, Timeout 100 (1 s), Instant 5. Old anchor of event 5 = 7000 + 5 * 30000 = 157000; new
    # window 157000 + 2500 = 159500 .. +1250, middle 160125; event 6 at 210125.
    upd = bytes([0x03, 12, 0x00, 1]) + struct.pack("<HHHHH", 2, 40, 0, 100, 5)
    f.observe(67000.0, upd, True)
    assert f.anchor(4) == 127000 and f.anchor(5) == 160125 and f.anchor(6) == 210125
    assert f.timeout_us == 1000000
    f.observe(160000.0, bytes([0x01, 0]), True)                    # first packet of the new segment re-anchors
    assert f.anchor(6) == 210000
    # LL_CHANNEL_MAP_IND at event 6: only channels 1, 5, 9, 20, 30 from instant 8
    chm = sum(1 << c for c in (1, 5, 9, 20, 30))
    f.observe(210000.0, bytes([0x03, 8, 0x01]) + chm.to_bytes(5, "little") + struct.pack("<H", 8), True)
    assert f.channel(7) == csa1(7, 7, list(range(37))) == (8 * 7) % 37
    assert f.channel(8) == csa1(8, 7, [1, 5, 9, 20, 30])        # 63 % 37 = 26 -> 26 % 5 = 1 -> 5
    assert f.channel(8) == 5
    assert f.anchor(8) == 310000
    f.observe(310000.0, bytes([0x03, 2, 0x02, 0x13]), True)
    assert "TERMINATE" in f.ended(310001)


def test_instant_wraps_16_bits():
    ci = F.parse_connect_ind(connect_ind_pdu(chsel=0))
    f = F.ConnectionFollower(ci, 1000.0)
    f.observe(7000.0, bytes([0x01, 0]), True)
    f.observe(7000.0 + 2 * 30000, bytes([0x03, 8, 0x01]) + (0x1F).to_bytes(5, "little") + struct.pack("<H", 4), True)
    assert f.segs[-1].k0 == 4


def test_plan_receivers_single_and_shared():
    cov = range(29)                                                 # a receiver that ends at RF 28 (2458 MHz)
    data = [rf for rf in cov if rf not in (0, 12)]                  # its data channels: 27 of the 37
    ci = F.parse_connect_ind(connect_ind_pdu())
    f = F.ConnectionFollower(ci, 1000.0, covered=cov)
    p = F.plan_receivers({"a": f}, 7602.0)
    assert sorted(p) == data and len(p) == 27 and set(p.values()) == {"a"}
    assert len(F.plan_receivers({"a": F.ConnectionFollower(ci, 1000.0)}, 7602.0)) == 37
    # a second connection: every channel goes to whichever uses it first
    g = F.ConnectionFollower(F.parse_connect_ind(connect_ind_pdu(aa=0x12345679, hop=11, chsel=0)), 2000.0, covered=cov)
    p2 = F.plan_receivers({"a": f, "b": g}, 7602.0)
    for rf, key in p2.items():
        nxt = {}
        for k, x in (("a", f), ("b", g)):
            ts = [e.anchor_us for e in x.events(7602 - 3000, 7602 + 80 * 30000) if e.rf == rf]
            nxt[k] = min(ts) if ts else float("inf")
        assert nxt[key] == min(nxt.values()), (rf, nxt, key)
    assert set(p2.values()) == {"a", "b"}
