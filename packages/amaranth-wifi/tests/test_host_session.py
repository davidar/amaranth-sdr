"""session.py on a synthetic session: join timeline with DHCP, the station's PM bit and doze periods, a frame
re-handed with the same 802.11 sequence across a doze, a go-back-N TCP sender answering a duplicate ACK with its whole
window, an uplink retry of a frame we had received, and the relay lines aligned by kernel-frame counts. Also the
relay's power-save hold, rate-chain resends and status line."""
import io, json, struct

from wifihost import hwsim as H
from wifihost import mac as M
from wifihost import session as S
from wifihost import relay as R
from test_host_relay import Port, Clock, res, rec, data_frame

AP = M.mac_bytes(S.AP_DEFAULT)
STA = M.mac_bytes("02:00:00:00:02:01")
SRV, CLI = bytes([10, 0, 0, 1]), bytes([192, 168, 80, 37])


def hdr(fc0, a1, a2, a3, seq, to_ds=False, from_ds=False, retry=False, pm=False):
    fc1 = to_ds | from_ds << 1 | retry << 3 | pm << 4
    return bytes([fc0, fc1, 0, 0]) + a1 + a2 + a3 + struct.pack("<H", seq << 4)


def ipv4(src, dst, proto, l4):
    h = struct.pack(">BBHHHBBH4s4s", 0x45, 0, 20 + len(l4), 0, 0, 64, proto, 0, src, dst)
    return S.SNAP_IPV4 + h + l4


def tcp(sp, dp, seq, ack, payload=b"", flags=0x10):
    return struct.pack(">HHIIBBHHH", sp, dp, seq, ack, 5 << 4, flags, 65535, 0, 0) + payload


def dl_tcp(wseq, seq, n=1460):
    return hdr(0x08, STA, AP, AP, wseq, from_ds=True) + ipv4(SRV, CLI, 6, tcp(443, 5000, seq, 77, b"x" * n))


def ul_ack(wseq, ack, retry=False):
    return hdr(0x08, AP, STA, AP, wseq, to_ds=True, retry=retry) + ipv4(CLI, SRV, 6, tcp(5000, 443, 77, ack))


def null(wseq, pm, retry=False):
    return hdr(0x48, AP, STA, AP, wseq, to_ds=True, pm=pm, retry=retry)


def dhcp(src_sta, mtype):
    bootp = bytearray(240); bootp[236:240] = b"\x63\x82\x53\x63"
    opts = bytes([53, 1, mtype, 255])
    sp, dp = (68, 67) if src_sta else (67, 68)
    udp = struct.pack(">HHHH", sp, dp, 8 + len(bootp) + len(opts), 0) + bytes(bootp) + opts
    if src_sta:
        return hdr(0x08, AP, STA, M.BROADCAST, 900, to_ds=True) + ipv4(bytes(4), b"\xff" * 4, 17, udp)
    return hdr(0x08, STA, AP, AP, 901, from_ds=True) + ipv4(bytes([192, 168, 80, 1]), CLI, 17, udp)


def session():
    t = 1000.0
    R_ = []
    add = lambda dt, f: R_.append((t + dt, f))
    add(0.000, M.beacon(AP, "test-ap", 8))
    add(0.100, hdr(0xB0, AP, STA, AP, 1) + b"\x00\x00\x01\x00\x00\x00")          # auth from the station
    add(0.101, hdr(0xB0, STA, AP, AP, 2) + b"\x00\x00\x02\x00\x00\x00")          # auth from us
    add(0.102, hdr(0x00, AP, STA, AP, 3) + b"\x00" * 4)                          # assoc request
    add(0.103, hdr(0x10, STA, AP, AP, 4) + b"\x01\x00\x00\x00\x01\xc0")          # assoc response
    add(0.500, dhcp(True, 1)); add(0.502, dhcp(False, 2))
    # TCP: three segments, the station's duplicate ACK, then the sender resends all three within 1 ms
    add(1.000, dl_tcp(10, 1000)); add(1.0005, dl_tcp(11, 2460)); add(1.001, dl_tcp(12, 3920))
    add(1.010, ul_ack(60, 1000)); add(1.020, ul_ack(61, 1000))                   # second = duplicate ACK
    add(1.0204, dl_tcp(13, 1000)); add(1.0206, dl_tcp(14, 2460)); add(1.0208, dl_tcp(15, 3920))
    # the station dozes; a segment handed just before is re-handed (same 802.11 sequence) after it wakes
    add(1.100, dl_tcp(16, 5380))
    add(1.101, null(62, True))
    add(1.170, null(63, False))
    add(1.171, dl_tcp(16, 5380))
    # uplink: a frame we received, then its retry (our SIFS ACK not taken)
    add(1.300, ul_ack(64, 6840)); add(1.3005, ul_ack(64, 6840, retry=True))
    for k in range(10):                                                          # beacons into the second bin
        add(10.5 + k * 0.1, M.beacon(AP, "test-ap", 8))
    return R_


def test_session_analysis_on_a_synthetic_run():
    recs = S.load(session(), S.AP_DEFAULT)
    relay = [(12, 10, 2, 3, 6), (10, 10, 0, 0, 0)]
    a = S.analyse(recs, relay=relay)
    assert a["sta"] == M.mac_str(STA)
    tl = [e for _, e in a["timeline"]]
    assert tl[:4] == ["sta->ap auth", "ap->sta auth", "sta->ap assoc-req", "ap->sta assoc-resp"]
    assert "sta->ap dhcp discover" in tl and "ap->sta dhcp offer" in tl
    ps = a["power_save"]
    assert ps["null_frames"] == 2 and ps["null_pm1"] == 1 and ps["doze_periods"] == 1
    assert abs(ps["doze_ms"]["p50"] - 69.0) < 0.5
    assert ps["dl_in_ps_at_delay_ms"][0] == 0 and ps["dl_in_ps_at_delay_ms"][26] == 1     # 1.100 + 26 ms dozes
    assert a["rehand"] == {"frames": 1, "with_doze_between": 1, "gap_ms_p50": 71.0}
    t = a["tcp"]
    assert (t["new"], t["dup"], t["rehand"]) == (4, 3, 1)
    assert t["unique_bytes"] == 4 * 1460 and t["handed_bytes"] == 8 * 1460 and t["amplification"] == 2.0
    assert t["dup_acks_from_sta"] == 1 and t["dups_within_2ms_of_dup_ack"] == 3
    u = a["uplink"]
    assert u.get("dup_retry_idle", 0) == 1 and u.get("dup_retry_busy", 0) == 0     # 129 ms after the last downlink
    assert a["bin_offset_s"] == 0.0 and a["bins"][0]["kernel"] == 12 and a["bins"][0]["relay_noack"] == 2
    assert a["bins"][1]["kernel"] == 10 and a["bins"][0]["dl_max_per_50ms"] == 6
    txt = S.report(a, {"counts": {"status_noack": 2, "res_overflow": 1}})
    assert "TCP-level duplicates 3" in txt and "queue overflow 1" in txt


def test_session_cli_reads_pcap_and_relay_log(tmp_path):
    pc = tmp_path / "r.pcap"
    p = M.Pcap(str(pc))
    for t, f in session(): p.write(f, t)
    p.close()
    log = tmp_path / "relay.log"
    log.write_text("relay running\nkernel 12 status ack 11 noack 2 retries 3 | to kernel 6 (heard ofdm 9 dsss 0) | x\n"
                   '{\n "counts": {"status_noack": 2, "res_overflow": 1}\n}\n')
    out = tmp_path / "a.json"
    a = S.main([str(pc), "--relay-log", str(log), "--json", str(out)])
    assert a["tcp"]["dup"] == 3 and json.load(open(out))["rehand"]["frames"] == 1
    assert S.relay_json(log.read_text())["counts"]["res_overflow"] == 1


# ---------------------------------------------------------------- the relay's fixes from the same run

BSSID = M.mac_bytes("02:00:00:00:01:00")
PH = M.mac_bytes("02:00:00:00:02:00")


def rig(**kw):
    hw, port, clk = H.FakeHwsim(), Port(), Clock()
    return hw, port, clk, R.HwsimRelay(hw, port, BSSID, 8, wall=clk, **kw)


def sta_frame(pm, seq=5):
    return bytes([0x48, 0x01 | (pm << 4), 0, 0]) + BSSID + PH + BSSID + struct.pack("<H", seq << 4)


def test_ps_hold_answers_at_once_then_sends_after_wake():
    hw, port, clk, r = rig()
    r.on_frame(rec(sta_frame(1)))                                   # PM=1 null
    hw.kernel_tx(BSSID, data_frame(da=PH, seq=9)); r.poll_kernel()
    assert port.sent == [] and len(hw.statuses) == 1 and hw.statuses[0]["flags"] == 0
    assert r.counts["ps_filtered"] == 1
    r.on_frame(rec(sta_frame(0, seq=6)))                            # awake: the kernel re-sends, it goes on air
    hw.kernel_tx(BSSID, data_frame(da=PH, seq=9)); r.poll_kernel()
    assert len(port.sent) == 1
    r.on_result(res(port.sent[0]["tag"], "acked"))
    assert hw.statuses[-1]["flags"] == H.TX_STAT_ACK
    # management frames and broadcasts are never held
    r.on_frame(rec(sta_frame(1, seq=7)))
    hw.kernel_tx(BSSID, M.mgmt_header(M.ST_DISASSOC, PH, BSSID, BSSID) + b"\x08\x00"); r.poll_kernel()
    hw.kernel_tx(BSSID, data_frame(da=M.BROADCAST)); r.poll_kernel()
    assert len(port.sent) == 3


def test_ps_flushes_queue_and_stops_resends_and_pspoll_releases_one():
    hw, port, clk, r = rig()
    for s in range(4): hw.kernel_tx(BSSID, data_frame(da=PH, seq=s))
    r.poll_kernel()
    assert len(port.sent) == 2 and len(r.txq.q) == 2                # two in flight, two queued
    r.on_frame(rec(sta_frame(1)))
    assert len(r.txq.q) == 0 and r.counts["ps_flushed"] == 2 and len(hw.statuses) == 2
    r.on_result(res(port.sent[0]["tag"], "no-ack"))                 # in flight, failed: no resend while it dozes
    assert len(port.sent) == 2 and r.counts["ps_noretry"] == 1 and hw.statuses[-1]["rates"] == [(4, 1)]
    ps_poll = bytes([0xA4, 0x10, 0x01, 0xC0]) + BSSID + PH
    r.on_frame(rec(ps_poll))
    hw.kernel_tx(BSSID, data_frame(da=PH, seq=20)); hw.kernel_tx(BSSID, data_frame(da=PH, seq=21)); r.poll_kernel()
    assert r.counts["ps_poll_released"] == 1 and r.counts["ps_filtered"] == 1 and len(port.sent) == 3
    hw2, port2, clk2, r2 = rig(ps_hold=False)                       # frames for dozing stations go on air anyway
    r2.on_frame(rec(sta_frame(1))); hw2.kernel_tx(BSSID, data_frame(da=PH)); r2.poll_kernel()
    assert len(port2.sent) == 1


def test_rate_chain_resends_step_down_and_status_reports_each_rate():
    hw, port, clk, r = rig(max_tries=4)
    hw.kernel_tx(BSSID, data_frame(da=PH), rates=((11, 2), (9, 2), (4, 3), (-1, 0)))
    r.poll_kernel()
    for _ in range(3):
        r.on_result(res(port.sent[-1]["tag"], "no-ack"))
    assert [x["rate"] for x in port.sent] == [54, 36, 6, 6]
    r.on_result(res(port.sent[-1]["tag"], "acked"))
    assert hw.statuses[0]["flags"] == H.TX_STAT_ACK and hw.statuses[0]["rates"] == [(11, 1), (9, 1), (4, 2)]
    st = r.stats()["attempts_by_rate"]
    assert st["54"] == {"no-ack": 1} and st["6"] == {"no-ack": 1, "acked": 1}
    hw2, port2, clk2, r2 = rig(rate_policy="first")
    hw2.kernel_tx(BSSID, data_frame(da=PH), rates=((11, 2), (4, 3), (-1, 0))); r2.poll_kernel()
    r2.on_result(res(port2.sent[-1]["tag"], "no-ack"))
    assert [x["rate"] for x in port2.sent] == [54, 54]


def test_attempt_log_and_status_line_counts_late_beacons():
    buf = io.StringIO()
    hw, port, clk, r = rig(attempt_log=buf)
    hw.kernel_tx(BSSID, data_frame(da=PH)); r.poll_kernel(); r.on_result(res(port.sent[0]["tag"], "acked"))
    row = json.loads(buf.getvalue().splitlines()[0])
    assert row["status"] == "acked" and row["rate"] == 6 and row["attempt"] == 1 and row["sta_ps"] is False
    r.beacons.counts["late_1ms"] = 3; r.beacons.counts["sent"] = 9
    assert "beacons sent 9 late 3" in r.line({})[0]


def test_sequence_wrap_is_not_a_rehand_and_acceptance_line():
    # at thousands of frames per second the 12-bit 802.11 sequence wraps within 2 s: a different segment under the
    # same sequence number is a new (or TCP-duplicate) segment, not a mac80211 re-hand
    R_ = [(1000.0, M.beacon(AP, "test-ap", 8)), (1000.1, dl_tcp(10, 1000)), (1000.2, dl_tcp(10, 2460)),
          (1000.3, dl_tcp(11, 1000))]
    a = S.analyse(S.load(R_, S.AP_DEFAULT))
    assert a["rehand"]["frames"] == 0
    t = a["tcp"]
    assert (t["new"], t["dup"], t["rehand"]) == (2, 1, 0)
    txt = S.report(a, {"counts": {"res_overflow": 0, "q_airtime_drop": 4}})
    assert "airtime-cap drops 4" in txt and "TCP resends 33.3% of downlink TCP segments" in txt and "overflows 0" in txt
