"""The hwsim relay against a fake netlink kernel (hwsim.FakeHwsim) and a stub radio: every kernel frame gets exactly
one TX status, ACK results are true ones, host resends set the Retry bit and report the attempts used, lost results
are swept, beacons follow the radio's TBTT from the kernel's template, the RX filter, the roles, and the netlink
attribute codec. The real-kernel end-to-end run is wifihost.e2e (host/hwsim-e2e.sh)."""
import os, random, struct, zlib

import pytest

from wifihost import hwsim as H
from wifihost import mac as M
from wifihost import relay as R
from wifihost import session as S
from wifihost import txq as Q
from wifihost.radio import RxFrame, TxResult, SoftRadio

BSSID = M.mac_bytes("02:00:00:00:01:00")
STA = M.mac_bytes("02:00:00:00:02:00")


class Clock:
    def __init__(self, t=100.0): self.t = t
    def __call__(self): return self.t


class Port:
    """Radio stub: records wifi_tx calls; the test answers them with results."""
    def __init__(self): self.sent = []
    def wifi_tx(self, mpdu, rate=6, needs_ack=False, tsf=False, timed=None, no_csma=False, tag=0):
        self.sent.append(dict(mpdu=mpdu, rate=rate, needs_ack=needs_ack, tsf=tsf, timed=timed, tag=tag))


def res(tag, status, tsf=0):
    r = TxResult(tag, status, 0); r.tsf = tsf; r.rate = 0; r.host_t = None
    return r


def data_frame(da=STA, sa=BSSID, seq=1, body=b"hello"):
    return bytes([0x08, 0x02, 0, 0]) + da + sa + sa + struct.pack("<H", seq << 4) + body


def rig(**kw):
    hw, port, clk = H.FakeHwsim(), Port(), Clock()
    return hw, port, clk, R.HwsimRelay(hw, port, BSSID, 8, wall=clk, **kw)


def test_netlink_attribute_codec():
    a = H.nla(H.A_FRAME, b"abcde") + H.nla_u32(H.A_FLAGS, 6) + H.nla_u64(H.A_COOKIE, 1 << 40) + H.nla_flag(H.A_NO_VIF)
    assert len(H.nla(1, b"abcde")) == 12                       # 4 + 5 padded to 4
    p = H.parse_attrs(a)
    assert p[H.A_FRAME] == b"abcde" and struct.unpack("<I", p[H.A_FLAGS])[0] == 6 and p[H.A_NO_VIF] == b""
    m = H.FrameMsg({H.A_ADDR_TRANSMITTER: BSSID, H.A_FRAME: b"x" * 30, H.A_FLAGS: struct.pack("<I", 3),
                    H.A_COOKIE: struct.pack("<Q", 99), H.A_FREQ: struct.pack("<I", 2447),
                    H.A_TX_INFO: struct.pack("<bBbBbB", 8, 2, 4, 3, -1, 0)})
    assert m.no_ack and m.cookie == 99 and m.freq == 2447 and m.first_rate_idx() == 8 and m.tries() == 5


def test_board_rate_map():
    assert R.board_rate(4) == (6, None) and R.board_rate(11) == (54, None) and R.board_rate(8) == (24, None)
    assert R.board_rate(0) == ("dsss1", None) and R.board_rate(1) == ("dsss2", None) and R.board_rate(3) == (6, "cck")


def test_unicast_acked_and_broadcast_sent():
    hw, port, clk, r = rig()
    c1 = hw.kernel_tx(BSSID, data_frame(), rates=((9, 2), (4, 3), (-1, 0)))
    c2 = hw.kernel_tx(BSSID, data_frame(da=M.BROADCAST), flags=H.TX_CTL_REQ_TX_STATUS | H.TX_CTL_NO_ACK)
    r.poll_kernel()
    assert [(s["rate"], s["needs_ack"], s["tsf"]) for s in port.sent] == [(36, True, False), (6, False, False)]
    r.on_result(res(port.sent[0]["tag"], "acked")); r.on_result(res(port.sent[1]["tag"], "sent"))
    st = {s["cookie"]: s for s in hw.statuses}
    assert st[c1]["flags"] == H.TX_STAT_ACK and st[c1]["rates"] == [(9, 1)] and st[c1]["transmitter"] == BSSID
    assert st[c2]["flags"] == H.TX_STAT_ACK


def test_no_ack_resends_with_retry_bit_then_reports_failure():
    hw, port, clk, r = rig(max_tries=3)
    c = hw.kernel_tx(BSSID, data_frame(seq=7), rates=((4, 11), (-1, 0)))
    r.poll_kernel()
    for k in range(3):
        assert len(port.sent) == k + 1 and M.parse(port.sent[-1]["mpdu"]).retry == (1 if k else 0)
        assert M.parse(port.sent[-1]["mpdu"]).seq == 7
        r.on_result(res(port.sent[-1]["tag"], "no-ack"))
    assert len(port.sent) == 3 and len(hw.statuses) == 1
    assert hw.statuses[0]["cookie"] == c and hw.statuses[0]["flags"] == 0 and hw.statuses[0]["rates"] == [(4, 3)]
    assert r.counts["host_retries"] == 2


def test_second_attempt_acked_reports_two_tries():
    hw, port, clk, r = rig()
    hw.kernel_tx(BSSID, data_frame())
    r.poll_kernel(); r.on_result(res(port.sent[-1]["tag"], "no-ack")); r.on_result(res(port.sent[-1]["tag"], "acked"))
    assert hw.statuses[0]["flags"] == H.TX_STAT_ACK and hw.statuses[0]["rates"] == [(4, 2)]


def test_status_line_ack_outcomes_and_gateware_counters():
    """The status line ends in `noack why badfcs N other N silence N` (no-ack
    attempts by the TX result's ACK outcome) and `gw acks_ofdm N acks_lost N acks_late N tx_noack N`
    (the PHY's counters, differenced mod 2^16). Radios without the outcome print `noack why -`, before the first status
    record `gw -`. The session tool's line parser still reads the head of the line."""
    hw, port, clk, r = rig(max_tries=4)
    s0, prev = r.line({})
    assert s0.endswith("drops 0 | noack why - | gw -")
    hw.kernel_tx(BSSID, data_frame(seq=3), rates=((4, 11), (-1, 0)))
    r.poll_kernel()
    for ao, st in (("bad-fcs", "no-ack"), ("silence", "no-ack"), ("silence", "no-ack"), ("acked", "acked")):
        x = res(port.sent[-1]["tag"], st); x.ack_outcome = ao
        r.on_result(x)
    r.on_result(res(99, "no-ack"))                             # an image without the outcome: not counted
    r.phy = type("W", (), {"counters": {"acks_ofdm": 65530, "acks_lost": 2, "acks_late": 0, "tx_noack": 3}})()
    s1, prev = r.line(prev)
    assert s1.endswith("| noack why badfcs 1 other 0 silence 2 | gw acks_ofdm 65530 acks_lost 2 acks_late 0 "
                       "tx_noack 3 (since start)"), s1
    assert (r.counts["acks_badfcs"], r.counts["acks_silence"], r.counts.get("acks_other", 0)) == (1, 2, 0)
    r.phy.counters = {"acks_ofdm": 4, "acks_lost": 2, "acks_late": 1, "tx_noack": 10}   # acks_ofdm wrapped
    x = res(7, "no-ack"); x.ack_outcome = "other"; r.on_result(x)
    s2, prev = r.line(prev)
    assert s2.endswith("| noack why badfcs 0 other 1 silence 0 | gw acks_ofdm 10 acks_lost 0 acks_late 1 tx_noack 7"), s2
    assert S.parse_relay_lines("[relay] " + s2 + "\n") == [(0, 0, 0, 0, 0)]   # (kernel frames etc. of that interval)


def test_management_tsf_flag_and_wrong_freq_and_other_radio():
    hw, port, clk, r = rig()
    hw.kernel_tx(BSSID, M.probe_response(BSSID, STA, "test-ap", 8))
    cw = hw.kernel_tx(BSSID, data_frame(), freq=2412)
    hw.kernel_tx(STA, data_frame(da=BSSID, sa=STA))                    # another radio's frame: not ours
    r.poll_kernel()
    assert len(port.sent) == 1 and port.sent[0]["tsf"] and port.sent[0]["needs_ack"]
    assert [s["cookie"] for s in hw.statuses] == [cw] and hw.statuses[0]["flags"] == 0
    assert r.counts["k_wrong_freq"] == 1 and r.counts["k_other_radio"] == 1


def test_lost_results_are_swept_and_every_frame_answered():
    hw, port, clk, r = rig(timeout=0.5)
    cookies = [hw.kernel_tx(BSSID, data_frame(seq=i)) for i in range(5)]
    r.poll_kernel()
    for _ in range(12):                                     # the board never answers: 0.5 s sweeps
        clk.t += 0.6; r.service()
    got = [s["cookie"] for s in hw.statuses]
    assert sorted(got) == cookies and all(s["flags"] == 0 for s in hw.statuses)


def test_random_mix_one_status_per_frame():
    rnd = random.Random(4)
    hw, port, clk, r = rig(max_tries=3)
    cookies = []
    for i in range(200):
        group = rnd.random() < 0.3
        cookies.append(hw.kernel_tx(BSSID, data_frame(da=M.BROADCAST if group else STA, seq=i),
                                    flags=H.TX_CTL_REQ_TX_STATUS | (H.TX_CTL_NO_ACK if group else 0)))
        r.poll_kernel()
        while r.txq.inflight and rnd.random() < 0.7:
            tag, e = next(iter(r.txq.inflight.items()))
            st = "sent" if not e.needs_ack else rnd.choice(["acked", "acked", "no-ack", "cca-fail"])
            if rnd.random() < 0.05: clk.t += 0.6; r.service(); continue       # a lost result now and then
            r.on_result(res(tag, st))
    for _ in range(50):
        for tag, e in list(r.txq.inflight.items()):
            r.on_result(res(tag, "acked" if e.needs_ack else "sent"))
        clk.t += 0.6; r.service()
    got = [s["cookie"] for s in hw.statuses]
    assert sorted(got) == sorted(cookies) and len(got) == len(set(got))


def test_beacon_template_sent_at_board_tbtt():
    hw, port, clk, r = rig(lead_us=4000)
    tmpl = M.beacon(BSSID, "test-ap", 8, seq=3, interval_tu=200)
    c = hw.kernel_tx(BSSID, tmpl, flags=H.TX_CTL_REQ_TX_STATUS | H.TX_CTL_NO_ACK)
    r.poll_kernel()
    assert hw.statuses[0]["cookie"] == c and hw.statuses[0]["flags"] == H.TX_STAT_ACK and not port.sent
    assert r.beacons.interval == 200 * 1024
    r.service({"tsf": 10 * 204800 - 5000, "now": 0, "t": clk.t})           # 5 ms before a TBTT: not yet
    assert not port.sent
    clk.t += 0.002; r.service()                                             # 3 ms before: inside the lead
    assert len(port.sent) == 1
    s = port.sent[0]
    assert s["timed"] == 10 * 204800 and s["tsf"] and not s["needs_ack"]
    assert s["mpdu"][24:] == tmpl[24:] and M.parse(s["mpdu"]).seq != 3   # our own sequence number


def test_beacon_pass_mode_sends_at_once():
    hw, port, clk, r = rig(beacon_mode="pass")
    hw.kernel_tx(BSSID, M.beacon(BSSID, "test-ap", 8), flags=H.TX_CTL_REQ_TX_STATUS | H.TX_CTL_NO_ACK)
    r.poll_kernel()
    assert len(port.sent) == 1 and port.sent[0]["tsf"] and port.sent[0]["timed"] is None and not hw.statuses
    r.on_result(res(port.sent[0]["tag"], "sent"))
    assert hw.statuses[0]["flags"] == H.TX_STAT_ACK


def rec(mpdu, mod="ofdm", ok=True, rate=24, snr=25.0):
    f = RxFrame(None, mod=mod); f.fcs_ok = ok; f.psdu = mpdu + struct.pack("<I", zlib.crc32(mpdu))
    f.rate = rate if mod == "ofdm" else "1M"; f.snr_db = snr if mod == "ofdm" else None
    return f


def test_rx_filter_and_injection():
    hw, port, clk, r = rig()
    to_us = data_frame(da=BSSID, sa=STA)
    r.on_frame(rec(to_us))
    r.on_frame(rec(M.probe_request(STA, b""), mod="dsss"))
    r.on_frame(rec(data_frame(da=M.mac_bytes("02:11:22:33:44:55"), sa=STA)))      # someone else's
    r.on_frame(rec(bytes([0xD4, 0, 0, 0]) + BSSID))                               # an ACK: gateware business
    r.on_frame(rec(to_us, ok=False))
    r.on_frame(rec(M.beacon(M.mac_bytes("02:99:00:00:00:01"), "nbr", 6)))         # a neighbour's beacon
    r.on_frame(rec(data_frame(da=M.BROADCAST, sa=BSSID)))                         # our own echo
    inj = hw.injected
    assert [x["frame"] for x in inj] == [to_us, M.probe_request(STA, b"")]
    assert inj[0]["receiver"] == BSSID and inj[0]["rate_idx"] == 8 and inj[0]["freq"] == 2447 and inj[0]["signal"] == -70
    assert inj[1]["rate_idx"] == 0 and inj[1]["signal"] == -60
    c = r.counts
    assert c["rx_not_us"] == 1 and c["rx_ctrl_dropped"] == 1 and c["rx_bad_fcs"] == 1 and c["rx_beacon_other"] == 1
    assert c["rx_own"] == 1


def test_airtime_model():
    # 1500-octet MPDU at 6 Mbit/s: (16 + 8*1504 + 6) / 24 -> 503 symbols -> 20 + 2012 + 6 us, + DIFS + backoff + SIFS + ACK
    assert Q.airtime_us(1500, 6, False, access=False) == 20 + 4 * 503 + 6
    assert Q.airtime_us(1500, 6, True) == 2038 + 28 + 67.5 + 16 + 50
    assert Q.airtime_us(1500, 54, True) < Q.airtime_us(1500, 24, True) < Q.airtime_us(1500, 6, True)
    assert Q.airtime_us(100, "dsss1", False, access=False) == 192 + 8 * 104
    assert Q.rate_of_code(7) == 54 and Q.rate_of_code(0) == 6 and Q.rate_of_code(8) == "dsss1"


def test_airtime_queue_cap_drops_newest_and_answers_it():
    hw, port, clk, r = rig(queue_airtime_ms=5.0)
    cookies = [hw.kernel_tx(BSSID, data_frame(seq=k, body=b"x" * 1400), rates=((4, 4), (-1, 0))) for k in range(10)]
    r.poll_kernel()
    # 6 Mbit/s, ~2.2 ms per 1424-octet attempt with access and ACK: two (in flight) fit 5 ms, the other eight are
    # answered "not acked" at once
    us, n = r.queued_airtime(STA)
    assert n == 2 and us <= 5000 and us + Q_one(1424) > 5000
    assert r.counts["q_airtime_drop"] == 8 and len(port.sent) == 2
    dropped = {s["cookie"] for s in hw.statuses}
    assert dropped == set(cookies[2:]) and all(s["flags"] == 0 for s in hw.statuses)
    # management frames are never capped; another receiver has its own budget
    hw.kernel_tx(BSSID, bytes([0x50, 0, 0, 0]) + STA + BSSID + BSSID + b"\x00\x00" + b"p" * 1400)
    other = M.mac_bytes("02:00:00:00:02:77")
    hw.kernel_tx(BSSID, data_frame(da=other, body=b"y" * 1400), rates=((4, 4), (-1, 0)))
    r.poll_kernel()
    assert r.counts["q_airtime_drop"] == 8 and r.queued_airtime(other)[1] == 1
    st = r.stats()
    assert st["queue_policy"] == {"airtime_ms": 5.0, "min_frames": 2}


def Q_one(n):
    return Q.airtime_us(n, 6, True)


def test_max_queue_override_keeps_frame_cap():
    hw, port, clk, r = rig(max_queue=4)
    for k in range(10): hw.kernel_tx(BSSID, data_frame(seq=k, body=b"x" * 1400), rates=((4, 4), (-1, 0)))
    r.poll_kernel()
    assert r.counts.get("q_airtime_drop", 0) == 0 and r.txq.counts["overflow"] == 4 and len(r.txq.q) == 4
    assert r.stats()["queue_policy"] == {"max_frames": 4}


ME = M.mac_bytes("02:00:00:00:01:01")
APB = M.mac_bytes("02:00:00:00:03:00")


def test_rate_flags_mcs_and_dsss_policy():
    flags = struct.pack("<bH", 7, 1 << 3) + struct.pack("<bH", 4, 1 << 0) + struct.pack("<bH", -1, 0)
    m = H.FrameMsg({H.A_TX_INFO_FLAGS: flags, H.A_TX_INFO: struct.pack("<bBbB", 7, 2, 4, 1)})
    assert m.mcs_idx() == {7}                                  # bit 3 = MCS; bit 0 (RTS/CTS) is not
    assert R.board_rate(7, mcs=True) == (54, "mcs") and R.board_rate(3, mcs=True) == (24, "mcs")
    assert R.board_rate(0, dsss="ofdm") == (6, "dsss_as_ofdm") and R.board_rate(1) == ("dsss2", None)


def test_sta_role_beacons_to_kernel_and_tx_as_station():
    hw, port, clk = H.FakeHwsim(), Port(), Clock()
    r = R.HwsimRelay(hw, port, ME, 8, wall=clk, role="sta")
    assert not r.ps_hold and r.beacon_mode == "none" and r.dsss_tx == "ofdm"
    bcn = M.beacon(APB, "upstream-net", 6)
    r.on_frame(rec(bcn))                                       # the target BSS's beacon: the kernel needs it
    r.on_frame(rec(M.beacon(M.mac_bytes("02:99:00:00:00:01"), "nbr", 6)))   # other BSSs too (scan results)
    r.on_frame(rec(data_frame(da=ME, sa=APB)))                 # unicast to the station
    r.on_frame(rec(data_frame(da=M.mac_bytes("02:11:22:33:44:55"), sa=APB)))  # someone else's
    assert [x["frame"] for x in hw.injected][:3] == [bcn, M.beacon(M.mac_bytes("02:99:00:00:00:01"), "nbr", 6),
                                                       data_frame(da=ME, sa=APB)]
    assert r.counts["rx_beacon_to_kernel"] == 2 and r.counts["rx_not_us"] == 1
    # a probe request the kernel asks at 1 Mbit/s goes at 6 Mbit/s OFDM; auth to the AP needs an ACK
    c1 = hw.kernel_tx(ME, M.probe_request(ME, b"upstream-net"), flags=H.TX_CTL_REQ_TX_STATUS | H.TX_CTL_NO_ACK,
                      rates=((0, 1), (-1, 0)))
    auth = bytes([0xB0, 0, 0, 0]) + APB + ME + APB + struct.pack("<H", 1 << 4) + bytes(6)
    c2 = hw.kernel_tx(ME, auth, rates=((4, 4), (-1, 0)))
    r.poll_kernel()
    assert [(s["rate"], s["needs_ack"], s["tsf"]) for s in port.sent] == [(6, False, False), (6, True, False)]
    r.on_result(res(port.sent[0]["tag"], "sent")); r.on_result(res(port.sent[1]["tag"], "acked"))
    st = {s["cookie"]: s for s in hw.statuses}
    assert st[c1]["flags"] == H.TX_STAT_ACK and st[c1]["rates"] == [(0, 1)] and st[c2]["flags"] == H.TX_STAT_ACK
    # no power-save hold in the station role (the AP's PM bit is always 0 anyway; a PM=1 frame changes nothing)
    pm = bytearray(data_frame(da=ME, sa=APB)); pm[1] |= 0x10
    r.on_frame(rec(bytes(pm)))
    hw.kernel_tx(ME, data_frame(da=APB, sa=ME), rates=((11, 2), (-1, 0)))
    r.poll_kernel()
    assert port.sent[-1]["rate"] == 54 and r.counts.get("ps_filtered", 0) == 0
    s, _ = r.line({})
    assert "beacons in 2" in s and s.startswith("kernel 3 status ack 2")


def test_sta_role_beacon_bssid_filter():
    hw, port, clk = H.FakeHwsim(), Port(), Clock()
    r = R.HwsimRelay(hw, port, ME, 8, wall=clk, role="sta", beacon_bssids=["02:00:00:00:03:00"])
    r.on_frame(rec(M.beacon(APB, "upstream-net", 6)))
    r.on_frame(rec(M.beacon(M.mac_bytes("02:99:00:00:00:01"), "nbr", 6)))
    assert len(hw.injected) == 1 and r.counts["rx_beacon_other"] == 1


def test_wifi_sta_config(tmp_path):
    from wifihost import station as S
    p = tmp_path / "c.conf"
    p.write_text("# upstream\nssid=upstream-net\npsk=a-passphrase\n")
    d = S.read_conf(str(p))
    assert d == {"ssid": "upstream-net", "psk": "a-passphrase", "bssid": None}
    c = S.wpas_conf(d["ssid"], d["psk"], 8)
    for line in ("freq_list=2447", "scan_freq=2447", "disable_ht=1", "disable_vht=1", "key_mgmt=WPA-PSK",
                 'psk="a-passphrase"', "ieee80211w=0", 'bgscan=""'):
        assert line in c
    assert "disable_he" not in c                                # wpa_supplicant 2.11 rejects it
    assert "key_mgmt=NONE" in S.wpas_conf("open-net", None, 6) and "freq_list=2437" in S.wpas_conf("x", None, 6)
    for bad in ("ssid=\n", "ssid=a\npsk=short\n", 'ssid=a"b\n', "ssid=a\nbssid=zz\n", "nokey\n"):
        p.write_text(bad)
        with pytest.raises(ValueError): S.read_conf(str(p))
    out = tmp_path / "w.conf"; p.write_text("ssid=x\n")
    assert S.main(["wpas-conf", "--conf", str(p), "--out", str(out)]) == 0
    assert oct(os.stat(out).st_mode & 0o777) == "0o600" and "key_mgmt=NONE" in out.read_text()


# ---------------------------------------------------------------------- repeater role
REP_STA = M.mac_bytes("02:00:00:00:01:01")
UPB = M.mac_bytes("02:00:00:00:03:00")


def test_repeater_role_routes_both_interfaces():
    """One radio (hwsim key = the BSSID), two interfaces: frames to either of our addresses and group frames go to the
    kernel; frames from either are our own echoes; other BSSs' beacons go to the kernel (the station interface needs
    them); the side of a kernel frame is its TA: the station side's DSSS 1 Mbit/s goes as 6 Mbit/s OFDM, the AP side's
    as asked; our AP's beacon becomes the TBTT template; side airtime and counters are kept apart."""
    hw, port, clk = H.FakeHwsim(), Port(), Clock()
    r = R.HwsimRelay(hw, port, BSSID, 8, wall=clk, role="repeater", sta_addr="02:00:00:00:01:01")
    assert r.ps_hold and r.beacon_mode == "template" and r.own == {BSSID, REP_STA}
    with pytest.raises(ValueError):
        R.HwsimRelay(hw, port, BSSID, 8, wall=clk, role="repeater")
    up_bcn = M.beacon(UPB, "upstream-net", 8)
    frames = [up_bcn,                                              # the upstream's beacon: to the kernel
              data_frame(da=REP_STA, sa=UPB),                      # upstream -> our station
              data_frame(da=BSSID, sa=STA),                        # client -> our AP
              data_frame(da=M.BROADCAST, sa=UPB),                  # upstream group frame
              data_frame(da=M.mac_bytes("02:11:22:33:44:55"), sa=UPB),   # someone else's
              data_frame(da=UPB, sa=REP_STA),                      # our station's own echo
              data_frame(da=STA, sa=BSSID)]                        # our AP's own echo
    for f in frames: r.on_frame(rec(f))
    assert [x["frame"] for x in hw.injected] == frames[:4] and all(x["receiver"] == BSSID for x in hw.injected)
    c = r.counts
    assert (c["rx_beacon_to_kernel"], c["rx_to_sta"], c["rx_to_ap"], c["rx_group"], c["rx_not_us"], c["rx_own"]) == \
        (1, 1, 1, 2, 1, 2)
    # kernel side: everything arrives with the radio's address as transmitter; the TA decides the side
    tmpl = M.beacon(BSSID, "test-ap", 8)
    cb = hw.kernel_tx(BSSID, tmpl, flags=H.TX_CTL_REQ_TX_STATUS | H.TX_CTL_NO_ACK)
    c1 = hw.kernel_tx(BSSID, M.probe_request(REP_STA, b"upstream-net"), flags=H.TX_CTL_REQ_TX_STATUS | H.TX_CTL_NO_ACK,
                      rates=((0, 1), (-1, 0)))
    c2 = hw.kernel_tx(BSSID, data_frame(da=STA, sa=BSSID), rates=((0, 2), (-1, 0)))          # AP side, DSSS asked
    c3 = hw.kernel_tx(BSSID, data_frame(da=UPB, sa=REP_STA), rates=((11, 2), (-1, 0)))       # station side, 54
    r.poll_kernel()
    assert r.template == tmpl and hw.statuses[0]["cookie"] == cb
    assert (c["tx_side_sta"], c["tx_side_ap"]) == (2, 1)
    for i, st in enumerate(("sent", "acked", "acked")):          # two in flight at a time (the board's two buffers)
        r.on_result(res(port.sent[i]["tag"], st)); r.service()
    assert [(s["rate"], s["needs_ack"]) for s in port.sent] == [(6, False), ("dsss1", True), (54, True)]
    st = {s["cookie"]: s["flags"] for s in hw.statuses}
    assert all(st[k] == H.TX_STAT_ACK for k in (cb, c1, c2, c3))
    assert r.side_air["sta"] > 0 and r.side_air["ap"] > 0 and set(r.stats()["side_airtime_ms"]) == {"ap", "sta"}
    s, _ = r.line({})
    assert "sta tx 2 rx 1" in s and "ap tx 1 rx 1" in s and "in 1" in s
    # power-save hold still serves the AP side: a dozing client gets its unicast data filtered, the upstream does not
    pm = bytearray(data_frame(da=BSSID, sa=STA)); pm[1] |= 0x10
    r.on_frame(rec(bytes(pm)))
    n = len(port.sent)
    hw.kernel_tx(BSSID, data_frame(da=STA, sa=BSSID, seq=9))
    hw.kernel_tx(BSSID, data_frame(da=UPB, sa=REP_STA, seq=9))
    r.poll_kernel()
    assert r.counts["ps_filtered"] == 1 and len(port.sent) == n + 1 and port.sent[-1]["mpdu"][4:10] == UPB




# ---- SoftRadio: the radio the end-to-end test runs on ---------------------------------------------------------------

def soft(**kw):
    clk = Clock()
    got = []
    rad = SoftRadio(wall=clk, **kw); rad.on_result = got.append
    return clk, rad, got


def test_softradio_two_buffers_order_and_refusal():
    clk, rad, got = soft(air=lambda p, rate: True, result_us=1000)
    for tag in (1, 2, 3):
        rad.wifi_tx(data_frame(seq=tag), rate=24, needs_ack=True, tag=tag)
    assert rad.counts["accepted"] == 2 and rad.counts["refused"] == 1
    for _ in range(400):
        clk.t += 50e-6; rad.pump()
    assert sorted((r.tag, r.status) for r in got) == [(1, "acked"), (2, "acked"), (3, "refused")]
    t = {r.tag: r.tsf for r in got}
    assert Q._s32(t[2] - t[1]) >= Q.airtime_us(len(data_frame()), 24, True, access=False) - 60     # one at a time


def test_softradio_ack_result_follows_the_air_and_timed_frames_wait():
    heard = []
    clk, rad, got = soft(air=lambda p, rate: heard.append(p) or False, result_us=500, airtime=False)
    rad.wifi_tx(data_frame(), needs_ack=True, tag=7)
    clk.t += 1e-3; rad.pump(); clk.t += 1e-3; rad.pump()
    assert [(r.tag, r.status, r.ack_outcome) for r in got] == [(7, "no-ack", "silence")]
    bcn = M.beacon(BSSID, "test-ap", 6)
    when = rad.tsf() + 5000
    rad.wifi_tx(bcn, tsf=True, timed=when & 0xFFFFFFFF, tag=8)
    clk.t += 2e-3; rad.pump()
    assert len(heard) == 1                                       # not before its time
    clk.t += 4e-3; rad.pump()
    assert len(heard) == 2
    stamp = struct.unpack("<Q", heard[1][24:32])[0]
    assert when <= stamp <= when + 2000                          # the TSF written at transmit time
    clk.t += 1e-3; rad.pump()
    assert got[-1].tag == 8 and got[-1].status == "sent" and got[-1].tsf == stamp & 0xFFFFFFFF


def test_softradio_delivers_received_frames_with_an_fcs():
    clk, rad, got = soft()
    fr = []
    rad.on_frame = fr.append
    rad.deliver(data_frame(da=BSSID, sa=STA), rate=12)
    assert fr[0].fcs_ok and fr[0].psdu[:-4] == data_frame(da=BSSID, sa=STA) and fr[0].rate == 12 and fr[0].mod == "ofdm"
    clk.t += 0.1; rad.pump()
    assert rad.snapshot["tsf"] == rad.tsf() and rad.snapshot["t"] == clk.t
