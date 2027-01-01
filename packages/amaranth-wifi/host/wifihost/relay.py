"""The relay between Linux mac80211_hwsim and a Wi-Fi PHY with its real-time MAC in gateware (amaranth_wifi.ap):
hostapd or wpa_supplicant runs on the hwsim radio's interface as on any Wi-Fi card, and the relay is that radio's
medium. The PHY answers within SIFS (ACKs), does CSMA and stamps beacons; everything slower is mac80211's.

  kernel -> radio   every HWSIM_CMD_FRAME of our radio becomes one radio.wifi_tx (rate = the first rate of the kernel's
                    chain: OFDM as asked, DSSS 1/2 as asked, CCK 5.5/11 -> 6 Mbit/s OFDM; needs ACK = not NO_ACK and
                    addr1 unicast; TSF insertion for beacons and probe responses). The PHY makes one attempt;
                    a unicast frame without its ACK is resent by the relay (Retry bit set) up to the kernel's try
                    count (capped by max_tries), and the TX status reports the attempts used.
  radio -> kernel   the TX status (HWSIM_CMD_TX_INFO_FRAME) of EVERY frame, from its TX result: STAT_ACK when
                    acked (or sent, for frames that want no ACK); anything else (no-ack, cca-fail, late, cancelled,
                    underrun, refused, no result within `timeout`, queue overflow) = not acked. The kernel's pending
                    queue has no timeout, so nothing may go unanswered.
                    Received frames with a good FCS whose addr1 is our radio or a group address go to the kernel
                    (HWSIM_CMD_FRAME, FCS stripped, RX_RATE index, SIGNAL estimate, FREQ); ACK / CTS / RTS /
                    Block Ack (Req) frames do not (the PHY does the real-time part).
  beacons           "template" (default): hwsim's own beacons (its hrtimer on host time) are answered at once and
                    kept as the template; the relay sends the latest template at each TBTT of the RADIO's TSF
                    (timed + TSF insertion, txq.BeaconScheduler), so beacon timing is the PHY's, not the host's.
                    "pass": each hwsim beacon is sent as it comes (TSF inserted; timing = the host's).
  power save        (ps_hold, default on) the relay follows each station's PM bit from the frames it injects. A
                    unicast data frame for a station that has signalled doze is answered "not acked" at once instead
                    of being put on air: mac80211 also knows the station dozes and treats a failed frame as filtered
                    (status.c, ieee80211_handle_filtered_frame), buffers it and sends it again after the wake-up.
                    Queued data for a station that starts to doze is answered the same way, and a failed attempt is
                    not resent while the station dozes. One frame per PS-Poll heard in the last 100 ms is exempt.
  rate chain        (rate_policy "chain", default) attempt k uses entry min(k, n-1) of the kernel's rate chain
                    (minstrel: max throughput, second best, max probability, lowest), and the TX status reports the
                    attempts per rate; "first" sends every attempt at the first rate.
  queue             (queue_airtime_ms, default 15) per receiver, at most that much medium time (txq.airtime_us:
                    PPDU + DIFS + mean backoff + SIFS/ACK at the attempt's rate) queued or in flight; a frame over it
                    is answered "not acked" at once (tail drop, `q_airtime_drop`), at least queue_min_frames always
                    taken, management frames and resends exempt. max_queue=N is a plain frame cap instead.
  accounting        attempts per rate and result ("att_<rate>_<status>" counters, stats()["attempts_by_rate"]);
                    attempt_log (a file) gets one JSON line per attempt.
  rates             HT MCS entries of the chain (HWSIM_ATTR_TX_INFO_FLAGS) go as the legacy OFDM rate of the same
                    modulation (the PHY transmits legacy only; with ieee80211n=0 / disable_ht=1 the kernel asks none).

Roles: "ap" (hostapd on the radio); "sta" (a managed interface for wpa_supplicant: beacons of every BSS go to the
kernel, `beacon_bssids` narrows that; no beacon template, no power-save hold; DSSS 1/2 Mbit/s asked by the kernel goes
as 6 Mbit/s OFDM by default); "repeater" (ONE radio with an AP interface and a managed interface, `sta_addr`: the PHY
must ACK both addresses; the side of a kernel frame is its TA).

The radio (radio.py) is anything with wifi_tx(...) that calls back on_frame / on_result and offers a TSF snapshot.
The relay owns no thread: the caller's loop runs poll_kernel(), the radio's pump, and service(snapshot).

hwsim must be loaded with radios=0 (modprobe mac80211_hwsim radios=0 support_p2p_device=0); creating the radio
needs CAP_NET_ADMIN in the user namespace that owns the network namespace (a rootless container is enough).

Tests: tests/test_host_relay.py (no kernel); end to end with real hostapd / wpa_supplicant: e2e.py.
"""
import collections, json, subprocess, time

from . import hwsim as H
from . import mac as M
from . import txq as Q

MCS_MBPS = {0: 6, 1: 12, 2: 18, 3: 24, 4: 36, 5: 48, 6: 54, 7: 54}   # HT MCS (per stream) -> legacy OFDM, same modulation
CTL_AP = 0x3F
CTL_RX_ONLY = 0x04
DSSS_IDX = {"1M": 0, "2M": 1, "5.5M": 2, "11M": 3}
DROP_CTRL = {M.ST_ACK, M.ST_CTS, M.ST_RTS, 8, 9}       # ACK, CTS, RTS, BlockAckReq, BlockAck


def board_rate(idx, mcs=False, dsss="asked"):
    """(board rate argument, note) for a hwsim 2.4 GHz rate index (mcs: an HT MCS index; dsss "ofdm": DSSS 1/2 Mbit/s
    as 6 Mbit/s OFDM)."""
    if idx is None: return 6, "default"
    if mcs: return MCS_MBPS.get(idx % 8, 6), "mcs"
    if idx in (0, 1):
        if dsss == "ofdm": return 6, "dsss_as_ofdm"
        return ("dsss1", "dsss2")[idx], None
    if idx in (2, 3): return 6, "cck"
    return H.RATE_IDX_MBPS.get(idx, 6), None


def rx_signal(f):
    """dBm estimate for a received frame: no calibration exists for the AP receiver yet; noise floor -95 dBm + LTF SNR
    (OFDM), a fixed -60 (DSSS). mac80211 only uses it for statistics and minstrel."""
    if f.mod == "ofdm" and f.snr_db is not None: return int(max(-100, min(-20, -95 + f.snr_db)))
    return -60


def rx_rate_idx(f):
    if f.mod == "ofdm": return H.OFDM_IDX.get(f.rate, 4)
    return DSSS_IDX.get(f.rate, 0)


class HwsimRelay:
    def __init__(self, hw, port, radio, channel=8, beacon_mode="template", max_tries=4, lead_us=4000, timeout=0.5,
                 pcap=None, wall=time.time, log=None, ack_signal=-50, ps_hold=True, rate_policy="chain",
                 attempt_log=None, max_queue=None, queue_airtime_ms=15.0, queue_min_frames=2, role="ap", dsss_tx=None,
                 beacon_bssids=None, sta_addr=None):
        self.hw, self.port, self.radio = hw, port, M.mac_bytes(radio)
        self.role = role
        if role == "sta":
            ps_hold = False; beacon_mode = "none"            # no template to send; the AP does not doze
        # our addresses: the radio's (hwsim's ADDR_TRANSMITTER / ADDR_RECEIVER key; the AP's BSSID in ap/repeater, the
        # station's MAC in sta) and, in the repeater, the station interface's (frames from it carry it as TA)
        self.sta_addr = M.mac_bytes(sta_addr) if (role == "repeater" and sta_addr) else None
        if role == "repeater" and self.sta_addr is None: raise ValueError("role repeater needs sta_addr")
        self.own = {self.radio} | ({self.sta_addr} if self.sta_addr else set())
        self.dsss_tx = dsss_tx or ("ofdm" if role == "sta" else "asked")
        self.dsss_tx_sta = "ofdm" if role == "repeater" else self.dsss_tx     # the station side of a repeater
        self.side_air = collections.Counter()            # side -> medium time of our attempts (us)
        self.beacon_bssids = {M.mac_bytes(b) for b in beacon_bssids} if beacon_bssids else None
        self.channel, self.freq = channel, M.chan_mhz(channel)
        self.beacon_mode, self.max_tries, self.pcap, self.wall = beacon_mode, max_tries, pcap, wall
        self.ack_signal = ack_signal
        self.log = log or (lambda m: None)
        self.clock = Q.TsfClock(wall=wall)
        # queue policy: by airtime per receiver (queue_airtime_ms of medium time queued + in flight per RA, at least
        # queue_min_frames) unless max_queue (frames: oldest dropped) is given; the frame cap
        # behind the airtime policy is only a safety net
        self.max_queue = max_queue
        self.q_air_us = None if max_queue else 1e3 * queue_airtime_ms
        self.q_min = queue_min_frames
        self.txq = Q.TxQueue(port, timeout=timeout, wall=wall, log=self.log, max_queue=max_queue or 1024)
        self.ps_hold, self.rate_policy, self.attempt_log = ps_hold, rate_policy, attempt_log
        self.sta_ps = {}                                  # station address -> PM bit of its last frame to us
        self.pspoll = {}                                  # station address -> (credits, time of the last PS-Poll)
        self.att = collections.defaultdict(collections.Counter)   # board rate -> attempt result -> n
        self.beacons = Q.BeaconScheduler(self.clock, self.txq, self._beacon, lead_us=lead_us)
        self.template = None; self.bseq = 0
        self.counts = collections.Counter()
        self.phy = None                                   # optional: an object whose .counters dict holds the PHY's
                                                          # acks_ofdm / acks_lost / acks_late / tx_noack (status line)
        self.status_lat = collections.defaultdict(lambda: collections.deque(maxlen=8192))   # kind -> s
        self.cur = collections.Counter()

    # ---------------------------------------------------------------- kernel -> board
    def poll_kernel(self):
        n = 0
        for m in self.hw.poll():
            if self.on_kernel(m): n += 1
        return n

    def on_kernel(self, m, t=None):
        if m.transmitter is not None and m.transmitter != self.radio:
            self.counts["k_other_radio"] += 1; return False
        t = self.wall() if t is None else t
        self.counts["k_frames"] += 1
        h = M.parse(m.frame)
        kind = h.kind if h else "short"
        if self.pcap: self.pcap.write(m.frame)
        if m.freq is not None and m.freq != self.freq:
            self.counts["k_wrong_freq"] += 1
            self._status(m, False, 0, t, kind)
            return True
        if h is None:
            self.counts["k_short"] += 1; self._status(m, False, 0, t, kind); return True
        is_beacon = h.ftype == M.TYPE_MGMT and h.sub == M.ST_BEACON
        if is_beacon and self.beacon_mode == "template":
            self.template = m.frame
            bf = M.beacon_fields(m.frame)
            if bf and bf[1]: self.beacons.interval = bf[1] * M.TU_US
            self.counts["k_beacon_template"] += 1
            self._status(m, True, 1, t, "beacon-template")
            return True
        idx = m.first_rate_idx()
        chain = [(i, c) for i, c in (m.rates or []) if i is not None and i >= 0 and c > 0] or [(idx if idx is not None else 4, 1)]
        mcs = m.mcs_idx() if hasattr(m, "mcs_idx") else set()
        group = bool(h.addr1[0] & 1)
        needs_ack = not m.no_ack and not group
        tsf = h.ftype == M.TYPE_MGMT and h.sub in (M.ST_BEACON, M.ST_PROBE_RESP)
        tries = max(1, min(m.tries() or 1, self.max_tries)) if needs_ack else 1
        is_data = h.ftype == M.TYPE_DATA
        side = self.side_of(h)
        meta = {"msg": m, "t_kernel": t, "attempt": 1, "tries": tries, "kind": kind, "idx": chain[0][0],
                "chain": chain, "mcs": mcs, "used": collections.Counter(), "ra": h.addr1, "data": is_data, "side": side}
        self.counts["tx_" + kind] += 1
        if self.role == "repeater": self.counts["tx_side_" + side] += 1
        if self.ps_hold and needs_ack and is_data and self.sta_ps.get(h.addr1) and not self._take_pspoll(h.addr1, t):
            self.counts["ps_filtered"] += 1
            self._log_attempt(meta, len(m.frame), None, "ps-filtered", None)
            self._status(m, False, 0, t, kind, meta)
            return True
        rate = self._attempt_rate(meta)
        meta["air_us"] = Q.airtime_us(len(m.frame), rate, needs_ack)
        meta["qkey"] = h.addr1 if not group else b"group"
        if self.q_air_us is not None and h.ftype != M.TYPE_MGMT and self._over_airtime(meta["qkey"], meta["air_us"]):
            # tail drop: the newest frame is answered "not acked" at once, so the sender sees loss after ~queue_airtime_ms
            # of queue instead of 100 ms (a 64-frame cap = up to ~120 ms at the rates in use)
            self.counts["q_airtime_drop"] += 1
            self._log_attempt(meta, len(m.frame), None, "airtime-drop", None)
            self._status(m, False, 0, t, kind, meta)
            return True
        self.txq.submit(Q.TxEntry(m.frame, rate=rate, needs_ack=needs_ack, tsf=tsf, cb=self._done, kind=kind, meta=meta))
        return True

    def side_of(self, h):
        """Which interface a kernel frame comes from: "sta" (the station interface: role sta, or TA = the repeater's
        station address) or "ap"."""
        if self.role == "sta": return "sta"
        if self.role == "repeater" and h is not None and h.addr2 == self.sta_addr: return "sta"
        return "ap"

    def queued_airtime(self, key):
        """(us, frames) queued + in flight for one receiver key (RA bytes, or b"group")."""
        us = n = 0
        for e in list(self.txq.q) + list(self.txq.inflight.values()):
            if e.meta.get("qkey") == key: us += e.meta.get("air_us", 0); n += 1
        return us, n

    def _over_airtime(self, key, add_us):
        us, n = self.queued_airtime(key)
        return n >= self.q_min and us + add_us > self.q_air_us

    def _attempt_rate(self, md):
        """Board rate of the next attempt (md["attempt"]) from the kernel's rate chain; remembers its index."""
        ch = md["chain"]
        k = 0 if self.rate_policy == "first" else min(md["attempt"] - 1, len(ch) - 1)
        md["cur_idx"] = ch[k][0]
        rate, note = board_rate(ch[k][0], ch[k][0] in md.get("mcs", ()),
                                self.dsss_tx_sta if md.get("side") == "sta" else self.dsss_tx)
        if note: self.counts["rate_" + note] += 1
        return rate

    def _take_pspoll(self, sta, t):
        n, tp = self.pspoll.get(sta, (0, 0.0))
        if n > 0 and t - tp < 0.1:
            self.pspoll[sta] = (n - 1, tp); self.counts["ps_poll_released"] += 1
            return True
        return False

    def _log_attempt(self, md, length, rate, status, r):
        if rate is not None: self.att[str(rate)][status] += 1
        if self.attempt_log is None: return
        row = {"t": round(self.wall(), 6), "kind": md["kind"], "side": md.get("side"), "ra": M.mac_str(md["ra"]), "len": length, "rate": rate,
               "idx": md.get("cur_idx"), "attempt": md["attempt"], "status": status,
               "deferrals": getattr(r, "deferrals", None), "tsf": getattr(r, "tsf", None),
               "ack_outcome": getattr(r, "ack_outcome", None),
               "sta_ps": bool(self.sta_ps.get(md["ra"]))}
        self.attempt_log.write(json.dumps(row) + "\n")

    def _done(self, e):
        md = e.meta
        st = e.status
        self.counts["res_" + st] += 1
        self.counts["att_%s_%s" % (e.rate, st)] += 1
        if "cur_idx" in md and st != "overflow": md["used"][md["cur_idx"]] += 1
        self._log_attempt(md, len(e.mpdu), e.rate, st, e.result)
        if st != "overflow":
            sd = md.get("side", "ap"); self.side_air[sd] += md.get("air_us", 0); self.counts["att_side_" + sd] += 1
        if e.needs_ack and st in ("no-ack", "cca-fail", "late", "cancelled", "underrun") and md["attempt"] < md["tries"]:
            if self.ps_hold and md.get("data") and self.sta_ps.get(md.get("ra")):
                self.counts["ps_noretry"] += 1          # it dozes: mac80211 buffers the frame and resends it later
            else:
                md["attempt"] += 1; self.counts["host_retries"] += 1
                rate = self._attempt_rate(md)
                md["air_us"] = Q.airtime_us(len(e.mpdu), rate, True)
                self.txq.submit(Q.TxEntry(M.with_retry(e.mpdu), rate=rate, needs_ack=True, tsf=e.tsf, cb=self._done,
                                          kind=e.kind, meta=md), front=True)
                return
        ok = st == "acked" or (st == "sent" and not e.needs_ack)
        self._status(md["msg"], ok, md["attempt"], None, md["kind"], md)

    def _ps_update(self, sta, pm, t):
        old = self.sta_ps.get(sta, False)
        self.sta_ps[sta] = pm
        if pm == old: return
        self.counts["ps_enter" if pm else "ps_exit"] += 1
        if not pm or not self.ps_hold: return
        # queued data for this station would go to a sleeping receiver: answer it now (filtered by mac80211)
        for e in self.txq.remove(lambda e: e.needs_ack and e.meta.get("data") and e.meta.get("ra") == sta):
            self.counts["ps_flushed"] += 1
            self._log_attempt(e.meta, len(e.mpdu), None, "ps-flushed", None)
            self._status(e.meta["msg"], False, e.meta["attempt"] - 1, t, e.meta["kind"], e.meta)

    def _status(self, m, ok, attempts, t, kind, md=None):
        if m.cookie is None: return
        flags = H.TX_STAT_ACK if ok else 0
        used = (md or {}).get("used")
        if used:
            rates = [(i, used[i]) for i in dict.fromkeys(i for i, _ in md["chain"]) if used.get(i)]
        else:
            idx = (md or {}).get("idx", m.first_rate_idx() if m.first_rate_idx() is not None else 4)
            rates = [(idx, max(1, attempts))]
        self.hw.tx_info(m.transmitter or self.radio, m.cookie, flags, self.ack_signal, rates=rates)
        now = self.wall()
        t0 = md["t_kernel"] if md else t
        if t0 is not None: self.status_lat[kind].append(now - t0)
        self.counts["status_ack" if ok else "status_noack"] += 1

    def _beacon(self, tbtt):
        if self.template is None: return None
        self.bseq = (self.bseq + 1) & 0xFFF
        return M.with_seq(self.template, self.bseq)

    # ---------------------------------------------------------------- board -> kernel
    def on_frame(self, f):
        self.counts["rx_" + f.mod] += 1
        if not f.fcs_ok or not f.psdu or len(f.psdu) < 14:
            self.counts["rx_bad_fcs"] += 1; return
        p = f.psdu[:-4]
        h = M.parse(p)
        if h is None: return
        if h.ftype == M.TYPE_CTRL and h.sub in DROP_CTRL:
            self.counts["rx_ctrl_dropped"] += 1; return
        if h.addr2 in self.own:
            self.counts["rx_own"] += 1; return
        group = bool(h.addr1[0] & 1)
        if not group and h.addr1 not in self.own:
            self.counts["rx_not_us"] += 1; return
        if h.ftype == M.TYPE_MGMT and h.sub == M.ST_BEACON:
            if self.role == "ap" or (self.beacon_bssids is not None and h.addr3 not in self.beacon_bssids):
                self.counts["rx_beacon_other"] += 1; return        # neighbours' beacons: of no use to an AP's mac80211
            self.counts["rx_beacon_to_kernel"] += 1                # a station's scan results and connection monitor
        if self.role == "repeater":
            self.counts["rx_group" if group else ("rx_to_sta" if h.addr1 == self.sta_addr else "rx_to_ap")] += 1
        self.counts["rx_to_kernel"] += 1
        if self.pcap: self.pcap.write(p)
        self.hw.rx_frame(self.radio, p, rx_rate_idx(f), rx_signal(f), self.freq)
        # power save after the injection, so the kernel has seen the PM bit before any status it causes
        if h.addr1 in self.own and h.addr2 is not None:
            now = self.wall()
            if h.ftype in (M.TYPE_DATA, M.TYPE_MGMT):
                self._ps_update(h.addr2, bool(h.pwrmgt), now)
            elif h.ftype == M.TYPE_CTRL and h.sub == M.ST_PSPOLL:
                n, _ = self.pspoll.get(h.addr2, (0, 0.0))
                self.pspoll[h.addr2] = (min(n + 1, 8), now); self.counts["rx_ps_poll"] += 1

    def on_result(self, r):
        # why an attempt went unacked (TxResult.ack_outcome; None from a radio that does not report it): acks_badfcs /
        # acks_other / acks_silence, per no-ack attempt
        ao = getattr(r, "ack_outcome", None)
        if ao is not None:
            self.counts["ack_outcome_results"] += 1
            if r.status == "no-ack" and ao in ACK_MISS_KEYS:
                self.counts[ACK_MISS_KEYS[ao]] += 1
        self.txq.on_result(r)

    # ---------------------------------------------------------------- loop
    def service(self, snapshot=None):
        self.clock.update(snapshot)
        if self.beacon_mode == "template" and self.template is not None: self.beacons.service()
        self.txq.service()

    def stats(self):
        lat = {}
        for k, v in self.status_lat.items():
            a = sorted(v)
            lat[k] = {"n": len(a), "p50_ms": round(1e3 * a[len(a) // 2], 3), "p95_ms": round(1e3 * a[int(0.95 * (len(a) - 1))], 3),
                      "max_ms": round(1e3 * a[-1], 3)}
        allv = sorted(x for k, v in self.status_lat.items() if k != "beacon-template" for x in v)
        return {"counts": dict(self.counts), "tx": self.txq.stats(), "beacons": self.beacons.stats(),
                "queue_policy": ({"max_frames": self.max_queue} if self.max_queue else
                                 {"airtime_ms": self.q_air_us / 1e3, "min_frames": self.q_min}),
                "attempts_by_rate": {k: dict(v) for k, v in sorted(self.att.items())},
                "stations_dozing": [M.mac_str(a) for a, p in self.sta_ps.items() if p],
                "side_airtime_ms": {k: round(v / 1e3, 3) for k, v in sorted(self.side_air.items())},
                "status_latency": lat,
                "status_latency_all_ms": {"n": len(allv), "p50": round(1e3 * allv[len(allv) // 2], 3),
                                          "p95": round(1e3 * allv[int(0.95 * (len(allv) - 1))], 3),
                                          "p99": round(1e3 * allv[int(0.99 * (len(allv) - 1))], 3),
                                          "max": round(1e3 * allv[-1], 3)} if allv else None}

    def line(self, prev):
        c = dict(self.counts)
        d = {k: v - prev.get(k, 0) for k, v in c.items() if v - prev.get(k, 0)}
        keys = ("k_frames", "status_ack", "status_noack", "host_retries", "rx_to_kernel", "rx_ofdm", "rx_dsss")
        qd = d.get("q_airtime_drop", 0) + self.txq.counts.get("overflow", 0) - prev.get("_txq_overflow", 0)
        c["_txq_overflow"] = self.txq.counts.get("overflow", 0)
        b = self.beacons.counts
        # "late" = beacons more than 1 ms after their TBTT, cumulative (BeaconScheduler "late_1ms")
        if self.role == "sta":
            mid = "beacons in %d" % d.get("rx_beacon_to_kernel", 0)
        elif self.role == "repeater":
            pa = c.get("_side_air", {})
            air = {k: v - pa.get(k, 0) for k, v in self.side_air.items()}
            c["_side_air"] = dict(self.side_air)
            mid = ("beacons sent %d late %d in %d | sta tx %d rx %d air %.0f ms | ap tx %d rx %d air %.0f ms" % (
                b.get("sent", 0), b.get("late_1ms", 0), d.get("rx_beacon_to_kernel", 0), d.get("tx_side_sta", 0),
                d.get("rx_to_sta", 0), air.get("sta", 0) / 1e3, d.get("tx_side_ap", 0), d.get("rx_to_ap", 0),
                air.get("ap", 0) / 1e3))
        else:
            mid = "beacons sent %d late %d" % (b.get("sent", 0), b.get("late_1ms", 0))
        return ("kernel %d status ack %d noack %d retries %d | to kernel %d (heard ofdm %d dsss %d) | %s "
                "| queue %d inflight %d drops %d" % (tuple(d.get(k, 0) for k in keys) + (
                    mid, len(self.txq.q), len(self.txq.inflight), qd)) + self._ack_line(d, c, prev)), c

    def _ack_line(self, d, c, prev):
        """The status line's tail: why attempts went unacked in the interval (`noack why`, from the TX results'
        ACK outcome: '-' when no result carried one) and the PHY's counters (16-bit, wrapping: differenced mod 2^16
        against the previous line; `gw -` while `phy` is unset or has not reported them). acks_ofdm / acks_lost / acks_late are OUR ACKs to received frames
        (sent / not sent / sent late), tx_noack the board's count of attempts without an ACK."""
        n = [d.get(ACK_MISS_KEYS[k], 0) for k in ("bad-fcs", "other", "silence")]
        why = "badfcs %d other %d silence %d" % tuple(n) if c.get("ack_outcome_results") else "-"
        gw = dict(self.phy.counters) if self.phy is not None else {}
        if not all(k in gw for k in GW_COUNTERS):
            return " | noack why %s | gw -" % why
        p = prev.get("_gw")
        c["_gw"] = {k: gw[k] for k in GW_COUNTERS}
        dv = [(gw[k] - p[k]) & 0xFFFF if p else gw[k] for k in GW_COUNTERS]
        return (" | noack why %s | gw acks_ofdm %d acks_lost %d acks_late %d tx_noack %d%s" %
                ((why,) + tuple(dv) + ("" if p else " (since start)",)))


# no-ack TX result's ACK outcome (radio.ACK_OUTCOMES) -> relay counter; the PHY counters on the status line
ACK_MISS_KEYS = {"bad-fcs": "acks_badfcs", "other": "acks_other", "silence": "acks_silence"}
GW_COUNTERS = ("acks_ofdm", "acks_lost", "acks_late", "tx_noack")


def phy_netdev(phy):
    """The netdev of a wiphy (by sysfs: /sys/class/ieee80211/<phy>/index, then `iw dev`)."""
    try:
        idx = int(open("/sys/class/ieee80211/%s/index" % phy).read())
    except OSError:
        return None
    cur = None
    for line in subprocess.run(["iw", "dev"], capture_output=True, text=True).stdout.splitlines():
        s = line.strip()
        if s.startswith("phy#"): cur = int(s[4:])
        elif s.startswith("Interface ") and cur == idx: return s.split()[1]
    return None


def rename_netdev(old, new):
    if old == new: return
    subprocess.run(["ip", "link", "set", "dev", old, "down"], check=True)
    subprocess.run(["ip", "link", "set", "dev", old, "name", new], check=True)


def add_sta_vif(phy, ifname, mac):
    """A managed interface on the radio `phy` with address `mac` (mac80211 gives a second interface the radio's
    permanent address again; it may be changed while the interface is down)."""
    subprocess.run(["iw", "phy", phy, "interface", "add", ifname, "type", "managed"], check=True)
    subprocess.run(["ip", "link", "set", "dev", ifname, "address", mac], check=True)
