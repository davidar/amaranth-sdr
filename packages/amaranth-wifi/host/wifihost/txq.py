"""Host side of the Wi-Fi AP PHY's transmit path: the board takes at most two frames
(two 3072-octet buffers; a third commit is refused) and answers each with a source-50 TX result carrying the frame's
8-bit tag, so the host keeps its own queue and feeds the board as results come back. Used by relay.py (hostapd through mac80211_hwsim);
any other host MAC can use it the same way.

  TsfClock       the board's 64-bit TSF (us) against host time, from the (TSF, now) snapshots of source 50
                 (every 70 ms and on CMD_WIFI_AP field 15 sub 0). Keeps the largest TSF-minus-host-time offset of
                 recent snapshots (the one that waited least in USB/host buffers). Also maps a receiver's 24-bit
                 60 MS/s `now` stamp to TSF.
  TxQueue        tags, the two-frame window, priorities (front=True for beacons), results matched by tag, refused
                 commits re-queued, lost results swept after `timeout` s (the frame is reported "lost"), latency
                 bookkeeping (queued -> submitted -> result, host clock). An entry with `expires` (host time) still
                 queued after it is finished as "stale" and never sent (a late probe response is wasted airtime).
  BeaconScheduler  submits a beacon for each TBTT (multiple of the beacon interval in TSF us) `lead_us` before it,
                 timed (TSF >= TBTT) with TSF insertion; a timed frame blocks the board's queue until its time
                 (ap.py: the buffers go in order), so the lead is also the longest a probe response waits behind
                 a beacon. Records TBTT error (TX start TSF - TBTT) per beacon. Beacon before data: from
                 `reserve_us` before the beacon's submission the queue keeps one board buffer free (at most
                 depth - 1 other frames in flight), so the beacon is never refused or stuck behind two data
                 frames (measured on air: the TBTT error's 95th percentile grew with data in both buffers).

`port` is the radio (radio.py): anything with wifi_tx(mpdu, rate, needs_ack, tsf, timed, no_csma, tag).
"""
import collections, time

STATUS_OK = ("sent", "acked")
OFDM_CODE_MBPS = {0: 6, 1: 9, 2: 12, 3: 18, 4: 24, 5: 36, 6: 48, 7: 54}   # board rate codes (WIFI_TX header)
# medium access around one attempt (802.11-2024 ERP/OFDM, 20 MHz): DIFS = SIFS + 2 slots, mean backoff of CW 15
DIFS_US, SLOT_US, SIFS_US, MEAN_BACKOFF_US = 28, 9, 16, 7.5 * 9
ACK_6M_US = 20 + 4 * 6 + 6                          # 14-octet ACK at 6 Mbit/s: preamble + 6 symbols + signal ext.


def airtime_us(n_mpdu, rate, needs_ack=False, access=True):
    """Medium time of one attempt of an n_mpdu-octet MPDU (FCS added by the gateware) at `rate` (OFDM Mbit/s, or
    "dsss1"/"dsss2"; rate_of_code() maps a board rate code): PPDU + (DIFS + mean backoff when access) + (SIFS + ACK
    when needs_ack). Used by the relay's airtime queue cap and the fake air's medium model."""
    n = n_mpdu + 4
    if rate == "dsss1": ppdu = 192 + 8 * n; ack = 192 + 112
    elif rate == "dsss2": ppdu = 192 + 4 * n; ack = 192 + 112
    else:
        try: mbps = float(rate)
        except (TypeError, ValueError): mbps = 6.0
        ndbps = 4 * mbps
        ppdu = 20 + 4 * int(-(-(16 + 8 * n + 6) // ndbps)) + 6
        ack = ACK_6M_US
    t = ppdu + (DIFS_US + MEAN_BACKOFF_US if access else 0)
    if needs_ack: t += SIFS_US + ack
    return t


def rate_of_code(code):
    """airtime_us rate of a WIFI_TX header rate code (0-7 OFDM 6-54 Mbit/s, 8/9 DSSS 1/2 Mbit/s)."""
    return {8: "dsss1", 9: "dsss2"}.get(code, OFDM_CODE_MBPS.get(code, 6))


def _s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v >> 31 else v


def _s24(v):
    v &= 0xFFFFFF
    return v - (1 << 24) if v >> 23 else v


class TsfClock:
    def __init__(self, keep=16, wall=time.time):
        self.offs = collections.deque(maxlen=keep); self.last = None; self.n = 0; self.wall = wall

    def update(self, snap):
        """snap = the radio's latest TSF snapshot {"tsf", "now", "t"} (t = host time.time() when the word arrived)."""
        if snap is None or snap is self.last or snap.get("t") is None: return False
        self.last = snap; self.n += 1
        self.offs.append(snap["tsf"] - snap["t"] * 1e6)
        return True

    @property
    def ready(self):
        return bool(self.offs)

    def tsf(self, t=None):
        """TSF (us, float) at host time t (default now), or None before the first snapshot."""
        if not self.offs: return None
        return max(self.offs) + (self.wall() if t is None else t) * 1e6

    def tsf_of_now(self, now):
        """TSF (us) of a 24-bit 60 MS/s receiver stamp, from the latest snapshot (valid within +-0.14 s of it)."""
        if self.last is None or now is None: return None
        return self.last["tsf"] + _s24(now - self.last["now"]) / 60.0


class TxEntry:
    __slots__ = ("mpdu", "rate", "needs_ack", "tsf", "timed", "no_csma", "cb", "kind", "meta", "tag", "t_queued",
                 "t_submit", "t_result", "result", "status", "refusals", "expires")

    def __init__(self, mpdu, rate=6, needs_ack=False, tsf=False, timed=None, no_csma=False, cb=None, kind="frame",
                 meta=None, expires=None):
        self.expires = expires
        self.mpdu, self.rate, self.needs_ack, self.tsf, self.timed, self.no_csma = mpdu, rate, needs_ack, tsf, timed, no_csma
        self.cb, self.kind, self.meta = cb, kind, meta if meta is not None else {}
        self.tag = None; self.t_queued = self.t_submit = self.t_result = None; self.result = None; self.status = None
        self.refusals = 0


class TxQueue:
    def __init__(self, port, depth=2, timeout=0.5, max_queue=64, wall=time.time, log=None):
        self.port, self.depth, self.timeout, self.max_queue, self.wall = port, depth, timeout, max_queue, wall
        self.log = log or (lambda m: None)
        self.q = collections.deque(); self.inflight = collections.OrderedDict()   # tag -> entry
        self._tag = 0; self.hold_until = 0.0
        self.reserve = None                    # callable -> True while a board buffer must stay free for a beacon
        self.counts = collections.Counter()
        self.lat_submit = collections.deque(maxlen=4096)   # queued -> submitted, s
        self.lat_result = collections.deque(maxlen=4096)   # submitted -> result arrived, s

    def submit(self, e, front=False):
        e.t_queued = self.wall()
        if len(self.q) >= self.max_queue:
            old = self.q.popleft() if not front else self.q.pop()
            self.counts["overflow"] += 1
            self._finish(old, "overflow", None)
        (self.q.appendleft if front else self.q.append)(e)
        self.counts["queued"] += 1
        self.service()
        return e

    def remove(self, pred):
        """Take the queued (not in-flight) entries for which pred(entry) is true out of the queue and return them;
        their callbacks are NOT called (the caller answers for them)."""
        keep, out = collections.deque(), []
        for e in self.q:
            (out if pred(e) else keep).append(e)
        self.q = keep
        self.counts["removed"] += len(out)
        return out

    def _next_tag(self):
        for _ in range(255):
            self._tag = self._tag % 255 + 1
            if self._tag not in self.inflight: return self._tag
        raise RuntimeError("no free tag")

    def service(self):
        """Feed the board up to `depth` frames; sweep results that never came. Call often."""
        now = self.wall()
        for tag, e in list(self.inflight.items()):
            if now - e.t_submit > self.timeout:
                del self.inflight[tag]; self.counts["lost"] += 1
                self.log("wifi tx: no result for tag %d (%s) after %.0f ms" % (tag, e.kind, 1e3 * (now - e.t_submit)))
                self._finish(e, "lost", None)
        if now < self.hold_until: return
        while self.q and len(self.inflight) < self.depth:
            if (self.reserve is not None and self.q[0].kind != "beacon" and len(self.inflight) >= self.depth - 1
                    and self.reserve()):
                self.counts["reserved"] += 1     # the last buffer waits for the beacon
                break
            e = self.q.popleft()
            if e.expires is not None and now > e.expires:
                self.counts["stale"] += 1
                self._finish(e, "stale", None)
                continue
            e.tag = self._next_tag(); e.t_submit = self.wall()
            self.inflight[e.tag] = e
            try:
                self.port.wifi_tx(e.mpdu, rate=e.rate, needs_ack=e.needs_ack, tsf=e.tsf, timed=e.timed,
                                  no_csma=e.no_csma, tag=e.tag)
            except Exception as ex:                                     # noqa: BLE001 - report, keep going
                del self.inflight[e.tag]; self.counts["submit_error"] += 1
                self.log("wifi tx: submit failed: %r" % (ex,))
                self._finish(e, "error", None)
                continue
            self.counts["submitted"] += 1
            self.lat_submit.append(e.t_submit - e.t_queued)

    def on_result(self, r):
        """A TX result from the radio (radio.TxResult)."""
        e = self.inflight.pop(r.tag, None)
        if e is None:
            self.counts["result_unknown"] += 1; return
        if r.status == "refused" and e.refusals < 3:
            # both board buffers were full (our window and the board's disagree: a lost result): retry shortly
            e.refusals += 1; self.counts["refused"] += 1
            self.q.appendleft(e); self.hold_until = self.wall() + 0.005
            return
        t = r.host_t if r.host_t is not None else self.wall()
        self.lat_result.append(t - e.t_submit)
        self._finish(e, r.status, r, t)
        self.service()

    def _finish(self, e, status, r, t=None):
        e.status, e.result, e.t_result = status, r, t if t is not None else self.wall()
        self.counts["st_" + status] += 1
        if e.cb is not None:
            e.cb(e)

    def stats(self):
        def pct(v, scale=1e3):
            if not v: return None
            a = sorted(v)
            return {"n": len(a), "p50": round(a[len(a) // 2] * scale, 3), "p95": round(a[int(0.95 * (len(a) - 1))] * scale, 3),
                    "max": round(a[-1] * scale, 3)}
        return {"counts": dict(self.counts), "queued": len(self.q), "inflight": len(self.inflight),
                "submit_ms": pct(self.lat_submit), "result_ms": pct(self.lat_result)}


class BeaconScheduler:
    """One beacon per TBTT through `txq`; make(tbtt_tsf, seq_hint) -> MPDU (or None to skip this TBTT)."""

    def __init__(self, clock, txq, make, interval_us=102400, lead_us=4000, rate=6, skip_late_us=2000, reserve_us=3000):
        self.clock, self.txq, self.make, self.interval, self.lead, self.rate = clock, txq, make, interval_us, lead_us, rate
        self.skip_late = skip_late_us
        self.reserve_us = reserve_us
        if reserve_us:
            txq.reserve = self._reserve
        self.next_tbtt = None; self.counts = collections.Counter()
        self.err_us = collections.deque(maxlen=4096); self.recent = collections.deque(maxlen=64)
        self.defer = collections.Counter(); self.defer_late = collections.Counter()   # CSMA deferrals per beacon
        self.on_beacon = None

    def service(self):
        tsf = self.clock.tsf()
        if tsf is None: return
        if self.next_tbtt is None:
            self.next_tbtt = (int(tsf + self.lead) // self.interval + 1) * self.interval
        while self.next_tbtt - tsf <= self.lead:
            tb = self.next_tbtt; self.next_tbtt += self.interval
            if tsf - tb > self.skip_late:            # the host missed this TBTT (a stall): skip, never send late
                self.counts["skipped"] += 1; continue
            mpdu = self.make(tb)
            if mpdu is None:
                self.counts["none"] += 1; continue
            self.counts["queued"] += 1
            self.txq.submit(TxEntry(mpdu, rate=self.rate, tsf=True, timed=tb & 0xFFFFFFFF, cb=self._done,
                                    kind="beacon", meta={"tbtt": tb}), front=True)

    def _reserve(self):
        """True from reserve_us before the next beacon's submission (TBTT - lead) until it is submitted."""
        tsf = self.clock.tsf()
        if tsf is None or self.next_tbtt is None: return False
        return self.next_tbtt - tsf <= self.lead + self.reserve_us

    def _done(self, e):
        self.counts[e.status] += 1
        row = {"tbtt": e.meta["tbtt"], "status": e.status}
        if e.result is not None and e.result.tsf is not None and e.status in STATUS_OK:
            err = _s32(e.result.tsf - e.meta["tbtt"])
            self.err_us.append(err); row["err_us"] = err; row["deferrals"] = e.result.deferrals
            d = e.result.deferrals
            self.defer[d if d is not None else -1] += 1
            if err > 1000: self.counts["late_1ms"] += 1; self.defer_late[d if d is not None else -1] += 1
        self.recent.append(row)
        if self.on_beacon: self.on_beacon(e, row)

    def stats(self):
        v = sorted(self.err_us)
        q = (lambda f: v[int(f * (len(v) - 1))]) if v else (lambda f: None)
        return {"counts": dict(self.counts), "interval_us": self.interval, "lead_us": self.lead,
                "tbtt_err_us": {"n": len(v), "min": q(0), "p50": q(0.5), "p95": q(0.95), "max": q(1)} if v else None,
                # gateware CSMA deferrals (medium busy while waiting) per beacon, all and those > 1 ms late: tells
                # a busy medium (deferrals > 0) from a host that submitted too late (late with 0 deferrals)
                "deferrals": dict(sorted(self.defer.items())), "deferrals_late_1ms": dict(sorted(self.defer_late.items()))}
