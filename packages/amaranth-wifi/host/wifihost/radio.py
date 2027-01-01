"""What the host MAC code (txq.py, relay.py) needs from a radio, and a radio made of software.

A radio is any object with

    wifi_tx(mpdu, rate=6, needs_ack=False, tsf=False, timed=None, no_csma=False, tag=0)
        One attempt at one MPDU (no FCS: the PHY adds it). rate: OFDM Mbit/s (6..54) or "dsss1" / "dsss2".
        needs_ack: wait for the ACK after it. tsf: write the radio's TSF into octets 24-31 at transmit time (beacons,
        probe responses). timed: not before this TSF (low 32 bits). tag (1-255) comes back in the result. The radio
        holds at most two frames; a third is answered "refused".
    a result for every wifi_tx: a TxResult handed to whoever consumes results (TxQueue.on_result, through the relay)
    received frames: an RxFrame each (HwsimRelay.on_frame)
    a TSF snapshot now and then: {"tsf": us, "now": receiver stamp or None, "t": host time of the reading}, which the
        caller passes to HwsimRelay.service(); beacon times are computed from it

and whose PHY answers a received unicast frame for its own address with an ACK a SIFS later. With amaranth_wifi.ap.ApMac
these are its WIFI_TX messages, its TX-result and snapshot words and the receivers' frame words; decoding those
words into TxResult / RxFrame is the binding's job (the formats are in ap.py and aprx.py).

SoftRadio is such a radio without hardware: frames go to an `air` callable and come back from deliver(). It models
the two buffers, frame order, timed frames, TSF insertion, airtime and a result latency; not CSMA, not the PHY.
It is what e2e.py and the tests run the relay on.
"""
import collections, struct, time

from . import txq as Q

STATUSES = ("sent", "acked", "no-ack", "cca-fail", "late", "underrun", "refused", "cancelled")   # ap.STATUS order
ACK_OUTCOMES = ("acked", "bad-fcs", "other", "silence")


class RxFrame:
    """A received frame: mod "ofdm" or "dsss"; rate (Mbit/s number for OFDM, "1M" / "2M" / "5.5M" / "11M" for DSSS);
    psdu (bytes, FCS included); fcs_ok; snr_db (OFDM, or None); host_t."""
    __slots__ = ("mod", "rate", "psdu", "fcs_ok", "snr_db", "host_t")

    def __init__(self, psdu, rate=6, mod="ofdm", fcs_ok=True, snr_db=None, host_t=None):
        self.psdu, self.rate, self.mod, self.fcs_ok, self.snr_db, self.host_t = psdu, rate, mod, fcs_ok, snr_db, host_t


class TxResult:
    """The result of one wifi_tx: tag, status (one of STATUSES), deferrals (busy-medium restarts of the countdown, or
    None), tsf (low 32 bits at the frame's start, or None), host_t (when the host learned it, or None), ack_outcome
    (one of ACK_OUTCOMES: what the receivers saw during the ACK wait; None when not reported)."""
    __slots__ = ("tag", "status", "deferrals", "tsf", "rate", "host_t", "ack_outcome")

    def __init__(self, tag, status, deferrals=0, tsf=None, rate=None, host_t=None, ack_outcome=None):
        self.tag, self.status, self.deferrals, self.tsf, self.rate = tag, status, deferrals, tsf, rate
        self.host_t, self.ack_outcome = host_t, ack_outcome

    def __repr__(self):
        return "TxResult(tag %s %s tsf %s)" % (self.tag, self.status, self.tsf)


class SoftRadio:
    """A radio in software. air(mpdu, rate) is called once per attempt when the frame "starts" and returns True (the
    addressee acknowledged), False (it did not) or None (nobody to acknowledge: group frames, unknown receivers).
    deliver(mpdu, rate) is a frame arriving from the air (no FCS: one is appended, good).

    Time: the TSF is host time since construction in microseconds. pump() must be called often: it starts frames
    whose turn and time have come and hands out results `result_us` after the end of their airtime (airtime=False:
    no airtime, only the latency), and refreshes the snapshot every `snap_s`."""

    def __init__(self, air=None, depth=2, result_us=2500.0, airtime=True, snap_s=0.07, wall=time.time):
        self.air, self.depth, self.result_us, self.airtime, self.snap_s, self.wall = air, depth, result_us, airtime, snap_s, wall
        self.t0 = wall()
        self.on_frame = self.on_result = None
        self.buf = collections.deque()             # frames held, in order: dicts
        self.due = collections.deque()             # (host time, TxResult)
        self.free_at = 0.0                         # host time the medium is ours again
        self.snapshot = None; self._snap_t = 0.0
        self.counters = {}                         # a PHY would report acks_ofdm ... here; this one has none
        self.counts = collections.Counter()

    def tsf(self, t=None):
        return int(((self.wall() if t is None else t) - self.t0) * 1e6)

    def wifi_tx(self, mpdu, rate=6, needs_ack=False, tsf=False, timed=None, no_csma=False, tag=0):
        now = self.wall()
        if len(self.buf) >= self.depth:
            self.counts["refused"] += 1
            self.due.append((now + 1e-6 * self.result_us, TxResult(tag, "refused")))
            return
        self.buf.append({"mpdu": bytes(mpdu), "rate": rate, "needs_ack": needs_ack, "tsf": tsf, "timed": timed,
                         "tag": tag, "start": None})
        self.counts["accepted"] += 1

    def deliver(self, mpdu, rate=6, mod="ofdm", snr_db=30.0):
        self.counts["rx"] += 1
        if self.on_frame is not None:
            self.on_frame(RxFrame(bytes(mpdu) + b"\0\0\0\0", rate=rate, mod=mod, fcs_ok=True, snr_db=snr_db,
                                  host_t=self.wall()))

    def pump(self):
        now = self.wall()
        if now - self._snap_t >= self.snap_s:
            self._snap_t = now; self.snapshot = {"tsf": self.tsf(now), "now": None, "t": now}
        while self.buf:
            f = self.buf[0]
            if f["start"] is None:
                if now < self.free_at: break
                ts = self.tsf(now)
                if f["timed"] is not None and Q._s32(f["timed"] - ts) > 0: break        # not yet its time
                f["start"] = now; f["tsf_start"] = ts & 0xFFFFFFFF
                p = f["mpdu"]
                if f["tsf"] and len(p) >= 32: p = p[:24] + struct.pack("<Q", ts) + p[32:]
                ack = self.air(p, f["rate"]) if self.air is not None else None
                self.counts["tx"] += 1
                if not f["needs_ack"]: st = "sent"
                else: st = "acked" if ack else "no-ack"
                air_s = 1e-6 * Q.airtime_us(len(p), f["rate"], f["needs_ack"], access=False) if self.airtime else 0.0
                self.free_at = now + air_s
                ao = None if not f["needs_ack"] else ("acked" if ack else "silence")
                self.due.append((now + air_s + 1e-6 * self.result_us,
                                 TxResult(f["tag"], st, 0, f["tsf_start"], f["rate"], ack_outcome=ao)))
                f["end"] = now + air_s
            if now < f["end"]: break
            self.buf.popleft()                                                          # its buffer is free again
        while self.due and self.due[0][0] <= now:
            _, r = self.due.popleft()
            r.host_t = now
            if self.on_result is not None: self.on_result(r)
