# SPDX-License-Identifier: MIT
"""The host side of amaranth_dsp.ppstime: UTC for a radio's sample counter from a GPS receiver's PPS and NMEA, and the
radio clock's error in ppm. No hardware here: the block is three callables. (PpsTime's rules come from
amaranth_dsp.ppstime as a Python model, so that package and Amaranth have to be importable.)

PpsTime (gateware) counts samples between PPS edges and labels every sample (seconds, ticks); it does not know which
second an edge is. PpsClock polls it twice a second and does the rest:

  * the ppm of the radio's clock against GPS, from the accepted edges (endpoints over up to 64 s: edge jitter / 64 s);
  * UTC: each NMEA RMC sentence is paired with the edge it names (the newest edge at most 0.95 s before the sentence
    arrived); after two pairings in a row that agree, the next edge's label is armed early in the second, and the
    edge after it is checked. A label that later disagrees with NMEA is armed again;
  * labels: utc_of(sample counter) -> (seconds, ticks, exact), flat_of_utc its inverse, vita_of the VITA 49.0
    timestamp fields (TSI 1 UTC + TSF 1 sample count once UTC is set);
  * the line between the sample counter and the host clock (flat_at), good to a few ms, for picking which wrap of a
    short timestamp a packet belongs to.

abs_cfo turns a carrier offset measured with the radio's own clock into true Hz once the ppm is known.

Prior art: UHD's time_spec_t (full seconds + fractional) and multi_usrp::set_time_next_pps / set_time_unknown_pps
(wait for an edge, read the GPS time, arm "that + 1" for the next edge, check after it), which is the recipe used here;
SoapySDR's setHardwareTime(ns, "pps"); GNU Radio's rx_time tags; VITA 49.0 TSI 1 (UTC) / TSF 1 (sample count). A
GPS-disciplined oscillator steers the clock itself; this measures the clock and leaves it alone.
"""
import calendar, collections, os, sys, time

try:
    from amaranth_dsp.ppstime import WIN_LOG2, PpsModel, label_from
except ImportError:                                  # run from a checkout without the package installed
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
    from amaranth_dsp.ppstime import WIN_LOG2, PpsModel, label_from

TSI_UTC, TSI_OTHER = 1, 3          # VITA 49.0 integer timestamp types
TSF_SAMPLES = 1                    # fractional timestamp: sample count

POLL_S = 0.5                       # poll period: twice per second, so every PPS edge is seen
PPM_WINDOW_S = 64                  # ppm over the last this many PPS seconds (endpoints: edge jitter / 64 s)
PPM_SANE = 200.0                   # a pair of edges further than this from nominal splits the ppm window
ARM_BEFORE_S = 0.7                 # arm only this early in a second: the write must land before the next edge
NMEA_LAG_MAX_S = 0.95              # an RMC belongs to the newest edge at most this long before its arrival
AGREE_NEEDED = 2                   # consecutive RMC/edge pairings that agree before arming
EDGE_KEEP = 4096                   # edges kept for exact labels of the past (about an hour)


class ClockError(Exception):
    pass


def s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v >> 31 else v


# ---- NMEA time --------------------------------------------------------------------------------------------------
def rmc_utc(line):
    """$xxRMC with status A -> POSIX seconds of the fix epoch (the PPS edge that starts that second), else None.
    Second 60 (a leap second) is refused: POSIX has no name for it."""
    f = line.split("*")[0].split(",")
    if len(f) < 10 or not f[0].endswith("RMC") or f[2] != "A" or len(f[1]) < 6 or len(f[9]) != 6: return None
    try:
        hh, mm, ss = int(f[1][0:2]), int(f[1][2:4]), int(f[1][4:6])
        dd, mo, yy = int(f[9][0:2]), int(f[9][2:4]), 2000 + int(f[9][4:6])
        if ss > 59 or hh > 23 or mm > 59: return None
        frac = f[1][6:]
        if frac and float(frac) != 0.0: return None          # not on a whole second (not a PPS epoch)
        return calendar.timegm((yy, mo, dd, hh, mm, ss, 0, 0, 0))
    except (ValueError, IndexError):
        return None


# ---- absolute CFO -----------------------------------------------------------------------------------------------
def abs_cfo(meas_hz, fc_hz, ppm):
    """A peer's carrier offset from its nominal channel fc, from the CFO our receiver measured against fc (in Hz of
    our own clock: the LO, the down-converter's NCO and the sample rate all come from the one reference, error e =
    ppm 1e-6). The peer is at (fc + meas) (1 + e) true Hz, so its offset is that minus fc. Ours at fc: fc e."""
    e = ppm * 1e-6
    return (fc_hz + meas_hz) * (1 + e) - fc_hz


def own_offset(fc_hz, ppm):
    return fc_hz * ppm * 1e-6


# ---- the discipline ----------------------------------------------------------------------------------------------
class PpsClock:
    """Polls a PpsTime block (tick(), at most once per POLL_S), keeps the edges, sets and verifies UTC from NMEA.
    Labels of the past are exact when the poller saw every accepted edge (a missed in-window edge gives the same label;
    a missed reacquisition would not, which the half-second poll makes unlikely).

    read() -> the block's outputs as one snapshot: a dict with present, holdover, utc_set, armed, measured (bools),
        edges (a count of accepted edges; only zero / non-zero matters here), edge_sec and edge_flat (the newest
        accepted edge's seconds label and sample counter value), period (P); or None when the design has no block.
        How the snapshot reaches the host (registers, a status packet) is the design's business.
    arm(sec): PpsTime's arm with the seconds label of the next edge.
    time_now() -> the free-running sample counter PpsTime counts, read close to read().
    nominal: the sample rate in Hz; win_log2: PpsTime's."""

    def __init__(self, read, arm, time_now, nominal, win_log2=WIN_LOG2, clock=time.time, event=None, auto_arm=True):
        self._read, self._arm, self._now = read, arm, time_now
        self.nominal, self.win_log2, self.clock = int(nominal), win_log2, clock
        self.event = event or (lambda kind, **f: None)
        self.auto_arm = auto_arm
        self.reg = None; self.present_block = None; self.n_polls = 0; self.t_poll = None
        self.edges = collections.deque(maxlen=EDGE_KEEP)   # (edge_flat, edge_sec, P after it, host t of the poll)
        self.line = None                                    # (host t, flat) of the newest poll
        self.prev_flat = None
        self.rmc = collections.deque(maxlen=8)              # (utc seconds, host arrival)
        self.agree = 0; self.assoc = None                   # (edge_flat, expected label) of the last pairing
        self.n_arms = 0; self.n_mismatch = 0; self.arm_pending = None; self.last_err = None
        self.verified = False                               # the newest edge's label matched NMEA
        self.errors = 0
        self.on_edge = []                                   # f(edge_sec, edge_flat, period) per new edge

    # -- reading
    def poll(self):
        t0 = self.clock(); flat = int(self._now()); t1 = self.clock()
        r = self._read()
        self.n_polls += 1; self.t_poll = t1
        self.present_block = r is not None
        if r is None:
            self.reg = None; return None
        if self.prev_flat is not None and flat < self.prev_flat:      # the sample counter restarted (radio reset)
            self.edges.clear(); self.event("clock", change="counter_restart", was=self.prev_flat, now=flat)
            self.agree = 0; self.assoc = None; self.verified = False
        self.prev_flat = flat; self.line = ((t0 + t1) / 2, flat)
        was = self.reg; self.reg = r
        if (r["edges"] or r["edge_flat"]) and (not self.edges or self.edges[-1][0] != r["edge_flat"]):
            self.edges.append((r["edge_flat"], r["edge_sec"], r["period"], t1))
            for f in self.on_edge:
                try: f(r["edge_sec"], r["edge_flat"], r["period"])
                except Exception: self.errors += 1              # noqa: BLE001 - a listener's fault is not the clock's
        if was is not None:
            for k in ("present", "holdover", "utc_set"):
                if was[k] != r[k]: self.event("clock", change=k, value=r[k], ppm=self.ppm())
        return r

    # -- estimates
    def rate(self):
        """Samples per GPS second: the measured P, else nominal."""
        r = self.reg
        return r["period"] if r and r["measured"] else self.nominal

    def ppm(self, window_s=PPM_WINDOW_S):
        """The radio clock against GPS (positive = fast), from the edges of the newest unbroken run: (flat_k -
        flat_j) / (sec_k - sec_j) vs nominal, over up to window_s seconds; None without two edges."""
        e = list(self.edges)
        if len(e) < 2: return None
        k = len(e) - 1; j = k
        while j > 0:
            df, ds = e[j][0] - e[j - 1][0], (e[j][1] - e[j - 1][1]) & 0xFFFFFFFF
            if ds < 1 or ds > 3600 or abs(df / ds / self.nominal - 1) * 1e6 > PPM_SANE: break
            if (e[k][1] - e[j - 1][1]) & 0xFFFFFFFF > window_s: break
            j -= 1
        if j == k:
            r = self.reg
            return (r["period"] / self.nominal - 1) * 1e6 if r and r["measured"] else None
        ds = (e[k][1] - e[j][1]) & 0xFFFFFFFF
        return ((e[k][0] - e[j][0]) / ds / self.nominal - 1) * 1e6

    def flat_at(self, host_t):
        """The sample counter at host time host_t, from the newest poll (host clock error and the poll's own read time
        included: a few ms; used only to pick a stamp's wrap)."""
        if self.line is None: raise ClockError("no poll yet")
        t0, f0 = self.line
        return f0 + int(round((host_t - t0) * self.rate()))

    # -- labels
    def utc_of(self, flat):
        """Sample counter -> (seconds, ticks, exact). exact: between two edges this poller saw, or before the newest
        edge's next possible edge (P - M after it, while present); otherwise extrapolated by the flywheel rule (what
        the gateware does if no edge comes)."""
        if not self.edges: raise ClockError("no PPS edge seen")
        e = self.edges
        if flat < e[0][0]: raise ClockError("sample counter %d before the oldest edge kept" % flat)
        lo, hi = 0, len(e) - 1
        while lo < hi:                                        # newest edge <= flat
            mid = (lo + hi + 1) // 2
            if e[mid][0] <= flat: lo = mid
            else: hi = mid - 1
        ef, es, P, _t = e[lo]
        sec, ticks = label_from(ef, es, P, flat, self.win_log2)
        if lo < len(e) - 1: exact = True
        else:
            r = self.reg
            exact = bool(r and r["present"] and flat - ef < P - (P >> self.win_log2))
        return sec, ticks, exact

    def flat_of_utc(self, sec, ticks):
        """The inverse of utc_of: a UTC label (seconds, ticks), as a VITA 49 packet with TSI 1 and TSF 1 carries it,
        -> the sample counter. Exact for a second whose starting edge this poller saw
        (flat = that edge's counter + ticks: the gateware's ticks restart at each accepted edge); a second after the
        newest edge is extrapolated with the newest period (the flywheel rule: what the gateware does if no edge comes);
        a second before the oldest edge kept is extrapolated backwards with the oldest period."""
        if not self.edges: raise ClockError("no PPS edge seen")
        e = self.edges
        for ef, es, P, _t in reversed(e):
            d = s32(sec - es)
            if d >= 0: return ef + d * P + int(ticks)
        ef, es, P, _t = e[0]
        return ef + s32(sec - es) * P + int(ticks)

    def utc_anchor(self):
        """(edge_sec, edge_flat, period) of the newest edge: enough for another program to map UTC labels onto the
        sample counter as flat_of_utc does, for seconds from that edge on. Raises ClockError before any edge."""
        if not self.edges: raise ClockError("no PPS edge seen")
        ef, es, P, _t = self.edges[-1]
        return es, ef, P

    def utc_set(self):
        return bool(self.reg and self.reg["utc_set"])

    def vita_of(self, flat):
        """VITA 49.0 timestamp fields for sample counter `flat`: (tsi, tsf, integer seconds, fractional). UTC set:
        TSI 1 (UTC) + TSF 1 (samples since the second); otherwise TSI 3 (other), integer 0, fractional = the sample
        counter."""
        if not self.utc_set() or not self.edges:
            return TSI_OTHER, TSF_SAMPLES, 0, flat
        sec, ticks, _x = self.utc_of(flat)
        return TSI_UTC, TSF_SAMPLES, sec, ticks

    def utc_float(self, flat):
        sec, ticks, _x = self.utc_of(flat)
        return sec + ticks / self.rate()

    # -- UTC from NMEA
    def on_sentence(self, line, host_t=None):
        if "RMC" not in line[:7]: return
        u = rmc_utc(line)
        if u is None: return
        self.rmc.append((u, self.clock() if host_t is None else host_t))

    def edge_host_t(self, edge_flat):
        t0, f0 = self.line
        return t0 + (edge_flat - f0) / self.rate()

    def _pair(self):
        """The newest RMC paired with the edge it names: the newest kept edge at most NMEA_LAG_MAX_S before the RMC's
        arrival (host clock, through the sample counter line). Returns ((edge_flat, ...), utc) or None."""
        if not self.rmc or not self.edges or self.line is None: return None
        for u, ta in reversed(self.rmc):
            for e in reversed(self.edges):
                et = self.edge_host_t(e[0])
                if et <= ta:
                    if ta - et < NMEA_LAG_MAX_S: return e, u
                    break
        return None

    def discipline(self):
        """After a poll: pair NMEA with an edge; when the newest edge's label disagrees with what that pairing implies
        (or UTC is unset) and AGREE_NEEDED pairings in a row agreed, arm the next edge's label early in the second
        (UHD's recipe: read the GPS time of an edge, set_time_next_pps(that + 1)); verify after it."""
        r = self.reg
        if r is None or not r["present"]: return
        p = self._pair()
        if p is None: return
        e, u = p; ef = e[0]; rate = self.rate()
        if self.assoc is None or self.assoc[0] != ef:
            if self.assoc is not None:
                prev_ef, prev_u = self.assoc
                ds = round((ef - prev_ef) / rate)
                self.agree = self.agree + 1 if ((u - prev_u) & 0xFFFFFFFF) == ds else 0
            self.assoc = (ef, u)
        newest = self.edges[-1][0]
        expect = (u + round((newest - ef) / rate)) & 0xFFFFFFFF
        if r["utc_set"] and r["edge_sec"] == expect:
            if not self.verified: self.event("clock", change="verified", utc=expect, ppm=self.ppm())
            self.verified = True; self.arm_pending = None
            return
        if r["utc_set"] and (self.arm_pending is None or self.arm_pending[0] != newest):
            if self.verified or self.arm_pending is None:
                self.n_mismatch += 1
                self.last_err = "edge labelled %d, NMEA says %d" % (r["edge_sec"], expect)
                self.event("clock", change="mismatch", labelled=r["edge_sec"], nmea=expect)
            self.verified = False
        if not self.auto_arm or self.agree < AGREE_NEEDED or r["armed"]: return
        if self.arm_pending is not None and self.arm_pending[0] == newest: return
        if self.line[1] - newest > ARM_BEFORE_S * rate: return    # too late in this second: next poll
        self.arm((expect + 1) & 0xFFFFFFFF, newest)

    def arm(self, sec, after_edge=None):
        """The next PPS edge is labelled `sec` (UHD's set_time_next_pps)."""
        self._arm(sec & 0xFFFFFFFF)
        self.n_arms += 1; self.arm_pending = (after_edge, sec)
        self.event("clock", change="arm", next_edge_utc=sec)

    def tick(self, now=None):
        """For a main loop: at most one poll per POLL_S; never raises (counts errors, keeps the last one)."""
        now = self.clock() if now is None else now
        if self.t_poll is not None and now - self.t_poll < POLL_S: return
        try:
            if self.poll() is not None:
                self.discipline()
        except Exception as ex:                               # noqa: BLE001 - the caller's loop goes on
            self.errors += 1; self.last_err = repr(ex); self.t_poll = now

    # -- status
    def status(self):
        """A dict for a status page; {"block": False} when the design has no PpsTime."""
        if self.present_block is None: self.poll()
        if not self.present_block: return {"block": False}
        r = self.reg; p = self.ppm()
        d = {"block": True, "pps_present": r["present"], "holdover": r["holdover"], "utc_set": r["utc_set"],
             "verified": self.verified, "armed": r["armed"], "ppm": None if p is None else round(p, 4),
             "period": r["period"], "measured": r["measured"], "arms": self.n_arms, "mismatches": self.n_mismatch,
             "errors": self.errors, "last_error": self.last_err}
        if r["edges"] and self.line is not None:              # since the last accepted edge
            d["pps_age_s"] = round((self.line[1] - r["edge_flat"]) / self.rate(), 3)
        if r["utc_set"] and self.edges and self.line is not None:
            try:
                u = self.utc_float(self.line[1])
                d["utc"] = time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(int(u))) + ("%.6fZ" % (u % 1))[1:]
                d["host_minus_radio_ms"] = round((self.line[0] - u) * 1e3, 2)
            except ClockError as ex: d["utc_error"] = str(ex)
        return d


# ---- a block for tests and dry runs --------------------------------------------------------------------------------
class ModelBlock:
    """A PpsTime that is not there: PpsModel against a sample counter the caller owns (flat_fn). PPS edges fall at
    phase + k * nominal * (1 + ppm 1e-6) samples (rounded), minus `missing` (edge indices k that do not come), plus
    `glitches` (extra edges at the given sample counter values). read / arm / time_now are PpsClock's three arguments."""

    def __init__(self, flat_fn, nominal, ppm=0.0, phase=1000, missing=(), glitches=(), jitter=0, seed=1):
        import random
        self.flat_fn, self.nominal, self.ppm, self.phase = flat_fn, nominal, ppm, phase
        self.missing = set(missing); self.glitch_at = sorted(glitches); self.jitter = jitter
        self.rng = random.Random(seed)
        self.m = PpsModel(nominal); self.k = 0; self.gi = 0; self.arms = []; self._ef = {}

    def edge_flat(self, k):
        if k not in self._ef:
            j = self.rng.randint(-self.jitter, self.jitter) if self.jitter else 0
            self._ef[k] = self.phase + int(round(k * self.nominal * (1 + self.ppm * 1e-6))) + j
        return self._ef[k]

    def _run(self, flat):
        while True:
            e = self.edge_flat(self.k)
            g = self.glitch_at[self.gi] if self.gi < len(self.glitch_at) else None
            nxt = min(x for x in (e, g, flat + 1) if x is not None)
            if nxt > flat: break
            if g is not None and g == nxt and g < e:
                self.m.edge(g); self.gi += 1
            else:
                if self.k not in self.missing: self.m.edge(e)
                self.k += 1
        self.m.advance(flat)

    def read(self):
        flat = self.flat_fn(); self._run(flat); m = self.m
        sec, ticks = m.label(flat)
        return dict(present=m.present, holdover=m.hold, utc_set=m.set, armed=m.armed is not None, measured=m.measured,
                    edges=m.edges, glitches=m.glitches, edge_sec=m.edge_sec, edge_flat=m.edge_s, period=m.P,
                    reacq=m.reacq, fly=m.fly, now_sec=sec, now_ticks=ticks)

    def arm(self, sec):
        self._run(self.flat_fn()); self.m.arm(sec); self.arms.append(sec)

    def time_now(self):
        return self.flat_fn()
