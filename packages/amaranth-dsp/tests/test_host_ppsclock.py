# SPDX-License-Identifier: MIT
"""host/ppsclock.py against its ModelBlock (PpsModel = PpsTime's rules, which test_ppstime.py checks against the
gateware clock by clock): the ppm estimate, UTC set from NMEA RMC (arm at the next edge, verify, arm again after a
wrong label), labels and VITA 49 fields, holdover and reacquisition, a glitch, absolute carrier offset."""
import calendar, os, sys, time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "host"))
import ppsclock as PC  # noqa: E402

FS = 60_000_000
U0 = calendar.timegm((2026, 12, 24, 9, 0, 0, 0, 0, 0))


def nmea(body):
    x = 0
    for ch in body.encode(): x ^= ch
    return "$%s*%02X" % (body, x)


def rmc(u, status="A"):
    tm = time.gmtime(u)
    return nmea("GNRMC,%02d%02d%02d.00,%s,0000.0000,N,00000.0000,E,0.0,,%02d%02d%02d,,,A" % (
        tm.tm_hour, tm.tm_min, tm.tm_sec, status, tm.tm_mday, tm.tm_mon, tm.tm_year % 100))


class World:
    """Host time t (s); the radio's sample counter runs at FS on the radio's own clock = host time here; the GPS second
    is FS (1 + ppm) samples. PPS edge k is UTC U0 + k. The RMC for edge k arrives rmc_lag s after it."""

    def __init__(self, ppm=-0.436, phase=12345, rmc_lag=0.35, **kw):
        self.t = 100.0; self.t0 = self.t; self.ppm = ppm; self.rmc_lag = rmc_lag
        self.pps = PC.ModelBlock(self.flat, FS, ppm=ppm, phase=phase, **kw)
        self.events = []
        self.cd = PC.PpsClock(self.pps.read, self.pps.arm, self.pps.time_now, FS, clock=lambda: self.t,
                              event=lambda kind, **f: self.events.append(f.get("change")))
        self.k_rmc = 0

    def flat(self): return int((self.t - self.t0) * FS)

    def edge_t(self, k): return self.t0 + self.pps.edge_flat(k) / FS

    def run(self, secs, step=0.05, rmc_on=True):
        end = self.t + secs
        while self.t < end:
            self.t += step
            while rmc_on and self.edge_t(self.k_rmc) + self.rmc_lag <= self.t:
                if self.k_rmc not in self.pps.missing:
                    self.cd.on_sentence(rmc(U0 + self.k_rmc), self.edge_t(self.k_rmc) + self.rmc_lag)
                self.k_rmc += 1
            self.cd.tick()


def test_rmc_parse():
    assert PC.rmc_utc(rmc(U0)) == U0
    assert PC.rmc_utc(rmc(U0, "V")) is None                                       # no fix
    assert PC.rmc_utc(nmea("GNRMC,235960.00,A,,,,,,,311226,,,A")) is None        # leap second: no POSIX name
    assert PC.rmc_utc(nmea("GNRMC,090000.50,A,,,,,,,241226,,,A")) is None         # not a whole second


def test_ppm_estimate_reproduces_minus_0_436():
    w = World(ppm=-0.436, rmc_lag=99)
    w.run(70, step=0.25, rmc_on=False)            # no NMEA: measure only
    st = w.cd.status()
    assert st["block"] and st["pps_present"] and st["measured"] and not st["utc_set"]
    assert st["ppm"] == pytest.approx(-0.436, abs=0.002)
    assert st["period"] in (59_999_973, 59_999_974)
    assert PC.own_offset(2440e6, st["ppm"]) == pytest.approx(-0.436e-6 * 2440e6, abs=5)     # about -1.06 kHz at 2.44 GHz


@pytest.mark.parametrize("ppm", [+1.7, -2.0, 0.0])
def test_ppm_other_offsets(ppm):
    w = World(ppm=ppm)
    w.run(40, step=0.25, rmc_on=False)
    assert w.cd.ppm() == pytest.approx(ppm, abs=0.002)


def test_utc_set_from_nmea_and_labels():
    w = World()
    w.run(8)
    st = w.cd.status()
    assert st["utc_set"] and st["verified"] and st["arms"] == 1 and st["mismatches"] == 0
    assert w.events.count("arm") == 1 and "verified" in w.events
    r = w.cd.reg
    k = round((r["edge_flat"] - w.pps.phase) / FS)
    assert r["edge_sec"] == U0 + k and r["edge_flat"] == w.pps.edge_flat(k)
    # labels: an edge sample is (U, 0); half a second later is (U, P/2); VITA 49 UTC + sample count
    ef = r["edge_flat"]
    assert w.cd.utc_of(ef)[:2] == (U0 + k, 0)
    assert w.cd.utc_of(ef + 30_000_000)[:2] == (U0 + k, 30_000_000)
    assert w.cd.vita_of(ef + 7) == (PC.TSI_UTC, PC.TSF_SAMPLES, U0 + k, 7)
    # one sample before the edge belongs to the previous second, at its exact length
    prev = w.cd.edges[-2]
    assert w.cd.utc_of(ef - 1)[:2] == (U0 + k - 1, ef - 1 - prev[0]) and w.cd.utc_of(ef - 1)[2]
    # the block's own label of "now" agrees with the host's label of the same instant
    assert (r["now_sec"], r["now_ticks"]) == w.cd.utc_of(ef + r["now_ticks"])[:2]
    assert "host_minus_radio_ms" in st and st["utc"].startswith("2026-12-24T09:00:0")


def test_flat_of_utc_inverts_utc_of():
    w = World()
    w.run(8)
    e = list(w.cd.edges)
    for ef, es, P, _t in e[:-1]:
        for flat in (ef, ef + 1, ef + P // 2, ef + P - 1):
            sec, ticks, exact = w.cd.utc_of(flat)
            assert exact and w.cd.flat_of_utc(sec, ticks) == flat
    es, ef, P = w.cd.utc_anchor()
    assert (ef, es, P) == e[-1][:3]
    assert w.cd.flat_of_utc(es + 2, 5) == ef + 2 * P + 5          # past the newest edge: its period


def test_vita_before_utc_is_the_sample_counter():
    w = World()
    w.run(3, rmc_on=False)
    assert w.cd.vita_of(123456) == (PC.TSI_OTHER, PC.TSF_SAMPLES, 0, 123456)


def test_wrong_label_is_armed_again():
    w = World()
    w.run(8)
    assert w.cd.verified
    w.pps.arm(U0 + 1000)                          # someone arms a wrong second
    w.run(6)
    st = w.cd.status()
    assert st["mismatches"] >= 1 and st["arms"] >= 2 and st["verified"]
    r = w.cd.reg
    assert r["edge_sec"] == U0 + round((r["edge_flat"] - w.pps.phase) / FS)


def test_holdover_and_reacquisition():
    w = World(missing=range(10, 14))
    w.run(9)
    assert w.cd.verified
    w.run(3.5)                                    # edges 10-12 missing: the flywheel
    st = w.cd.status()
    assert st["holdover"] and not st["pps_present"] and w.cd.reg["fly"] >= 2 and st["pps_age_s"] > 2.0
    w.run(4)
    st = w.cd.status()
    assert st["pps_present"] and not st["holdover"] and st["verified"]
    # a flywheel second lasts P (the last measurement), so the phase error at reacquisition is a few samples at most
    assert abs(w.cd.reg["reacq"]) <= 3
    r = w.cd.reg
    assert r["edge_sec"] == U0 + round((r["edge_flat"] - w.pps.phase) / FS)       # no second lost or doubled


def test_glitch_ignored():
    w = World(glitches=[12345 + 3 * FS + 20_000_000])
    w.run(6)
    assert w.cd.reg["glitches"] == 1 and w.cd.status()["pps_present"]


def test_no_block_and_a_failing_read():
    cd = PC.PpsClock(lambda: None, lambda sec: None, lambda: 0, FS)
    assert cd.status() == {"block": False}
    def boom(): raise OSError("link down")
    cd = PC.PpsClock(boom, lambda sec: None, lambda: 0, FS, clock=lambda: 5.0)
    cd.tick(); cd.tick()                           # never raises; the second call is inside POLL_S
    assert cd.errors == 1 and "link down" in cd.last_err


def test_abs_cfo():
    # a peer exactly on 2440 MHz, our clock 0.436 ppm slow: we measure it about 1064 Hz high
    ppm = -0.436
    meas = 2440e6 / (1 + ppm * 1e-6) - 2440e6
    assert meas == pytest.approx(1063.8, abs=0.5)
    assert PC.abs_cfo(meas, 2440e6, ppm) == pytest.approx(0.0, abs=1e-3)
    assert PC.own_offset(2440e6, ppm) == pytest.approx(-1063.8, abs=0.5)
