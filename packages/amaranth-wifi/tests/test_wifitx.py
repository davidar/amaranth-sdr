"""WifiTx (wifitx.py) against its bit-exact model and against txmodel.py.

Three layers: (1) the integer model (golden_s20 / golden_s60) is within 1 LSB of round(txmodel.ofdm_frame x gain) at
every rate; (2) the gateware's 20 MS/s stream and 60 MS/s output equal the integer model sample for sample (Amaranth
pysim, both strobe periods); (3) the 60 MS/s output, shifted to Wi-Fi channel 1 by WifiTx's own NCO, decodes in
model.channelise + ofdmdemod to the same PSDU with a good FCS. Plus the ACK and beacon-timestamp paths, timing,
arming, cancel and underrun. About 2-3 minutes.
"""
import numpy as np
import pytest

from amaranth_wifi import model as m
from amaranth_wifi import ofdmdemod as od
from amaranth_wifi import txmodel as tm
from amaranth_wifi import wifitx as w
from amaranth_wifi.wifitx_sim import run_frame

GAIN = 64 * w.U * w.SCALE_DEFAULT / 2 ** w.SCALE_SHIFT
RA = "02:00:00:00:00:0a"
BSSID = "02:00:00:00:00:01"


def _psdu(rng, n):
    return tm.with_fcs(rng.integers(0, 256, n, dtype=np.uint8).tobytes())


def _check_exact(r, psdu, rate, seed, inc=None):
    assert r["status"] == w.ST_SENT and r["underruns"] == 0 and r["misalign"] == 0
    g20 = w.golden_s20(psdu, rate, seed)
    s20 = np.array(r["s20"])
    assert len(s20) == len(g20) == 400 + 80 * tm.n_sym(len(psdu), rate)
    assert np.array_equal(s20, g20)
    g60 = w.golden_s60(psdu, rate, seed, r["K"], inc=inc)
    o = np.array(r["out"])
    assert len(o) >= len(g60)
    assert np.array_equal(o[:len(g60)], g60) and not np.any(o[len(g60):])
    act = np.array(r["active"], bool)
    assert act[np.abs(o) > 0].all()                            # tx_active covers every non-zero output sample
    return o


# ------------------------------------------------------------------ (1) integer model vs txmodel
@pytest.mark.parametrize("rate", w.RATES)
def test_golden_within_1lsb_of_txmodel(rate):
    rng = np.random.default_rng(rate)
    for n in (1, 37, 300):
        psdu = _psdu(rng, n)
        seed = int(rng.integers(1, 128))
        g = w.golden_s20(psdu, rate, seed)
        f = tm.ofdm_frame(psdu, rate, scrambler_init=seed).astype(complex) * GAIN
        ref = np.round(f.real) + 1j * np.round(f.imag)
        assert len(g) == len(ref)
        assert np.max(np.abs(g.real - ref.real)) <= 1 and np.max(np.abs(g.imag - ref.imag)) <= 1
        if n == 300:
            rms = np.sqrt(np.mean(np.abs(g[400:]) ** 2) / 2)
            assert 470 < rms < 555                               # per-axis RMS ~512 codes


def test_interp_golden_matches_txmodel_to_60msps():
    """Integer x3 interpolator vs txmodel.to_60msps of the same 20 MS/s samples: within 1 LSB."""
    g20 = w.golden_s20(bytes(range(40)), 24, 0x33)
    y = w.interp3_golden(g20)[33:33 + 3 * len(g20)]
    ref = tm.to_60msps(g20.astype(complex))
    assert np.max(np.abs(y.real - np.round(ref.real))) <= 1 and np.max(np.abs(y.imag - np.round(ref.imag))) <= 1


def test_constants():
    assert w.SCALE_DEFAULT == 12853 and w.INTERP_HI[33] == 65536
    assert w.TSF_SYM_US == [52, 40, 36, 28, 28, 24, 24, 20]
    # pilot / data bin table = txmodel's subcarrier plan
    assert sum(1 for k, _ in w.BINS if k == 2) == 48 and sum(1 for k, _ in w.BINS if k == 1) == 4


# ------------------------------------------------------------------ (2) gateware vs integer model
@pytest.mark.parametrize("rate", w.RATES)
def test_gateware_exact_period1(rate):
    rng = np.random.default_rng(100 + rate)
    psdu = _psdu(rng, int(rng.integers(40, 90)))
    seed = int(rng.integers(1, 128))
    _check_exact(run_frame(psdu, rate=rate, period=1, seed=seed), psdu, rate, seed)


@pytest.mark.parametrize("rate", (6, 36))
def test_gateware_exact_period2(rate):
    rng = np.random.default_rng(200 + rate)
    psdu = _psdu(rng, 50)
    _check_exact(run_frame(psdu, rate=rate, period=2, seed=0x2A), psdu, rate, 0x2A)


def test_long_54m_frame_keeps_up_at_period1():
    """Worst throughput case: 54 Mbit/s with a 60 MHz clock (216 data bits per 240 clocks in stage A)."""
    rng = np.random.default_rng(7)
    psdu = _psdu(rng, 700)
    _check_exact(run_frame(psdu, rate=54, period=1, seed=0x55), psdu, 54, 0x55)


def test_shortest_psdu():
    psdu = b"\xa5"
    _check_exact(run_frame(psdu, rate=6, period=1, seed=1), psdu, 6, 1)


def test_free_running_seed_nonzero_and_reported():
    psdu = bytes(range(10))
    r = run_frame(psdu, rate=12, period=1, seed=0)
    assert 0 < r["seed"] < 128
    _check_exact(r, psdu, 12, r["seed"])


# ------------------------------------------------------------------ (3) decode of the 60 MS/s output
@pytest.mark.parametrize("rate", (6, 24, 54))
def test_60msps_output_decodes_on_channel1(rate):
    rng = np.random.default_rng(300 + rate)
    psdu = _psdu(rng, 80)
    inc = int(round(-17e6 / 60e6 * 2 ** 32)) & 0xFFFFFFFF
    r = run_frame(psdu, rate=rate, period=1, seed=0x47, nco_inc=inc)
    o = _check_exact(r, psdu, rate, 0x47, inc=inc)
    z = np.concatenate([np.zeros(600), o / 2048.0, np.zeros(900)])
    z = z + 1e-3 * (rng.standard_normal(len(z)) + 1j * rng.standard_normal(len(z)))
    f, got, ok = od.decode(m.channelise(z, -17e6))
    assert f.rate == rate and f.length == len(psdu) and ok and got == psdu


# ------------------------------------------------------------------ ACK and beacon fast paths
@pytest.mark.parametrize("dur", (0, 44))
def test_ack_path(dur):
    ra = tm.mac_addr(RA)
    r = run_frame(rate=54, ack=True, ra=ra, dur=dur, period=2, seed=0x19)    # rate is ignored for an ACK
    ack = tm.ack_frame(ra, dur)
    assert len(ack) == 14 and tm.fcs(ack[:10]) == ack[10:]
    o = _check_exact(r, ack, 6, 0x19)
    assert not r["byte_ready_clks"]                                          # no byte stream used
    # decodes (at baseband here) with the FCS computed in gateware
    z = np.concatenate([np.zeros(600), o / 2048.0, np.zeros(900)])
    f, got, ok = od.decode(m.channelise(z, 0.0))
    assert ok and got == ack


def test_generic_add_fcs():
    body = bytes(range(33))
    psdu = tm.with_fcs(body)
    r = run_frame(body, rate=18, length=len(psdu), add_fcs=True, period=1, seed=0x0F)
    _check_exact(r, psdu, 18, 0x0F)
    assert len(r["byte_ready_clks"]) == len(body)


@pytest.mark.parametrize("rate", (6, 54))
def test_beacon_timestamp_insertion(rate):
    tmpl = tm.beacon_frame(BSSID, "example-ap", 5, seq=9, timestamp_us=0)[:-4]    # no FCS; Timestamp = 0
    tsf, adj = 0x0123_4567_89AB_CDEF, -3
    ri = w.RATES.index(rate)
    r = run_frame(tmpl, rate=rate, length=len(tmpl) + 4, add_fcs=True, tsf_mode=True, tsf=tsf, tsf_adj=adj,
                  period=1, seed=0x3C)
    ts = w.tsf_value(tsf, ri, adj)
    psdu = tm.with_fcs(w.insert_tsf(tmpl, ts))
    o = _check_exact(r, psdu, rate, 0x3C)
    assert len(r["byte_ready_clks"]) == len(tmpl)                            # placeholders consumed too
    if rate == 6:
        fr = m.Receiver().run(np.concatenate([np.zeros(100), m.channelise(o / 2048.0, 0.0), np.zeros(3000)]))
        assert fr[0].fcs_ok and fr[0].header["timestamp_us"] == ts and fr[0].header["ssid"] == "example-ap"


# ------------------------------------------------------------------ timing, arming, cancel, underrun
def test_timed_start_and_latency():
    """Start exactly at now == T; the first frame-carrying output and x[0] at the documented strobe counts."""
    for period in (1, 2):
        T = 40
        psdu = bytes(range(4))
        r = run_frame(psdu, rate=6, period=period, at=T)
        assert r["status"] == w.ST_SENT
        assert r["start_clk"] == 1 + T * period                 # stb with now == T (bench: now counts strobes)
        o = np.array(r["out"])
        x0 = w.golden_s20(psdu, 6, 0x5D)[0]
        assert o[r["lat_x0"]] == x0 and not np.any(o[:3 * r["K"]])
        act = np.array(r["active"])
        assert act[3 * r["K"]] and not act[:3 * r["K"]].any()


def test_ack_go_to_first_sample_latency():
    """Immediate ACK: clocks from `arm` to the first tx_active output and to x[0] on o_i/o_q (reported in the notes)."""
    out = {}
    for period in (1, 2):
        r = run_frame(ack=True, ra=tm.mac_addr(RA), period=period, seed=0x19)
        go_to_start = r["start_clk"] - r["arm_clk"]
        first = r["first_active"] - r["arm_clk"]
        x0 = r["clk_of_out"][r["lat_x0"]] - r["arm_clk"]
        out[period] = (go_to_start, first, x0)
        assert go_to_start <= 6
        assert x0 == go_to_start + r["lat_x0"] * period + w.OUT_LAT
    assert out[1] == (6, 24, 57) and out[2] == (6, 30, 96)


def test_late_cancel_refused():
    r = run_frame(bytes(4), rate=6, period=1, at=3)              # T - now = 3 < MIN_LEAD
    assert r["status"] == w.ST_LATE and r["start_clk"] is None
    r = run_frame(bytes(4), rate=6, period=1, at=200, cancel_at=50)
    assert r["status"] == w.ST_CANCELLED and r["start_clk"] is None
    r = run_frame(bytes(4), rate=6, period=1, rearm_at=300)       # an arm during the frame is refused, frame intact
    assert r["statuses"] == [w.ST_REFUSED, w.ST_SENT]
    _check_exact(r, bytes(4), 6, 0x5D)


def test_byte_stream_underrun_reported():
    psdu = bytes(range(60))
    r = run_frame(psdu, rate=54, period=1, byte_gap=60)          # one byte per 61 clocks: far too slow for 54 Mbit/s
    assert r["status"] == w.ST_UNDERRUN and r["underruns"] > 0
