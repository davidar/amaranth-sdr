"""WifiCsi (wifirx.py) against the bit-exact model fixed.py.

Pysim is far too slow for whole frames (WifiCsi streams 2 clocks per 60 MS/s sample and a frame is ~10^5 clocks),
so the stream tests run the Verilated WifiCsi (amaranth_wifi/vcsi) with a short noise-floor configuration (blocks of
256, 8 of them) that detects within the first few thousand samples (docs/WIFI_NOTES.md "Gateware vs model" has the air-recording
comparison)."""
import os, shutil

import numpy as np
import pytest

from amaranth_wifi import fixed as fx
from amaranth_wifi.synth import synth, frames_spec

pytestmark = pytest.mark.filterwarnings("ignore:WifiCsi is deprecated:DeprecationWarning")

HAVE_VERILATOR = bool(shutil.which(os.environ.get("VERILATOR", "verilator")))
need_v = pytest.mark.skipif(not HAVE_VERILATOR, reason="needs Verilator")
CMD = 0x40


def model_words(i, q, inc=fx.inc_for(-17e6), chan=1, floor_k=fx.FLOOR_K, **gate):
    recs, _ = fx.receiver(i, q, inc, floor_k=floor_k, block=256, nblk=8, chan=chan, **gate)
    return fx.emitted_words(recs, chan=chan), recs


def gate_cmds(min_snr=fx.MIN_SNR_Q, lim_n=fx.LIM_N, lim_w=fx.LIM_W, max_cfo=fx.MAX_CFO_Q):
    return [(CMD << 24) | (4 << 20) | (min_snr & 0xFF), (CMD << 24) | (5 << 20) | (lim_w << 8) | lim_n,
            (CMD << 24) | (6 << 20) | (max_cfo & 0xFF)]


def records_only(words):
    return [w for w in words if (w >> 24) & 3 != 3]


def stream(seed, snr=25, clip=False, n=8, rates=(6, "ht", 9, 24, "he", 54, 6, 9), fc_off=-17e6):
    spec = frames_spec(n, seed=seed, rates=rates, lens=(20, 60))
    return synth(spec, pre=3000, gap=1200, seed=seed, snr=snr, clip=clip, fc_off=fc_off)


def test_decimate_is_decimfir_golden():
    """fixed.decimate (the receiver model) and amaranth_dsp.decimfir's golden model agree (they share the RTL)."""
    from amaranth_dsp.decimfir import decim_golden
    rng = np.random.default_rng(3)
    x = rng.integers(-32768, 32768, 3000)
    x[100:140] = 32767                                       # saturation
    a = fx.decimate(x)
    b = decim_golden(x, fx.DEC_H, 3, fx.DEC_SCALE, 16)
    assert np.array_equal(a, b[:len(a)])


@need_v
@pytest.mark.parametrize("seed,snr,clip,gate_off", [(5, 25, False, False), (2, 12, False, False), (3, 6, False, True),
                                                    (4, 25, True, False), (6, 3, False, True)])
def test_stream_bit_exact(seed, snr, clip, gate_off):
    """Reset values (record gate at 6 dB, limiter 16 per 2^20); the low-SNR streams with the gate off."""
    from amaranth_wifi.vcsi.run import run_array
    i, q = stream(seed, snr, clip)
    g = dict(min_snr=0, max_cfo=0) if gate_off else {}
    mw, recs = model_words(i, q, **g)
    gw, _ = run_array(np.stack([i, q], 1), block=256, nblk=8, tail=30000, cmds=gate_cmds(**g) if gate_off else ())
    assert gw == mw
    assert sum(r.sig_ok for r in recs) >= 6
    if gate_off:
        assert len(mw) == sum(len(fx.record_words(r)) for r in recs if r.sig_ok)


@need_v
def test_record_gate_limiter_and_status():
    """Field 4 (minimum SNR) set between the frames' SNRs, field 5 at one record per 2^14 samples: some frames are
    gated, some limited, the rest identical to the model; then the status record after 2^20 samples counts both."""
    from amaranth_wifi.vcsi.run import run_array
    i, q = stream(8, snr=9, n=10, rates=(6, 9, 24, 6, 54, 9, 12, 6, 9, 18))
    recs0, _ = fx.receiver(i, q, fx.inc_for(-17e6), block=256, nblk=8, chan=1, min_snr=0, lim_n=0)
    snrs = sorted(r.snr_q for r in recs0 if r.sig_ok)
    thr = snrs[len(snrs) // 2]
    g = dict(min_snr=thr, lim_n=1, lim_w=14)
    mw, recs = model_words(i, q, **g)
    gated = sum(r.drop == "gate" for r in recs); limited = sum(r.drop == "limit" for r in recs)
    assert gated >= 2 and limited >= 1 and len(mw) >= 58
    gw, _ = run_array(np.stack([i, q], 1), block=256, nblk=8, tail=3 * (1 << 20) + 30000, cmds=gate_cmds(**g))
    assert records_only(gw) == mw
    st = [w for w in gw if (w >> 24) & 3 == 3]
    assert len(st) == len(fx.STAT_NAMES)
    assert st == fx.status_words(dict(gated=gated, limited=limited, ovf=0, cand_drops=0, frames=len(recs),
                                      cfo_gated=0))


@need_v
def test_cfo_gate_and_status():
    """Field 6 (maximum |CFO|) set between the frames' CFOs (synth draws +-60 kHz): frames above it are stopped and
    counted as cfo_gated, except FCS-ok ones (6/9 Mbit/s) which always pass; the SNR half (min 2 dB) stops none of
    these 25 dB frames, so the counters stay disjoint. Then field 6 = 0 turns the CFO half off."""
    from amaranth_wifi.vcsi.run import run_array
    i, q = stream(12, snr=25, n=12, rates=(24, 6, 54, 18, 9, 36, 12, 48, 24, 6, 54, 18))
    recs0, _ = fx.receiver(i, q, fx.inc_for(-17e6), block=256, nblk=8, chan=1, min_snr=0, max_cfo=0, lim_n=0)
    sig = [r for r in recs0 if r.sig_ok]
    cfos = sorted(abs(r.cfo20) for r in sig)
    mx = max(1, (cfos[len(cfos) // 2] >> 7))                   # in 2.56 kHz units: about half the frames above it
    g = dict(min_snr=8, max_cfo=mx, lim_n=0)
    mw, recs = model_words(i, q, **g)
    cg = [r for r in recs if r.drop == "cfo"]
    assert len(cg) >= 2 and all(not r.fcs_ok and abs(r.cfo20) > mx << 7 for r in cg)
    assert sum(r.drop == "gate" for r in recs) == 0
    assert any(r.emit and r.fcs_ok and abs(r.cfo20) > mx << 7 for r in recs)     # FCS ok overrides the CFO half
    gw, _ = run_array(np.stack([i, q], 1), block=256, nblk=8, tail=3 * (1 << 20) + 30000, cmds=gate_cmds(**g))
    assert records_only(gw) == mw
    st = [w for w in gw if (w >> 24) & 3 == 3]
    assert st[-len(fx.STAT_NAMES):] == fx.status_words(dict(gated=0, limited=0, ovf=0, cand_drops=0,
                                                            frames=len(recs), cfo_gated=len(cg)))
    g0 = dict(g, max_cfo=0)
    mw0, recs0b = model_words(i, q, **g0)
    assert not any(r.drop for r in recs0b) and len(mw0) > len(mw)
    gw0, _ = run_array(np.stack([i, q], 1), block=256, nblk=8, tail=30000, cmds=gate_cmds(**g0))
    assert records_only(gw0) == mw0


@need_v
def test_retune_gate_label_and_disable():
    """Opcode 0x40: a channel 5 MHz higher (inc), the power gate K and the label; then the enable bit."""
    from amaranth_wifi.vcsi.run import run_array
    i, q = stream(7, fc_off=-12e6, n=4, rates=(6, 9, 6, 9))
    inc = fx.inc_for(-12e6)
    cmds = [(CMD << 24) | (0 << 20) | (inc & 0xFFFF), (CMD << 24) | (1 << 20) | (inc >> 16),
            (CMD << 24) | (2 << 20) | 40, (CMD << 24) | (3 << 20) | (5 << 1) | 1]
    mw, recs = model_words(i, q, inc=inc, chan=5, floor_k=40)
    assert len(recs) >= 4
    gw, _ = run_array(np.stack([i, q], 1), block=256, nblk=8, tail=30000, cmds=cmds)
    assert gw == mw
    off = [(CMD << 24) | (3 << 20) | 0]
    gw, _ = run_array(np.stack([i, q], 1), block=256, nblk=8, tail=30000, cmds=off)
    assert gw == []


@need_v
def test_debug_values_match_model():
    """Intermediate values on the debug port (timing, CFO, SNR, per-symbol phase and slope) equal fixed.py's."""
    from amaranth_wifi.vcsi.run import run_array
    from amaranth_wifi import wifiproc as P
    i, q = stream(5, n=3, rates=(6, 9, 6))
    inc = fx.inc_for(-17e6)
    mi, mq = fx.mix(i, q, inc)
    yr, yi = fx.decimate(mi), fx.decimate(mq)
    det, cands = fx.detector(yr, yi, fx.FLOOR_K, 256, 8)
    proc = fx.Processor(yr, yi, fx.rails(i, q)[:len(yr)], 1)
    recs, busy = [], None
    for t, cr, ci in cands:
        if busy is not None and t < busy:
            continue
        r = proc.process(t, cr, ci)
        if r is None:
            continue
        busy = r.end if r.sig_ok else t + 320
        recs.append(r)
    _, dbg = run_array(np.stack([i, q], 1), block=256, nblk=8, debug=True, tail=30000)

    def get(code):                     # a state that shows a value for several clocks counts once
        out, prev = [], None
        for clk, c, v in dbg:
            if c == code:
                if prev != clk - 1:
                    out.append(int(v))
                prev = clk
        return out
    assert get(P.DBG_I1) == [r.i1 for r in recs]
    assert get(P.DBG_INC) == [fx.s32(r.inc) for r in recs]
    assert get(P.DBG_SNR) == [r.snr_q for r in recs]
    assert get(P.DBG_MEAN) == [r.mean_log for r in recs]
    assert get(P.DBG_PH) == [v for n, v in proc.trace if n == "ph"]
    slopes = [v for n, v in proc.trace if n == "slope"]
    assert [s for s in get(P.DBG_SLOPE) if s != 0] == [s for s in slopes if s != 0]


@need_v
def test_interferer_false_records_and_gate():
    """BLE 37/38 and 802.15.4 bursts in noise (interf.py, rates raised so 0.15 s is enough) pass the
    STF detector and L-SIG parity as seen on hardware at night: with the gate off the gateware sends the
    same low-SNR false records as the model, word for word; with the CFO half alone (reset 125 kHz) it sends the
    same subset as the model; with the reset gate (6 dB and 125 kHz) it sends none."""
    from amaranth_wifi.vcsi.run import run_array
    from amaranth_wifi.interf import stream as istream
    i, q = istream(int(0.15 * 60e6) // 3 * 3, seed=11, ble_rate=200, thread_rate=30)
    iq = np.stack([i, q], 1)
    mw, recs = model_words(i, q, min_snr=0, max_cfo=0)
    false = [r for r in recs if r.sig_ok]
    assert len(false) >= 4 and all(r.snr_q < 0 and not r.fcs_ok for r in false)
    gw, _ = run_array(iq, block=256, nblk=8, tail=30000, cmds=gate_cmds(min_snr=0, max_cfo=0))
    assert records_only(gw) == mw                      # 0.15 s: status records every 52.4 ms in between
    mwc, recsc = model_words(i, q, min_snr=0)
    ncfo = sum(r.drop == "cfo" for r in recsc)
    assert ncfo >= 1 and len(mwc) < len(mw)
    gwc, _ = run_array(iq, block=256, nblk=8, tail=3 * (1 << 20) + 30000, cmds=gate_cmds(min_snr=0))
    assert records_only(gwc) == mwc
    st = [w for w in gwc if (w >> 24) & 3 == 3]
    assert (st[-1] & 0xFFFF) == ncfo and (st[-1] >> 21) & 7 == 5
    mw6, _ = model_words(i, q)
    gw6, _ = run_array(iq, block=256, nblk=8, tail=30000)
    assert mw6 == [] and records_only(gw6) == []
