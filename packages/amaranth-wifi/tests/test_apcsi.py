"""Channel-state reports of the AP receiver (WifiApRx(csi=True), apcsi.py): the model (aprx_fixed.csi_words)
against the CSI receiver's model (fixed.py) on the same samples, and the RTL against the model word for word.

The RTL tests drive the Verilated WifiApRx(csi=True) (amaranth_wifi/vaprx, built with --csi) with the short noise
floor of test_aprx.py and are marked slow. See APRX_NOTES.md "Channel-state reports"."""
import os, shutil

import numpy as np
import pytest

from amaranth_wifi import fixed as fx
from amaranth_wifi import aprx_fixed as ax
from amaranth_wifi import aprx_sim as sim
from amaranth_wifi import apcsicmp as cmpm
from amaranth_wifi import synth

HAVE_VERILATOR = bool(shutil.which(os.environ.get("VERILATOR", "verilator")))
need_v = pytest.mark.skipif(not HAVE_VERILATOR, reason="needs Verilator")
# WifiApRx(csi=True) without ap_ports starts with the access point's candidate gate (6 dB, 125.44 kHz)
CFG = ax.Cfg(block=1024, nblk=6, gate_snr=ax.AP_GATE_SNR_Q, gate_cfo=ax.AP_GATE_CFO_Q)
RATES = (6, 9, 12, 18, 24, 36, 48, 54)


def records(words):
    """Split report words into records (kind 0 .. kind 2), status words dropped."""
    out, cur = [], None
    for w in words:
        k = (w >> 24) & 3
        if k == 3:
            continue
        if k == 0:
            cur = [w]
        elif cur is not None:
            cur.append(w)
            if k == 2:
                out.append(cur); cur = None
    return out


def mixed_stream(snr=30, seed=1, ppm=20):
    rng = np.random.default_rng(seed)
    frames = [(sim.rand_psdu(rng, 60), r, ppm) for r in RATES]
    frames += [(synth.tx_ht(40, seed=1), 6, -10), (sim.rand_psdu(rng, 14), 6, 3), (sim.rand_psdu(rng, 300), 54, -5)]
    i, q, _ = sim.stream(frames, snr_db=snr, seed=seed)
    return frames, i, q


# ------------------------------------------------------------------------------------------------ model
def test_csi_record_layout():
    """Every frame whose L-SIG passed gives one record in the CSI receiver's format: 58 words, or 66 with PSDU bytes
    0-23 for FCS-good frames at any rate; HT frames are format 1 with word 3 = 0 and no bytes."""
    frames, i, q = mixed_stream()
    out, _ = ax.receiver(i, q, CFG)
    sel = ax.csi_select(out)
    assert len(sel) == len(frames) and all(r.emit for r in sel)
    recs = records(ax.csi_words(out, chan=1))
    assert len(recs) == len(frames)
    for rec, r, f in zip(recs, sel, frames):
        assert all(w >> 26 == fx.SRC_WIFI for w in rec)
        pl = [w & 0xFFFFFF for w in rec]
        assert len(rec) == (66 if r.fcs_ok else 58)
        assert pl[0] == (3 * r.t_ltf) & 0xFFFFFF
        assert (pl[2] >> 6) & 3 == (1 if r.fmt == "ht" else 0) and pl[2] & 7 == 1 and pl[2] >> 5 & 1
        assert pl[3] == 0
        assert (pl[4] >> 16) & 15 == 2 and pl[4] >> 20 == r.csi_exp
        h = np.array([[v >> 12, v & 0xFFF] for v in pl[5:57]])
        h = np.where(h >= 2048, h - 4096, h)
        assert np.array_equal(h, r.H >> r.csi_exp)
        assert np.abs(h).max() >= 1024                       # the exponent keeps the largest value in the top bit
        eof = pl[-1]
        assert eof >> 23 & 1 == r.fcs_ok and eof >> 22 & 1 == (len(rec) == 66)
        if r.fcs_ok:
            b = bytes(x for v in pl[57:65] for x in (v & 0xFF, v >> 8 & 0xFF, v >> 16))
            assert b == bytes(f[0][:24]).ljust(24, b"\0")
            assert eof & 0xFFFF == len(f[0])
    assert [r.fmt for r in sel].count("ht") == 1
    assert sum(r.fcs_ok for r in sel) == len(frames) - 1


def test_csi_gate_and_limiter_model():
    """fixed.py's record gate and rate limiter on the AP receiver's frames: the SNR half, the CFO half (FCS ok
    always passes), the limiter by t_ltf window."""
    frames, i, q = mixed_stream(snr=10, seed=4)
    out, _ = ax.receiver(i, q, CFG)
    snrs = sorted(r.snr_q for r in out if r.emit)
    thr = snrs[len(snrs) // 2]
    sel = ax.csi_select(out, min_snr=thr, max_cfo=0, lim_n=0)
    for r in sel:
        assert r.emit == (r.fcs_ok or (r.length >= fx.MIN_LEN and r.snr_q >= thr))
    lim = ax.csi_select(out, min_snr=0, max_cfo=0, lim_n=1, lim_w=14)
    wins = [r.t_ltf >> 14 for r in lim if r.emit]
    assert len(wins) == len(set(wins)) and sum(r.drop == "limit" for r in lim) >= 1


@pytest.mark.parametrize("snr", (25, 12))
def test_csi_against_csi_receiver(snr):
    """The same frames as the CSI receiver (fixed.receiver), L-SIG identical, t_ltf one sample earlier (BACKOFF 4
    against 3), SNR within 0.75 dB, CFO within 40 Hz, and H, once that sample's linear phase and the common phase are
    removed, within -30 dB NMSE of the CSI receiver's (median below -38 dB): the residual is the estimate's own
    noise over the one sample the windows do not share."""
    S = cmpm.synthetic((snr,), n=18)[snr]
    assert S["matched"] == S["csi_records"] == S["ap_records"] >= 12
    assert S["offset"] == [-1]
    assert S["lsig_identical"] == S["clip_identical"] == S["fmt_identical"] == S["matched"]
    assert S["snr_worst"] <= 0.75 and S["cfo_worst"] <= 40 and S["mean_log_worst"] <= 4
    assert S["aligned_worst"] < -30 and S["aligned_median"] < -38
    assert S["fcs_csi_only"] == 0 and S["psdu_equal"] == S["fcs_both"]


# ------------------------------------------------------------------------------------------------ RTL
def rtl(i, q, cmds=(), tail=20000, csi_hold=0, events=False):
    from amaranth_wifi.vaprx.run import run_array, last_csi
    w, ev, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, cmds=cmds, tail=tail, csi=True,
                         csi_hold=csi_hold)
    return (w, last_csi(), ev) if events else (w, last_csi())


def csi_cmd(field, value):
    return (ax.CSI_OPCODE << 24) | (field << 20) | (value & 0xFFFFF)


@pytest.mark.slow
@need_v
@pytest.mark.parametrize("snr,seed,ppm", ((30, 1, 20), (10, 2, -25)))
def test_rtl_csi_matches_model(snr, seed, ppm):
    """All eight rates, an HT frame, an ACK-length frame and a 300-byte 54 Mbit/s frame: the report words equal
    aprx_fixed.csi_words; the receiver's own source-52 words and its rx_end strobes (clock, flags, end stamp) are
    those of the receiver built without reports (the gate set to the same values by command), to the clock."""
    from amaranth_wifi.vaprx.run import run_array
    frames, i, q = mixed_stream(snr, seed, ppm)
    out, _ = ax.receiver(i, q, CFG)
    w, cw, ev = rtl(i, q, events=True)
    mw = ax.csi_words(out, chan=1)
    assert len(records(mw)) >= 8
    assert [x for x in cw if (x >> 24) & 3 != 3] == mw
    assert [x for x in w if (x >> 24) & 3 != 3] == ax.emitted_words(out)
    gate = [(ax.CMD_AP << 24) | (11 << 20) | ax.AP_GATE_SNR_Q, (ax.CMD_AP << 24) | (12 << 20) | ax.AP_GATE_CFO_Q]
    w0, ev0, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, cmds=gate, tail=20000)
    assert w0 == w and np.array_equal(ev0[:, 0] - len(gate), ev[:, 0]) and np.array_equal(ev0[:, 1:], ev[:, 1:])


@pytest.mark.slow
@need_v
def test_rtl_csi_gate_limiter_and_status():
    """Field 4 between the frames' SNRs, field 5 at one record per 2^14 samples, field 6 between their CFOs, label
    5: records identical to the model; after 2^20 samples the status record counts gated, limited and cfo_gated
    frames, the L-SIG decodes, and nothing lost."""
    frames, i, q = mixed_stream(snr=10, seed=4)
    out, _ = ax.receiver(i, q, CFG)
    ok = [r for r in out if r.emit]
    thr = sorted(r.snr_q for r in ok)[len(ok) // 3]
    mx = max(1, sorted(abs(r.cfo20) for r in ok)[len(ok) // 2] >> 7)
    g = dict(min_snr=thr, max_cfo=mx, lim_n=1, lim_w=14)
    sel = ax.csi_select(out, **g)
    drops = {d: sum(r.drop == d for r in sel) for d in ("gate", "cfo", "limit")}
    assert drops["gate"] >= 1 and drops["limit"] >= 1
    cmds = [csi_cmd(4, thr & 0xFF), csi_cmd(5, (14 << 8) | 1), csi_cmd(6, mx), csi_cmd(3, (5 << 1) | 1)]
    _, cw = rtl(i, q, cmds, tail=3 * (1 << 20) + 30000)
    assert [x for x in cw if (x >> 24) & 3 != 3] == ax.csi_words(out, chan=5, **g)
    st = [x for x in cw if (x >> 24) & 3 == 3]
    assert st == ax.csi_status_words(dict(gated=drops["gate"], limited=drops["limit"], cfo_gated=drops["cfo"],
                                          frames=len(ok), ovf=0, cand_drops=0, full=0))


@pytest.mark.slow
@need_v
def test_rtl_csi_full_fifo_and_enable():
    """A consumer that stalls: the report FIFO (512 words) keeps the first records whole, later ones are dropped
    and counted (status index 6) and the receiver's own words are unaffected. Then field 3 enable = 0 holds the
    whole receiver (no reports, no frame words), as the CSI receiver's enable did."""
    rng = np.random.default_rng(8)
    frames = [(sim.rand_psdu(rng, 40), (6, 24, 54, 12)[k % 4], 10) for k in range(12)]
    i, q, _ = sim.stream(frames, snr_db=30, seed=8)
    out, _ = ax.receiver(i, q, CFG)
    mw = records(ax.csi_words(out, chan=1))
    assert len(mw) == 12
    w, cw = rtl(i, q, csi_hold=2 * len(i), tail=3 * (1 << 20) + 30000)
    got = records(cw)
    kept, level = 0, 0
    for r in mw:                                             # a record starts only with room for 66 words
        if level > 512 - ax.CSI_MAX_WORDS:
            break
        level += len(r); kept += 1
    assert got == mw[:kept] and 0 < kept < 12
    st = [x for x in cw if (x >> 24) & 3 == 3]
    assert st[-1] == ax.csi_status_words(dict(frames=12, full=12 - kept))[-1]
    assert [x for x in w if (x >> 24) & 3 != 3] == ax.emitted_words(out)
    w0, cw0 = rtl(i, q, [csi_cmd(3, 0)])
    assert cw0 == [] and w0 == []



def test_wifiap_csi_elaborates():
    """WifiAp(csi=True) carries the reports' configuration through to its receiver and has them on its stream."""
    from amaranth.back import rtlil
    from amaranth_wifi.ap import WifiAp
    ap = WifiAp(csi=True, csi_en_reset=0)
    il = rtlil.convert(ap, name="top")
    assert ap.rx.csi and ap.rx.ap_ports and ap.rx.csi_en_reset == 0 and "csi_word" in il


def test_wificsi_deprecated():
    """WifiCsi warns: superseded by WifiApRx(csi=True), removal in 0.2.0."""
    from amaranth_wifi.wifirx import WifiCsi
    with pytest.warns(DeprecationWarning, match="WifiApRx\\(csi=True\\)"):
        WifiCsi()


@pytest.mark.slow
@need_v
@pytest.mark.parametrize("rotator,cap", (("mult", 54), ("mult", 24)))
def test_rtl_csi_with_build_options(rotator, cap):
    """WifiApRx(csi=True) with the resource trades (APRX_NOTES "Build options"): report words and source-52 words
    equal the model with the same options; a frame above max_rate still gets its report (L-SIG, H, no PSDU)."""
    from amaranth_wifi.vaprx.run import run_array, last_csi
    frames, i, q = mixed_stream(30, 7, 15)
    cfg = ax.Cfg(block=CFG.block, nblk=CFG.nblk, gate_snr=CFG.gate_snr, gate_cfo=CFG.gate_cfo, rotator=rotator,
                 max_rate=cap)
    out, _ = ax.receiver(i, q, cfg)
    assert sum(r.over_cap for r in out) == sum(r.rate > cap for r in out if r.emit)
    w, ev, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, tail=20000, csi=True, rotator=rotator,
                         max_rate=cap)
    mw = ax.csi_words(out, chan=1)
    assert len(records(mw)) >= 8
    assert [x for x in last_csi() if (x >> 24) & 3 != 3] == mw
    assert [x for x in w if (x >> 24) & 3 != 3] == ax.emitted_words(out)


# ------------------------------------------------------------------------------------------------ HT-SIG (htsig=True)
HCFG = ax.Cfg(block=CFG.block, nblk=CFG.nblk, gate_snr=CFG.gate_snr, gate_cfo=CFG.gate_cfo, htsig=True)


def ht_stream(snr=30, seed=3):
    """Legacy frames around three HT-mixed starts (synth.tx_ht: MCS, HT LENGTH and short GI known). Their L-SIG
    LENGTHs are short: the receiver stays busy for the air time L-SIG names, longer than tx_ht's few symbols."""
    rng = np.random.default_rng(seed)
    frames = [(sim.rand_psdu(rng, 60), 6, 20), (synth.tx_ht(40, mcs=5, seed=1), 6, -10),
              (sim.rand_psdu(rng, 100), 24, 5), (synth.tx_ht(20, mcs=3, seed=2), 6, 10),
              (synth.tx_ht(14, mcs=0, seed=5), 6, -20), (sim.rand_psdu(rng, 30), 54, -5)]
    i, q, _ = sim.stream(frames, snr_db=snr, seed=seed)
    return frames, i, q


def tx_ht_fields(mcs, seed):
    """What synth.tx_ht(..., mcs, seed) puts in HT-SIG."""
    hl = int(np.random.default_rng(seed).integers(100, 2000))
    return {"mcs": mcs, "cbw40": 0, "length": hl, "smoothing": 1, "not_sounding": 1, "aggregation": 0, "stbc": 0,
            "fec": 0, "sgi": seed & 1, "ness": 0, "crc_ok": True}


def test_htsig_fields_and_crc():
    """htsig_fields on bits built from the standard's layout: every field, and the CRC-8 failing on any flipped bit
    of 0-41."""
    from amaranth_wifi import model as fm
    s1 = [(5 >> i) & 1 for i in range(7)] + [1] + [(1234 >> i) & 1 for i in range(16)]
    s2 = [0, 1, 1, 1, 0, 1, 1, 0, 1, 0]                  # smoothing 0, not sounding 1, aggregation 1, STBC 2, LDPC, Ness 1
    bits = np.array(s1 + s2 + list(fm.crc8_htsig(np.array(s1 + s2, np.uint8))) + [0] * 6, np.uint8)
    h = ax.htsig_fields(bits)
    assert {k: v for k, v in h.items() if k != "bits"} == {
        "mcs": 5, "cbw40": 1, "length": 1234, "smoothing": 0, "not_sounding": 1, "aggregation": 1, "stbc": 2,
        "fec": 1, "sgi": 0, "ness": 1, "crc_ok": True}
    assert ax.htsig_word(h) == (5 << 17) | (1 << 16) | (2 << 14) | (1 << 12) | (1 << 11) | (1 << 10) | (1 << 9) | (1 << 6)
    for k in range(42):
        b = bits.copy(); b[k] ^= 1
        assert not ax.htsig_fields(b)["crc_ok"]


@pytest.mark.parametrize("snr", (30, 10))
def test_htsig_model(snr):
    """Cfg(htsig=True): every HT start decodes to the fields synth.tx_ht sent with a good CRC; the report's word 3 is
    htsig_word and the EOF counts HT LENGTH; every other word (and every legacy record) is the htsig=False one."""
    frames, i, q = ht_stream(snr)
    out0, _ = ax.receiver(i, q, CFG)
    out1, _ = ax.receiver(i, q, HCFG)
    ht = [r for r in out1 if r.emit and r.ht]
    assert len(ht) == 3
    for r, (mcs, seed) in zip(ht, ((5, 1), (3, 2), (0, 5))):
        assert {k: v for k, v in r.ht_sig.items() if k != "bits"} == tx_ht_fields(mcs, seed)
    assert all(r.ht_sig is None for r in out1 if not r.ht)
    r0, r1 = records(ax.csi_words(out0, chan=1)), records(ax.csi_words(out1, chan=1))
    assert len(r0) == len(r1) == len(frames)
    k = 0
    for a, b, r in zip(r0, r1, ax.csi_select(out1)):
        if r.fmt == "ht":
            h = ht[k]; k += 1
            assert a[3] & 0xFFFFFF == 0 and b[3] & 0xFFFFFF == ax.htsig_word(h.ht_sig)
            assert a[-1] & 0xFFFF == 0 and b[-1] & 0xFFFF == h.ht_sig["length"]
            assert a[:3] + a[4:-1] == b[:3] + b[4:-1]
        else:
            assert a == b
    assert ax.emitted_words(out0) == ax.emitted_words(out1)


def test_htsig_needs_csi_and_default_is_off():
    from amaranth_wifi.aprx import WifiApRx
    from amaranth_wifi.ap import WifiAp
    with pytest.raises(AssertionError):
        WifiApRx(htsig=True)
    with pytest.raises(AssertionError):
        WifiAp(rx_htsig=True)
    assert WifiApRx(csi=True).htsig is False and ax.Cfg().htsig is False


@pytest.mark.slow
@need_v
@pytest.mark.parametrize("snr,seed", ((30, 3), (10, 4)))
def test_rtl_htsig_matches_model(snr, seed):
    """WifiApRx(csi=True, htsig=True): report words (word 3 = the HT-SIG fields, EOF byte count = HT LENGTH) and
    source-52 words equal the model with Cfg(htsig=True)."""
    from amaranth_wifi.vaprx.run import run_array, last_csi
    frames, i, q = ht_stream(snr, seed)
    out, _ = ax.receiver(i, q, HCFG)
    assert sum(1 for r in out if r.emit and r.ht and r.ht_sig["crc_ok"]) == 3
    w, ev, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, tail=20000, csi=True, htsig=True)
    mw = ax.csi_words(out, chan=1)
    assert [x for x in last_csi() if (x >> 24) & 3 != 3] == mw
    assert [x for x in w if (x >> 24) & 3 != 3] == ax.emitted_words(out)
