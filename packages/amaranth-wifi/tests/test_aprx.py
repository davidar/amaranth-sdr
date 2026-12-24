"""AP receive path: the bit-exact model (aprx_fixed.py) and the RTL (aprx.py) against it word for word.

Fast tests run the model only. The RTL tests drive the Verilated WifiApRx (amaranth_wifi/vaprx; a short noise floor
of 6 blocks of 1024 so synthetic streams detect after a few thousand samples) and are marked slow: the first one
builds the simulator (~3 min). See APRX_NOTES.md."""
import os, shutil

import numpy as np
import pytest

from amaranth_wifi import aprx_fixed as ax
from amaranth_wifi import aprx_sim as sim
from amaranth_wifi import synth

HAVE_VERILATOR = bool(shutil.which(os.environ.get("VERILATOR", "verilator")))
need_v = pytest.mark.skipif(not HAVE_VERILATOR, reason="needs Verilator")
RATES = (6, 9, 12, 18, 24, 36, 48, 54)
CFG = ax.Cfg(block=1024, nblk=6)


def run_model(frames, snr=30, seed=1, cfg=CFG, **kw):
    i, q, st = sim.stream(frames, snr_db=snr, seed=seed, **kw)
    out, _ = ax.receiver(i, q, cfg)
    return i, q, out


# ------------------------------------------------------------------------------------------------ model
def test_viterbi_fast_equals_golden():
    from amaranth_dsp.viterbi import viterbi_golden
    rng = np.random.default_rng(5)
    for n, term in ((48, True), (300, False), (700, True)):
        soft = rng.integers(-40, 40, 2 * n)
        want = viterbi_golden(list(soft), term, 16, 4096, ax.VIT_W, ax.VIT_L)
        assert ax.viterbi(soft, term) == list(want)


def test_depuncture_patterns():
    s = np.arange(1, 13)
    assert ax.depuncture(s, (1, 2)).tolist() == s.tolist()
    assert ax.depuncture(s, (2, 3)).tolist() == [1, 2, 3, 0, 4, 5, 6, 0, 7, 8, 9, 0, 10, 11, 12, 0]
    assert ax.depuncture(s, (3, 4)).tolist() == [1, 2, 3, 0, 0, 4, 5, 6, 7, 0, 0, 8, 9, 10, 11, 0, 0, 12]


@pytest.mark.parametrize("ppm", (-25, 25))
def test_model_all_rates(ppm):
    rng = np.random.default_rng(ppm + 100)
    frames = [(sim.rand_psdu(rng, 120), r, ppm) for r in RATES]
    _, _, out = run_model(frames, snr=30)
    ok = [r for r in out if r.status == "ok"]
    assert [r.rate for r in ok] == list(RATES)
    assert all(r.fcs_ok for r in ok)
    assert [bytes(r.psdu) for r in ok] == [f[0] for f in frames]
    for r in ok:                                     # fine CFO estimate: within 2 kHz of the truth
        assert abs(ax.cfo_hz(r) - ppm * 1e-6 * sim.FC) < 2e3


GATE_FRAMES_PPM = (10, 60, -15, -60, 5)           # +-60 ppm at 2412 MHz = +-145 kHz: beyond the 125.44 kHz CFO gate


def gate_stream(snr=30, seed=21):
    rng = np.random.default_rng(seed)
    frames = [(sim.rand_psdu(rng, 150), (24, 6, 54, 12, 36)[k], p) for k, p in enumerate(GATE_FRAMES_PPM)]
    return frames, sim.stream(frames, snr_db=snr, seed=seed)


def test_model_candidate_gate():
    frames, (i, q, _) = gate_stream()
    off, _ = ax.receiver(i, q, CFG)
    assert [r.status for r in off] == ["ok"] * 5 and all(r.fcs_ok for r in off)
    cfg = ax.Cfg(block=CFG.block, nblk=CFG.nblk, gate_snr=ax.AP_GATE_SNR_Q, gate_cfo=ax.AP_GATE_CFO_Q)
    on, _ = ax.receiver(i, q, cfg)
    assert [r.status for r in on] == ["ok", "cfo_gated", "ok", "cfo_gated", "ok"]
    assert [bytes(r.psdu) for r in on if r.emit] == [frames[k][0] for k in (0, 2, 4)]
    assert all(r.busy == r.t + 400 for r in on if not r.emit)
    # the SNR half: a 15 dB minimum against 8 dB frames (LTF estimate ~10 dB) gates them all; a negative minimum works
    _, (i8, q8, _) = gate_stream(snr=8, seed=22)
    lo = ax.receiver(i8, q8, ax.Cfg(block=CFG.block, nblk=CFG.nblk, gate_snr=60))[0]
    assert lo and all(r.status == "snr_gated" for r in lo)
    neg = ax.receiver(i, q, ax.Cfg(block=CFG.block, nblk=CFG.nblk, gate_snr=-8 & 0xFF))[0]
    assert [r.status for r in neg] == ["ok"] * 5


def test_status_words_banks():
    c = {n: k + 1 for k, n in enumerate(ax.STAT_NAMES)}
    w = ax.status_words(c)
    assert len(w) == 10
    assert [ax.status_index(x & 0xFFFFFF) for x in w] == list(range(10))
    assert [(x >> 21) & 7 for x in w[:8]] == list(range(8)) and all(not x >> 20 & 1 for x in w[:8])
    assert all(x >> 20 & 1 for x in w[8:])
    assert [x & 0xFFFF for x in w] == list(range(1, 11))


def test_model_ht_detected_and_skipped():
    rng = np.random.default_rng(3)
    frames = [(sim.rand_psdu(rng, 80), 24, 10), (synth.tx_ht(40, seed=1), 6, -10),
              (synth.tx_ht(30, seed=2, nextra=6), 6, 5), (sim.rand_psdu(rng, 80), 6, 0)]
    _, _, out = run_model(frames, snr=25)
    assert [(r.rate, bool(r.ht), r.fcs_ok) for r in out] == [(24, False, True), (6, True, False),
                                                           (6, True, False), (6, False, True)]
    assert [r.length for r in out[1:3]] == [40, 30]


def test_mac_rules():
    from amaranth_wifi import txmodel as t
    us = bytes.fromhex("020000000002")
    data = t.with_fcs(bytes([0x08, 0x01, 0, 0]) + us + bytes(6) + bytes(6) + bytes(2) + b"x" * 8)
    bcast = t.with_fcs(bytes([0x80, 0, 0, 0]) + b"\xff" * 6 + bytes(12) + bytes(2) + b"y" * 8)
    addrs = [us]
    to_us, match, group, ack, ra = ax.mac_rules(data, True, addrs)
    assert to_us and ack and not group and match == 0
    to_us, match, group, ack, ra = ax.mac_rules(bcast, True, addrs)
    assert group and not ack and not to_us
    assert not ax.mac_rules(data, False, addrs)[3]
    qos_noack = t.with_fcs(bytes([0x88, 0x01, 0, 0]) + us + bytes(14) + bytes([0x20, 0]) + b"z" * 4)
    assert ax.mac_rules(qos_noack, True, addrs)[0] and not ax.mac_rules(qos_noack, True, addrs)[3]


def test_word_layout():
    rng = np.random.default_rng(7)
    _, _, out = run_model([(sim.rand_psdu(rng, 50), 12, 0)], snr=30)
    w = ax.emitted_words(out)
    assert all(x >> 26 == ax.SRC_AP for x in w)
    kinds = [(x >> 24) & 3 for x in w]
    assert kinds[0] == 0 and kinds[-1] == 2 and set(kinds[1:-1]) == {1}
    eof = w[-1] & 0xFFFFFF
    assert eof & 0xFFF == 50 and eof >> 23 & 1          # nbytes, fcs_ok
    assert (w[1] >> 20) & 15 == 0b0101                  # 12 Mbit/s RATE nibble (R1..R4 = 0101)


# ------------------------------------------------------------------------------------------------ RTL
def rtl_words(i, q, cmds=()):
    from amaranth_wifi.vaprx.run import run_array
    w, ev, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, cmds=cmds)
    return [x for x in w if (x >> 24) & 3 != 3], ev


@pytest.mark.slow
@need_v
@pytest.mark.parametrize("snr,seed,ppm", ((30, 1, 20), (12, 2, -25), (8, 3, 25)))
def test_rtl_matches_model_all_rates(snr, seed, ppm):
    rng = np.random.default_rng(seed)
    frames = [(sim.rand_psdu(rng, 200), r, ppm * (-1) ** k) for k, r in enumerate(RATES)]
    i, q, out = run_model(frames, snr=snr, seed=seed)
    w, ev = rtl_words(i, q)
    assert w == ax.emitted_words(out)
    assert len(ev) == sum(r.status == "ok" and not r.ht for r in out)
    assert [bool(e[1] & 1) for e in ev] == [r.fcs_ok for r in out if r.status == "ok" and not r.ht]


@pytest.mark.slow
@need_v
def test_rtl_ht_and_long_frame():
    rng = np.random.default_rng(11)
    frames = [(synth.tx_ht(40, seed=1), 6, -10), (sim.rand_psdu(rng, 1500), 54, 25),
              (synth.tx_ht(30, seed=2, nextra=6), 6, 5), (sim.rand_psdu(rng, 400), 6, -25)]
    i, q, out = run_model(frames, snr=25, seed=4)
    assert [bool(r.ht) for r in out] == [True, False, True, False]
    w, _ = rtl_words(i, q)
    assert w == ax.emitted_words(out)


def addr_cmds(slot, a):
    a = bytes(a)
    w = lambda f, v: (ax.CMD_AP << 24) | (f << 20) | v
    return [w(7, a[0] | (a[1] << 8)), w(8, a[2] | (a[3] << 8)), w(9, (slot << 18) | (1 << 16) | a[4] | (a[5] << 8))]


@pytest.mark.slow
@need_v
def test_rtl_address_table_and_ack_strobe():
    from amaranth_wifi import txmodel as t
    us = bytes.fromhex("020000000002")
    sta = bytes.fromhex("aabbccddeeff")
    data = t.with_fcs(bytes([0x08, 0x01, 0x2c, 0]) + us + sta + us + bytes(2) + b"hello ap")
    qos_noack = t.with_fcs(bytes([0x88, 0x01, 0, 0]) + us + sta + us + bytes(2) + bytes([0x20, 0]) + b"z" * 6)
    other = t.with_fcs(bytes([0x08, 0x01, 0, 0]) + sta + us + sta + bytes(2) + b"not for us")
    bad = bytearray(data); bad[20] ^= 1
    frames = [(data, 24, 10), (qos_noack, 12, -10), (other, 6, 5), (bytes(bad), 54, 0)]
    i, q, _ = sim.stream(frames, snr_db=30, seed=9)
    out, _ = ax.receiver(i, q, ax.Cfg(block=CFG.block, nblk=CFG.nblk, addrs=(None, us)))
    assert [(r.to_us, r.ack_req, r.fcs_ok) for r in out] == [(True, True, True), (True, False, True),
                                                           (False, False, True), (True, False, False)]
    w, ev = rtl_words(i, q, cmds=addr_cmds(1, us))
    assert w == ax.emitted_words(out)
    assert [int(e[1]) & 7 for e in ev] == [7, 3, 1, 2]           # fcs_ok | to_us << 1 | ack_req << 2
    assert [int(e[3]) for e in ev[:2]] == [int.from_bytes(sta[:4], "little")] * 2   # rx_ra = address 2


@pytest.mark.slow
@need_v
def test_rtl_cca():
    from amaranth_wifi.vaprx import run as vr
    rng = np.random.default_rng(12)
    frames = [(sim.rand_psdu(rng, 300), 24, 5), (sim.rand_psdu(rng, 100), 6, -5)]
    i, q, starts = sim.stream(frames, snr_db=30, seed=12, gap=3000)
    nsym = [-(-(16 + 8 * len(f[0]) + 6) // (4 * f[1])) for f in frames]      # N_DBPS = 4 x rate
    ends = [s + 3 * (400 + 80 * n) for s, n in zip(starts, nsym)]
    ed = (ax.CMD_AP << 24) | (6 << 20) | (16 << 8) | 152           # energy detect: P_48 > 152 << 16
    w, ev, _ = vr.run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, cmds=[ed])
    edges = vr._run.cca
    clk = lambda s: 5 + 1 + 2 * s                                   # one command clock after reset
    for col in (1, 2):                                              # preamble/frame busy, energy detect
        lv = np.concatenate([[0], edges[:, col]])
        rises = [int(edges[k, 0]) for k in range(len(edges)) if lv[k + 1] == 1 and lv[k] == 0]
        falls = [int(edges[k, 0]) for k in range(len(edges)) if lv[k + 1] == 0 and lv[k] == 1]
        assert len(rises) == 2 and len(falls) == 2, (col, rises, falls)
        for s, e, r, f in zip(starts, ends, rises, falls):
            assert 0 < r - clk(s) < 2 * 16 * 20 * 3, (col, r - clk(s))          # busy within 16 us of the start
            assert -2 * 3 * 80 < f - clk(e) < 2 * 3 * 20 * 6, (col, f - clk(e))   # idle within 6 us of the end


def gate_cmds(snr_q, cfo_q):
    return [(ax.CMD_AP << 24) | (11 << 20) | (snr_q & 0xFF), (ax.CMD_AP << 24) | (12 << 20) | (cfo_q & 0xFF)]


@pytest.mark.slow
@need_v
def test_rtl_candidate_gate_and_status():
    """The gate in RTL (fields 11/12 here; the AP drives the same inputs from CMD_WIFI_AP field 15): the words equal the
    model's with the gate on, and the status record (padded past 2^20 samples at 20 MS/s) carries the counters."""
    frames, (i, q, _) = gate_stream()
    cfg = ax.Cfg(block=CFG.block, nblk=CFG.nblk, gate_snr=ax.AP_GATE_SNR_Q, gate_cfo=ax.AP_GATE_CFO_Q)
    out, _ = ax.receiver(i, q, cfg)
    pad = 3 * (1 << ax.STAT_PERIOD_BITS) + 60000 - len(i)
    rng = np.random.default_rng(5)
    i = np.concatenate([i, np.round(4 * rng.standard_normal(pad)).astype(np.int64)])
    q = np.concatenate([q, np.round(4 * rng.standard_normal(pad)).astype(np.int64)])
    from amaranth_wifi.vaprx.run import run_array
    w, ev, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk,
                         cmds=gate_cmds(ax.AP_GATE_SNR_Q, ax.AP_GATE_CFO_Q))
    assert [x for x in w if (x >> 24) & 3 != 3] == ax.emitted_words(out)
    st = {ax.STAT_NAMES[ax.status_index(x & 0xFFFFFF)]: x & 0xFFFF for x in w if (x >> 24) & 3 == 3}
    assert len(st) == ax.N_STAT
    assert st["cfo_gated"] == 2 and st["snr_gated"] == 0 and st["frames"] == 3 and st["fcs_ok"] == 3
    assert len(ev) == 3


from amaranth_wifi import airrec

AIR = airrec.recordings(limit=1)


@pytest.mark.slow
@pytest.mark.air
@need_v
@pytest.mark.skipif(not AIR, reason="no air recordings (set AMARANTH_WIFI_AIR_DIR)")
def test_rtl_matches_model_on_air():
    """0.3 s of the first user recording (an AP on Wi-Fi channel 1 at LO 2429 MHz), real floor window
    (16384 x 4): the RTL emits the model's words exactly."""
    from amaranth_wifi.vaprx.run import run_file
    n = int(0.3 * 60e6)
    a = np.load(AIR[0], mmap_mode="r")
    raw = np.asarray(a[:n]).astype(np.int64)
    out, _ = ax.receiver(raw[:, 0], raw[:, 1], ax.Cfg(block=16384, nblk=4))
    want = ax.emitted_words(out)
    assert sum(r.fcs_ok for r in out) >= 1
    w, ev, _ = run_file(AIR[0], 0, n, block=16384, nblk=4)
    w = [x for x in w if (x >> 24) & 3 != 3]
    assert w == want


def test_aprxgate_chunked_equals_whole(tmp_path):
    """aprxgate streams a recording in windows (pre-roll, tail, busy carried across): same records as the whole file."""
    from amaranth_wifi import aprxgate as G
    frames, (i, q, _) = gate_stream()
    n = len(i) - len(i) % 3
    p = str(tmp_path / "s.npy")
    np.save(p, np.stack([i[:n], q[:n]], 1).astype(np.int16))
    cfgs = [ax.Cfg(block=CFG.block, nblk=CFG.nblk), ax.Cfg(block=CFG.block, nblk=CFG.nblk, gate_snr=ax.AP_GATE_SNR_Q,
                                                         gate_cfo=ax.AP_GATE_CFO_Q)]
    key = lambda r: (r.t, r.status, r.end, r.busy, r.fcs_ok, r.snr_q, r.cfo20, r.psdu)
    for chunk in (CFG.block / 20e6, 3 * CFG.block / 20e6):
        outs, ny = G.receiver_chunked(p, cfgs, chunk_s=chunk)
        for cfg, got in zip(cfgs, outs):
            whole, fr = ax.receiver(i[:n], q[:n], cfg)
            assert ny == len(fr["yr"])
            assert [key(r) for r in got] == [key(r) for r in whole] and len(whole) == 5


# ------------------------------------------------------------------------------------------------ build options
MULT = ax.Cfg(block=1024, nblk=6, rotator="mult")


def test_model_mult_all_rates():
    # rotator="mult": every rate still decodes at +-25 ppm (sensitivity: aprxsweep --rotator mult, APRX_NOTES)
    for ppm in (-25, 25):
        rng = np.random.default_rng(ppm + 200)
        frames = [(sim.rand_psdu(rng, 120), r, ppm) for r in RATES]
        _, _, out = run_model(frames, snr=30, cfg=MULT)
        ok = [r for r in out if r.status == "ok"]
        assert [r.rate for r in ok] == list(RATES) and all(r.fcs_ok for r in ok)
        assert [bytes(r.psdu) for r in ok] == [f[0] for f in frames]
        # the angles come from the same CORDIC: the CFO estimate is the default's
        _, _, ref = run_model(frames, snr=30)
        assert [r.cfo20 for r in ok] == [r.cfo20 for r in ref if r.status == "ok"]


@pytest.mark.parametrize("cap", (24, 12))
def test_model_max_rate(cap):
    # frames above the cap: header + end timestamp + EOF bit 12, no bytes, busy for their air time; the frames
    # at or below it decode exactly as without the cap
    rng = np.random.default_rng(cap)
    frames = [(sim.rand_psdu(rng, 100), r, 10 * (-1) ** k) for k, r in enumerate((54, 6, 36, 24, 48, 12, 18))]
    i, q, full = run_model(frames, snr=30)
    out, _ = ax.receiver(i, q, ax.Cfg(block=1024, nblk=6, max_rate=cap))
    assert [r.rate for r in out] == [r.rate for r in full] == [f[1] for f in frames]
    for r, f in zip(out, full):
        assert r.over_cap == (r.rate > cap) and r.end == f.end and r.busy == f.busy
        if r.over_cap:
            assert not r.fcs_ok and r.psdu is None and not r.to_us
        else:
            assert r.fcs_ok and bytes(r.psdu) == bytes(f.psdu)
    w = ax.emitted_words(out)
    eofs = [x & 0xFFFFFF for x in w if (x >> 24) & 3 == 2]
    assert [bool(e >> 12 & 1) for e in eofs] == [r.rate > cap for r in out]
    assert all(e & 0xFFF == 0 for e, r in zip(eofs, out) if r.over_cap)


def option_frames(seed):
    rng = np.random.default_rng(seed)
    return [(sim.rand_psdu(rng, 200), r, 20 * (-1) ** k) for k, r in enumerate(RATES)]


@pytest.mark.slow
@need_v
@pytest.mark.parametrize("rotator,cap", (("mult", 54), ("cordic", 24), ("mult", 12)))
def test_rtl_options_match_model(rotator, cap):
    """The Verilated WifiApRx(rotator=, max_rate=) against the model with the same options, at 30 and 10 dB:
    words and rx_end strobes."""
    from amaranth_wifi.vaprx.run import run_array
    cfg = ax.Cfg(block=CFG.block, nblk=CFG.nblk, rotator=rotator, max_rate=cap)
    for snr, seed in ((30, 31), (10, 32)):
        frames = option_frames(seed)
        i, q, out = run_model(frames, snr=snr, seed=seed, cfg=cfg)
        w, ev, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, rotator=rotator, max_rate=cap)
        assert [x for x in w if (x >> 24) & 3 != 3] == ax.emitted_words(out)
        assert len(ev) == sum(r.emit and not r.ht for r in out)
        if snr == 30:
            assert sum(r.fcs_ok for r in out) == sum(r <= cap for r in RATES)


@pytest.mark.slow
@need_v
def test_rtl_mult_ht_and_long_frame():
    rng = np.random.default_rng(11)
    frames = [(synth.tx_ht(40, seed=1), 6, -10), (sim.rand_psdu(rng, 1500), 54, 25),
              (synth.tx_ht(30, seed=2, nextra=6), 6, 5), (sim.rand_psdu(rng, 400), 6, -25)]
    i, q, out = run_model(frames, snr=25, seed=4, cfg=MULT)
    assert [bool(r.ht) for r in out] == [True, False, True, False] and out[1].fcs_ok
    from amaranth_wifi.vaprx.run import run_array
    w, _, _ = run_array(np.stack([i, q], 1), block=CFG.block, nblk=CFG.nblk, rotator="mult")
    assert [x for x in w if (x >> 24) & 3 != 3] == ax.emitted_words(out)
