"""Fast tests (< 60 s) for the 802.11 OFDM front-end model and the DSSS beacon reader.

Air-recording results are produced by `python -m amaranth_wifi.air` (slow) and recorded in
WIFI_NOTES.md; the `air` marker test below runs a short slice when the recordings exist.
"""
import os

import numpy as np
import pytest

from amaranth_wifi import dsss
from amaranth_wifi import model as m

from amaranth_wifi import airrec

AIR = airrec.recordings(limit=1)


# ------------------------------------------------------------ Annex I anchors (IEEE 802.11-2024 I.1)
def test_annex_stf_time_samples():
    # Table I-4 (short training sequence), first five samples of one 64-sample period
    want = [0.046 + 0.046j, -0.132 + 0.002j, -0.013 - 0.079j, 0.143 - 0.013j, 0.092 + 0.000j]
    assert np.allclose(m.STF_T[:5], want, atol=7.5e-4)       # table is rounded to 3 decimals
    assert np.allclose(m.STF_T[:16], m.STF_T[16:32])            # 0.8 us periodic


def test_annex_ltf_time_samples():
    # Table I-6: LTF GI2 begins with -0.156, 0.012-0.098j, 0.092-0.106j; the symbol itself with 0.156
    assert abs(m.LTF_T[0] - 0.156) < 7.5e-4
    assert np.allclose(m.LTF_T[32:35], [-0.156, 0.012 - 0.098j, 0.092 - 0.106j], atol=7.5e-4)


def test_annex_signal_and_psdu_fcs():
    assert "".join(map(str, m.signal_bits(36, 100))) == "101100010011000000000000"
    hdr = bytes.fromhex("0402002e006008cd37a60020d6013cf1006008ad3baf0000")
    body = b"Joy, bright spark of divinity,\nDaughter of Elysium,\nFire-insired we trea"
    assert len(hdr + body) == 96
    assert m.fcs(hdr + body).hex() == "673321b6"


def test_pilot_polarity_prefix():
    # clause 17.3.5.10: p_0..p_15
    assert list(m.PILOT_POLARITY[:16]) == [1, 1, 1, 1, -1, -1, -1, 1, -1, -1, -1, -1, 1, 1, -1, 1]
    assert len(m.PILOT_POLARITY) == 127


# ------------------------------------------------------------ coding blocks
@pytest.mark.parametrize("bpsc", [1, 2, 4, 6])
def test_interleaver_is_invertible(bpsc):
    ncbps = 48 * bpsc
    j = m.interleave_perm(ncbps, bpsc)
    assert sorted(j) == list(range(ncbps))
    x = np.arange(ncbps)
    assert np.array_equal(m.deinterleave(m.interleave(x, ncbps, bpsc), ncbps, bpsc), x)


@pytest.mark.parametrize("cr", [(1, 2), (2, 3), (3, 4)])
def test_viterbi_roundtrip_punctured(cr):
    rng = np.random.default_rng(3)
    bits = np.concatenate([rng.integers(0, 2, 240).astype(np.uint8), np.zeros(6, np.uint8)])
    coded = m.puncture(m.conv_encode(bits), cr)
    soft = 1.0 - 2.0 * coded + 0.3 * rng.standard_normal(len(coded))
    dec = m.viterbi(m.depuncture(soft, cr, 2 * len(bits)))
    assert np.array_equal(dec, bits)


def test_descrambler_seed_recovery():
    for seed in (1, 0x5D, 0x7F):
        s = m.scrambler_seq(seed, 200)
        r = np.zeros(200, np.uint8)
        r[:7] = s[:7]
        for i in range(7, 200):
            r[i] = r[i - 4] ^ r[i - 7]
        assert np.array_equal(r, s)


# ------------------------------------------------------------ synthetic frames through a channel
def csi_nmse_db(H_est, taps, backoff):
    """NMSE of H_est against the applied channel, allowing a complex gain and a small integer delay."""
    best = 1e9
    for d in range(-4, 5):
        Ht = m.channel_freq_response(taps, -backoff + d)
        a = np.vdot(Ht, H_est) / np.vdot(Ht, Ht)
        e = np.sum(np.abs(H_est - a * Ht) ** 2) / np.sum(np.abs(a * Ht) ** 2)
        best = min(best, e)
    return 10 * np.log10(best)


def random_taps(rng):
    t = np.zeros(6, complex)
    t[0] = 1
    t[1:] = (rng.standard_normal(5) + 1j * rng.standard_normal(5)) * np.array([0.5, 0.3, 0.2, 0.1, 0.05])
    return t


def test_csi_estimate_matches_channel():
    rng = np.random.default_rng(7)
    psdu = bytes(rng.integers(0, 256, 40, dtype=np.uint8))
    psdu += m.fcs(psdu)
    rx = m.Receiver()
    errs = []
    for i in range(6):
        taps = random_taps(rng)
        x = m.tx_frame(psdu, 6, seed=int(rng.integers(1, 128)))
        y = m.apply_channel(np.concatenate([np.zeros(400), x, np.zeros(400)]), taps,
                            cfo_hz=float(rng.uniform(-100e3, 100e3)), snr_db=30, rng=i)
        fr = [f for f in rx.run(y) if f.sig_ok]
        assert len(fr) == 1 and fr[0].fcs_ok
        errs.append(csi_nmse_db(fr[0].H, taps, rx.backoff))
    # LTF average of two symbols at 30 dB SNR: ideal NMSE ~ -33 dB
    assert max(errs) < -25, errs


def test_cfo_estimate():
    rng = np.random.default_rng(1)
    psdu = b"\x00" * 20
    psdu += m.fcs(psdu)
    rx = m.Receiver()
    for cfo in (-180e3, -14e3, 0.0, 37e3, 210e3):
        y = m.apply_channel(np.concatenate([np.zeros(300), m.tx_frame(psdu), np.zeros(300)]),
                            np.array([1.0]), cfo_hz=cfo, snr_db=25, rng=2)
        f = rx.run(y)[0]
        assert abs(f.cfo_hz - cfo) < 1000, (cfo, f.cfo_hz)      # sigma ~300 Hz at 25 dB


def test_signal_decodes_at_low_snr_all_rates():
    rng = np.random.default_rng(11)
    rx = m.Receiver(decode_data=False)
    n = ok = 0
    for i in range(48):
        rate = [6, 9, 12, 18, 24, 36, 48, 54][i % 8]
        length = int(rng.integers(14, 300))
        psdu = bytes(rng.integers(0, 256, length, dtype=np.uint8))
        x = m.tx_frame(psdu, rate, seed=int(rng.integers(1, 128)))[:400 + 80 * 3]   # preamble + SIGNAL + 2
        y = m.apply_channel(np.concatenate([np.zeros(300), x, np.zeros(300)]), random_taps(rng),
                            cfo_hz=float(rng.uniform(-50e3, 50e3)), snr_db=10, rng=100 + i)
        fr = [f for f in rx.run(y) if f.sig_ok]
        n += 1
        ok += len(fr) == 1 and fr[0].rate == rate and fr[0].length == length
    assert ok == n, f"{ok}/{n}"


@pytest.mark.parametrize("rate", [6, 9])
def test_bpsk_mac_header(rate):
    hdr = bytes.fromhex("80000000ffffffffffff020000000001020000000001" + "1000")
    body = bytes(8) + bytes([0x64, 0, 0x01, 0x04]) + b"\x00\x04test" + bytes([3, 1, 1])
    psdu = hdr + body
    psdu += m.fcs(psdu)
    y = m.apply_channel(np.concatenate([np.zeros(300), m.tx_frame(psdu, rate), np.zeros(300)]),
                        np.array([1, 0.3j, -0.1]), cfo_hz=-14e3, snr_db=20, rng=5)
    f = m.Receiver().run(y)[0]
    assert f.fcs_ok and f.header["subtype"] == 8 and f.header["addr2"] == "02:00:00:00:00:01"
    assert f.header["ssid"] == "test" and f.header["beacon_interval_tu"] == 100


def test_channeliser_passes_frame_at_60msps():
    """A frame at 20 MS/s, upsampled to 60 MS/s and placed 17 MHz below the LO (Wi-Fi channel 1 vs
    LO 2429 MHz), comes back through mix + third-band decimator and decodes."""
    from scipy import signal as sps
    psdu = bytes(range(60))
    psdu += m.fcs(psdu)
    x20 = np.concatenate([np.zeros(500), m.tx_frame(psdu, 6), np.zeros(500)])
    x60 = sps.resample_poly(x20, 3, 1)
    x60 = x60 * np.exp(2j * np.pi * (-17e6 / 60e6) * np.arange(len(x60)))
    rng = np.random.default_rng(0)
    x60 += 0.002 * (rng.standard_normal(len(x60)) + 1j * rng.standard_normal(len(x60)))
    # an interferer 14 MHz above the Wi-Fi channel centre must not hurt
    x60 += 0.3 * np.exp(2j * np.pi * (-3e6 / 60e6) * np.arange(len(x60)))
    y = m.channelise(x60, -17e6)
    fr = [f for f in m.Receiver().run(y) if f.sig_ok]
    assert len(fr) == 1 and fr[0].fcs_ok


def test_decimator_response():
    h = m.DECIM_H
    w, H = __import__("scipy.signal", fromlist=["freqz"]).freqz(h, worN=4096, fs=60e6)
    db = 20 * np.log10(np.abs(H) + 1e-12)
    assert np.max(np.abs(db[w <= 8.3e6])) < 0.1                  # passband ripple
    assert np.max(db[w >= 11.7e6]) < -55                         # alias band
    c = (len(h) - 1) // 2
    assert np.allclose(h[c + 3::3], 0, atol=1e-12)               # third-band zeros


# ------------------------------------------------------------ DSSS beacon reader
def test_dsss_blind_receiver_through_selective_channel():
    psdu = bytes.fromhex("80000000ffffffffffff020000000001020000000001" + "2000") + bytes(8) + \
        bytes([0x64, 0, 0x01, 0x04]) + b"\x00\x05test1"
    psdu += m.fcs(psdu)
    x = dsss.tx_frame(psdu)
    # two-path transmit (same signal from two antennas, 0.35 us apart): defeats a plain Barker match
    taps = np.zeros(22, complex)
    taps[0], taps[21] = 1.0, 0.8j
    y = np.convolve(np.concatenate([np.zeros(20000), x, np.zeros(20000)]), taps)
    y = y * np.exp(2j * np.pi * 5e3 / 60e6 * np.arange(len(y)))
    rng = np.random.default_rng(4)
    y = y + 0.05 * (rng.standard_normal(len(y)) + 1j * rng.standard_normal(len(y)))
    fr = dsss.DsssReceiver().run(y.astype(np.complex64))
    assert len(fr) == 1 and fr[0].hdr_ok and fr[0].fcs_ok
    assert fr[0].header["ssid"] == "test1" and fr[0].header["addr2"] == "02:00:00:00:00:01"


def test_plcp_crc16_residue():
    # Any header followed by its CRC gives the same fixed residue (true of every correctly
    # specified CRC; the air beacons passing it is the real check of bit order).
    rng = np.random.default_rng(2)
    res = set()
    for _ in range(5):
        b = rng.integers(0, 2, 32).astype(np.uint8)
        c = dsss.crc16_plcp(b)
        res.add(tuple(dsss.crc16_plcp(np.concatenate([b, c]))))
    assert len(res) == 1


# ------------------------------------------------------------ air (slow; needs the recording)
@pytest.mark.air
@pytest.mark.skipif(not AIR, reason="no air recordings (set AMARANTH_WIFI_AIR_DIR)")
def test_air_beacons_short_slice():
    """At least one transmitter in the first recording beacons at DSSS rates with the usual 102.4 ms spacing."""
    from amaranth_wifi import air
    fc, lo = airrec.meta(AIR[0])
    S, _, _ = air.run_file(AIR[0], fc=fc, lo=lo, secs=0.45)
    B = S["dsss"]["beacons"]
    assert any(abs(b["spacing_ms_median"] - 102.4) < 0.05 for b in B.values() if b.get("spacing_ms_median"))


def test_decision_directed_csi_gain():
    """Data symbols of an FCS-validated 6 Mbit/s frame as extra training: NMSE drops by about
    10 log10((2 + N) / 2) against the two-LTF estimate (the illuminator-frame design question)."""
    rng = np.random.default_rng(21)
    psdu = bytes(rng.integers(0, 256, 60, dtype=np.uint8))
    psdu += m.fcs(psdu)
    rx = m.Receiver()
    e_ltf, e_dd = [], []
    for i in range(6):
        taps = random_taps(rng)
        y = m.apply_channel(np.concatenate([np.zeros(300), m.tx_frame(psdu, 6), np.zeros(300)]), taps,
                            cfo_hz=float(rng.uniform(-30e3, 30e3)), snr_db=12, rng=50 + i)
        f = [f for f in rx.run(y) if f.sig_ok][0]
        assert f.fcs_ok and f.H_dd is not None
        e_ltf.append(csi_nmse_db(f.H, taps, rx.backoff))
        e_dd.append(csi_nmse_db(f.H_dd, taps, rx.backoff))
    gain = np.mean(e_ltf) - np.mean(e_dd)
    n = f.n_train
    assert gain > 0.7 * 10 * np.log10(n / 2), (gain, n, e_ltf, e_dd)
