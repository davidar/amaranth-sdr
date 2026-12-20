"""Tests for the OFDM transmitter model and the AP MPDU builders (txmodel.py). Fast: under a minute.

The Annex vectors (amaranth_wifi/vectors/annex_i1.json) are the numbers of IEEE Std 802.11-2024 Annex I.1 (Example 1, BCC
encoding): a 36 Mb/s, 100-octet frame, every stage from the PSDU to the 881-sample windowed PPDU. The
complex tables are rounded to three decimals, so time and frequency samples are compared within half a
unit of the last place per axis. annex_extract.py regenerates the file from the Annex I text.
"""
import json
import os

import numpy as np
import pytest

from amaranth_wifi import model as m
from amaranth_wifi import ofdmdemod as od
from amaranth_wifi import txmodel as t

A = json.load(open(os.path.join(os.path.dirname(t.__file__), "vectors", "annex_i1.json")))
ROUND = 5.01e-4


def _cplx(name):
    return np.array([re + 1j * im for re, im in A[name]])


def _bits(name):
    return np.array([int(c) for c in A[name]], np.uint8)


def _close(a, b):
    a, b = np.asarray(a), np.asarray(b)
    assert a.shape == b.shape
    assert np.max(np.abs(a.real - b.real)) <= ROUND and np.max(np.abs(a.imag - b.imag)) <= ROUND


PSDU = bytes(A["I1"])
RATE, LEN = 36, 100
SCRAMBLER = 0b1011101      # Annex I.1 state x7..x1; its first seven output bits 0110110 are the TXVECTOR value 54


def _spectrum64(F53):
    X = np.zeros(64, complex)
    X[np.arange(-26, 27) % 64] = F53
    return X


# ------------------------------------------------------------------ Annex I.1, stage by stage
def test_annex_preamble_fields():
    _close(_spectrum64(t.STF_FREQ), _cplx("I2"))                             # Table I-2
    _close(_spectrum64(t.LTF_FREQ), _cplx("I5"))                             # Table I-5
    _close(t.freq53_to_time(t.STF_FREQ), _cplx("I3"))                         # one period, unwindowed
    _close(t.assemble([t.stf_field()], window=True), _cplx("I4"))             # 161 samples, windowed
    _close(t.assemble([t.ltf_field()], window=True), _cplx("I6"))


def test_annex_signal_field():
    assert np.array_equal(t.signal_bits(RATE, LEN), _bits("I7"))              # Table I-7
    assert np.array_equal(t.conv_encode(t.signal_bits(RATE, LEN)), _bits("I8"))
    assert np.array_equal(t.signal_coded(RATE, LEN), _bits("I9"))
    F = t.symbol_spectrum(t.map_symbols(t.signal_coded(RATE, LEN), 1), 0)
    _close(_spectrum64(F), _cplx("I11"))                                      # with pilots, IFFT order
    _close(t.assemble([t.ofdm_symbol(t.map_symbols(t.signal_coded(RATE, LEN), 1), 0)], window=True), _cplx("I12"))


def test_annex_data_bits_scrambling_coding_interleaving():
    d = t.data_bits(PSDU, RATE)
    assert len(d) == 864                                                      # 6 symbols x 144
    assert np.array_equal(d, _bits("I13"))                                    # Table I-13
    assert np.array_equal(t.scrambler_sequence(SCRAMBLER, 127), _bits("I14"))
    s = t.scramble_data(d, LEN, SCRAMBLER)
    assert np.array_equal(s, _bits("I15"))
    assert np.array_equal(t.puncture(t.conv_encode(s), (3, 4)), _bits("I16"))  # all 1152 coded bits
    il = t.encode_data(s, RATE)
    assert np.array_equal(il[:192], _bits("I19"))
    _close(_spectrum64(t.symbol_spectrum(t.map_symbols(il[:192], 4), 1)), _cplx("I20"))


def test_annex_interleaver_permutations():
    """Tables I-17 and I-18: k -> i (eq. 17-16) and i -> j (eq. 17-17) for N_CBPS 192, N_BPSC 4."""
    k = np.arange(192)
    i = 12 * (k % 16) + k // 16
    assert list(i) == A["I17"]
    j = 2 * (i // 2) + (i + 192 - (16 * i) // 192) % 2
    assert list(j[np.argsort(i)]) == A["I18"]
    assert np.array_equal(t.interleaver_index(192, 4), j)


def test_annex_pilot_polarity():
    assert list(t.PILOT_POLARITY[:7]) == A["I21"]                             # Table I-21


def test_annex_entire_packet():
    """Tables I-22 to I-30: all 881 samples of the windowed PPDU (STF, LTF, SIGNAL, 6 DATA symbols)."""
    _close(t.ofdm_frame(PSDU, RATE, scrambler_init=SCRAMBLER, window=True), _cplx("PPDU"))


def test_annex_fcs():
    """The 2024 Table I-1 PSDU ends in the CRC-32 of its first 96 octets, and our FCS computes it.
    (The 1999 Annex G frame had ended in da 57 99 ed instead; the 2024 edition corrected it.)"""
    assert PSDU[96:].hex() == "673321b6"
    assert t.fcs(PSDU[:96]) == PSDU[96:]
    assert t.with_fcs(PSDU[:96]) == PSDU


# ------------------------------------------------------------------ building blocks against the clause text
def test_scrambler_and_pilot_polarity():
    assert "".join(map(str, t.scrambler_sequence(0x7F, 16))) == "0000111011110010"   # clause 17.3.5.5
    assert np.array_equal(t.PILOT_POLARITY, m.PILOT_POLARITY)
    assert len(set(map(tuple, [t.scrambler_sequence(s, 127) for s in (1, 0x5D)]))) == 2


@pytest.mark.parametrize("nbpsc", [1, 2, 4, 6])
def test_constellations_unit_energy_and_gray(nbpsc):
    pts = t.map_symbols(np.unpackbits(np.arange(1 << nbpsc, dtype=np.uint8)[:, None], axis=1)[:, 8 - nbpsc:].ravel(),
                        nbpsc)
    assert abs(np.mean(np.abs(pts) ** 2) - 1) < 1e-12
    if nbpsc > 1:                                  # Gray: nearest neighbours differ in one bit
        d = np.abs(pts[:, None] - pts[None, :])
        dmin = np.min(d[d > 1e-9])
        for a in range(len(pts)):
            for b in range(len(pts)):
                if abs(d[a, b] - dmin) < 1e-9:
                    assert bin(a ^ b).count("1") == 1
    assert np.allclose(t.map_symbols([0, 1, 1, 0], 4), -0.316 + 0.949j, atol=1e-3)   # Table I-20, subcarrier 1


@pytest.mark.parametrize("rate", t.RATES)
def test_same_waveform_as_receiver_models_tx(rate):
    """model.tx_frame is a separate encoder written for the receiver's tests; the two must agree exactly."""
    p = bytes(range(37))
    a = t.ofdm_frame(p, rate, scrambler_init=0x21)
    assert len(a) == 400 + 80 * t.n_sym(len(p), rate)
    assert np.allclose(a, m.tx_frame(p, rate, seed=0x21), atol=1e-6)
    assert len(t.ofdm_frame(p, rate, window=True)) == len(a) + 1


def test_txtime():
    assert t.txtime_us(14, 6, erp=False) == 44.0           # ACK at 6 Mbit/s
    assert t.txtime_us(14, 6) == 50.0                      # + 6 us signal extension (ERP, 2.4 GHz)
    assert t.txtime_us(1500, 54, erp=False) == 20 + 4 * 56
    assert t.ack_duration_us() == 60.0


# ------------------------------------------------------------------ loopback through the receiver model
@pytest.mark.parametrize("rate", t.RATES)
def test_loopback_all_rates(rate):
    rng = np.random.default_rng(rate)
    psdu = t.with_fcs(rng.integers(0, 256, 60, dtype=np.uint8).tobytes())
    x = t.ofdm_frame(psdu, rate, scrambler_init=int(rng.integers(1, 128)))
    x = np.concatenate([np.zeros(150), x, np.zeros(300)])
    y = m.apply_channel(x, np.array([1, 0.25j, 0, -0.1]), cfo_hz=-80e3, snr_db=32, rng=rng, delay=23)
    f, got, ok = od.decode(y)
    assert f.rate == rate and f.length == len(psdu) and ok and got == psdu
    if rate in (6, 9):                                     # the receiver model's own data path
        fr = m.Receiver().run(y)
        assert len(fr) == 1 and fr[0].fcs_ok and fr[0].psdu == psdu


def test_beacon_on_air_through_receiver():
    b = t.beacon_frame("02:00:00:00:00:01", "example-ap", 5, seq=7, timestamp_us=123456)
    x = np.concatenate([np.zeros(100), t.ofdm_frame(b, 6, scrambler_init=0x4B), np.zeros(3000)])   # Receiver noise floor = p10 of power
    fr = m.Receiver().run(m.apply_channel(x, np.array([1.0]), snr_db=25, rng=1))
    assert fr[0].fcs_ok
    h = fr[0].header
    assert h["subtype"] == 8 and h["ssid"] == "example-ap" and h["ds_channel"] == 5
    assert h["beacon_interval_tu"] == 100 and h["timestamp_us"] == 123456 and h["seq"] == 7


# ------------------------------------------------------------------ 60 MS/s
def test_interpolator_and_60msps_loopback():
    h = t.INTERP_H
    c = (len(h) - 1) // 2
    assert h[c] == 1.0 and np.allclose(h[c + 3::3], 0, atol=1e-12)       # Nyquist-3: input samples pass unchanged
    x20 = t.ofdm_frame(bytes(range(30)), 24)
    x60 = t.ofdm_frame(bytes(range(30)), 24, fs=60e6)
    assert np.allclose(x60[::3], x20, atol=1e-6)
    psdu = t.with_fcs(b"station" * 9)
    z = np.concatenate([np.zeros(600), t.ofdm_frame(psdu, 54, fs=60e6), np.zeros(900)])
    z = z * np.exp(2j * np.pi * -17e6 / 60e6 * np.arange(len(z)))             # Wi-Fi ch 1 seen from LO 2429
    z = z + 3e-3 * (np.random.default_rng(2).standard_normal(len(z)) * (1 + 1j))
    f, got, ok = od.decode(m.channelise(z, -17e6))
    assert ok and got == psdu


def test_spectral_mask_at_60msps():
    rng = np.random.default_rng(4)
    x = np.concatenate([t.ofdm_frame(rng.integers(0, 256, 300, dtype=np.uint8).tobytes(), r) for r in (6, 24, 54) * 6])
    assert t.mask_margin_db(t.to_60msps(x), 60e6) > 10.0
    assert t.mask_limit_dbr(11) == -20 and t.mask_limit_dbr(20) == -28 and t.mask_limit_dbr(45) == -40


# ------------------------------------------------------------------ MPDU builders
def _crc_ok(f):
    return t.fcs(f[:-4]) == f[-4:]


def _parse_elements(b):
    out, i = [], 0
    while i < len(b):
        eid, ln = b[i], b[i + 1]
        out.append((eid, b[i + 2:i + 2 + ln]))
        i += 2 + ln
    assert i == len(b)
    return out


def _parse_mgmt(f):
    assert _crc_ok(f)
    fc = int.from_bytes(f[0:2], "little")
    return {"version": fc & 3, "type": (fc >> 2) & 3, "subtype": (fc >> 4) & 15, "flags": fc >> 8,
            "duration": int.from_bytes(f[2:4], "little"), "a1": f[4:10], "a2": f[10:16], "a3": f[16:22],
            "frag": f[22] & 15, "seq": int.from_bytes(f[22:24], "little") >> 4, "body": f[24:-4]}


BSSID = "02:00:00:00:00:02"
STA = "aa:bb:cc:dd:ee:01"


def test_beacon_fields():
    f = t.beacon_frame(BSSID, "example", 6, seq=0x123, timestamp_us=0x0102030405060708)
    h = _parse_mgmt(f)
    assert (h["version"], h["type"], h["subtype"], h["flags"], h["duration"]) == (0, 0, 8, 0, 0)
    assert h["a1"] == b"\xff" * 6 and h["a2"] == h["a3"] == t.mac_addr(BSSID) and h["seq"] == 0x123
    b = h["body"]
    assert int.from_bytes(b[0:8], "little") == 0x0102030405060708
    assert int.from_bytes(b[8:10], "little") == 100                          # TU
    cap = int.from_bytes(b[10:12], "little")
    assert cap & 1 and not cap & 2 and not cap & 0x10 and cap & 0x400       # ESS, not IBSS, open, short slot
    el = _parse_elements(b[12:])
    assert [e[0] for e in el] == [0, 1, 3, 5, 42]                            # SSID, rates, DS, TIM, ERP (in order)
    assert el[0][1] == b"example"
    assert list(el[1][1]) == [0x8C, 0x12, 0x18, 0x24, 0x30, 0x48, 0x60, 0x6C]   # 6 basic, all eight OFDM rates
    assert el[2][1] == b"\x06"
    assert el[3][1] == b"\x00\x01\x00\x00"                                   # DTIM count 0, period 1, empty bitmap
    assert el[4][1] == b"\x00"


def test_probe_response_auth_assoc_ack_null():
    pr = _parse_mgmt(t.probe_response_frame(STA, BSSID, "example", 3, seq=9, timestamp_us=5))
    assert pr["subtype"] == 5 and pr["a1"] == t.mac_addr(STA) and pr["duration"] == 60
    assert [e[0] for e in _parse_elements(pr["body"][12:])] == [0, 1, 3, 42]  # no TIM in a probe response

    au = _parse_mgmt(t.auth_frame(STA, BSSID, seq=10))
    assert au["subtype"] == 11 and au["body"] == bytes([0, 0, 2, 0, 0, 0])    # open system, seq 2, success

    ar = _parse_mgmt(t.assoc_response_frame(STA, BSSID, seq=11, aid=1))
    b = ar["body"]
    assert ar["subtype"] == 1 and int.from_bytes(b[2:4], "little") == 0
    assert int.from_bytes(b[4:6], "little") == 0xC001                        # AID 1 with both MSBs set
    assert [e[0] for e in _parse_elements(b[6:])] == [1, 42]

    ack = t.ack_frame(STA)
    assert len(ack) == 14 and ack[:2] == b"\xd4\x00" and ack[4:10] == t.mac_addr(STA) and _crc_ok(ack)

    nd = t.null_data_frame(BSSID, STA, BSSID, seq=42)
    assert len(nd) == 28 and nd[:2] == b"\x48\x01" and _crc_ok(nd)          # type 2 subtype 4, ToDS
    hd = m.parse_mac_header(nd)
    assert hd["type"] == 2 and hd["subtype"] == 4 and hd["to_ds"] == 1 and hd["seq"] == 42 and hd["dur"] == 60
    bc = t.null_data_frame("ff:ff:ff:ff:ff:ff", STA, BSSID, seq=1, to_ds=False)
    assert bc[2:4] == b"\x00\x00"                                            # group RA: no ACK, Duration 0


def test_more_than_eight_rates_go_to_extended():
    e = _parse_elements(t.supported_rates_elements((1, 2, 5.5, 11) + t.OFDM_RATES, basic=(1, 2)))
    assert [x[0] for x in e] == [1, 50] and len(e[0][1]) == 8 and list(e[0][1][:2]) == [0x82, 0x84]
    assert t.channel_mhz(1) == 2412 and t.channel_mhz(9) == 2452
