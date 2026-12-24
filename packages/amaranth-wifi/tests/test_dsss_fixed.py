"""The bit-exact DSSS receiver model (dsss_fixed): loopback at 1 and 2 Mbit/s with carrier offset, timing offset and
noise; CCK at 5.5 and 11 Mbit/s with cck=True (codewords against Equation 16-1, LENGTH and its extension bit,
loopback with a transmitter clock offset); false-alarm checks; the chunked front end; header CRC; the transmitter model against the standard's
constants; air recordings against airmac's float DSSS receiver (marker `air`)."""
import os
import zlib

import numpy as np
import pytest

from amaranth_wifi import dsss_fixed as D
from amaranth_wifi import dsss_eval as E
from amaranth_wifi import fixed as fx


def test_crc16_plcp_reference():
    # the 802.11 DSSS PLCP header CRC (15.3.3.6) agrees with dsss.py's float model
    from amaranth_wifi import dsss
    rng = np.random.default_rng(0)
    for _ in range(20):
        bits = list(rng.integers(0, 2, 32))
        assert D.crc16_bits(bits) == list(dsss.crc16_plcp(np.array(bits, np.uint8)))


def test_front_end_chunked_equals_whole():
    rng = np.random.default_rng(0)
    raw = rng.integers(-2000, 2000, (50_000, 2)).astype(np.int16)
    inc = fx.inc_for(18e6)
    a, b = D.front60(raw[:, 0], raw[:, 1], inc)
    parts = list(D.front60_chunks(raw, inc, chunk=7001))
    assert np.array_equal(a, np.concatenate([p[0] for p in parts]))
    assert np.array_equal(b, np.concatenate([p[1] for p in parts]))


@pytest.mark.parametrize("rate,short", [(0, False), (1, False), (1, True)])
@pytest.mark.parametrize("cfo", [-150e3, -46e3, 0.0, 46e3, 150e3])
def test_loopback_cfo_timing(rate, short, cfo):
    rng = np.random.default_rng(int(abs(cfo)) + rate)
    ok = 0
    for k in range(4):
        psdu = E.data_frame(40, rng)
        oi, oq = D.tx_frame(psdu, rate, short)
        i, q = E.channel(oi + 1j * oq, 8, rng, cfo, int(rng.integers(0, 60)))
        rx = D.receive60(i, q, 0, mac=E.MAC)
        ok += sum(f.fcs_ok and f.psdu == psdu for f in rx.frames)
        ack = [e for e in rx.events if e[0] == "ack"]
        assert len(ack) == 1 and ack[0][2] == int.from_bytes(E.STA, "little")
        f = [f for f in rx.frames if f.fcs_ok][0]
        assert abs(f.cfo_hz - cfo) < 8e3
    assert ok == 4


def test_cck_codewords_equation_16_1():
    """cck_exps / CCK_COVER give Equation 16-1's chips for every (phi2, phi3, phi4), phi1 = 0, and the 5.5 Mbit/s
    candidates are the four with phi2 = d2 pi + pi/2, phi3 = 0, phi4 = d3 pi (16.3.6.6.2)."""
    for p2 in range(4):
        for p3 in range(4):
            for p4 in range(4):
                f2, f3, f4 = (np.pi / 2 * p for p in (p2, p3, p4))
                ref = np.exp(1j * np.array([f2 + f3 + f4, f3 + f4, f2 + f4, f4, f2 + f3, f3, f2, 0.0]))
                ref *= np.array([1, 1, 1, -1, 1, 1, -1, 1])
                got = np.array(D.CCK_COVER) * 1j ** np.array(D.cck_exps(p2, p3, p4))
                assert np.allclose(got, ref)
    assert D.cck_cands(2) == [(1, 0, 0), (1, 0, 2), (3, 0, 0), (3, 0, 2)]
    assert [D.cck_bits(c, 2) for c in D.cck_cands(2)] == [[0, 0], [0, 1], [1, 0], [1, 1]]
    assert all(D.cck_phases([0, 0] + D.cck_bits(c, 3), 3)[1:] == c for c in D.cck_cands(3))


@pytest.mark.parametrize("nbytes", [14, 100, 1023, 1024, 1500])
@pytest.mark.parametrize("rate", [2, 3])
def test_cck_length_round_trip(rate, nbytes):
    """LENGTH (us) and the length-extension bit of 16.2.3.6 give back the octet count."""
    ln, ext = D.cck_length(nbytes, rate)
    assert D.psdu_bytes(rate, ln, ext << 7) == nbytes


@pytest.mark.parametrize("rate,short", [(2, False), (2, True), (3, False), (3, True)])
@pytest.mark.parametrize("ppm", [-25.0, 0.0, 25.0])
def test_cck_loopback(rate, short, ppm):
    """CCK PSDUs decoded with cck=True: carrier and chip clock off by the same ppm (2.437 GHz), 12 dB; without
    the option the same frames end header-only (cck=1, no bytes)."""
    rng = np.random.default_rng(int(ppm) + 100 + 10 * rate + short)
    for k in range(2):
        psdu = E.data_frame(40, rng)
        x = D.tx_frame_any(psdu, rate, short, ppm=ppm)
        i, q = E.channel(x, 12, rng, ppm * 2437.0, int(rng.integers(0, 60)))
        rx = D.receive60(i, q, 0, mac=E.MAC, cck=True)
        assert [f.psdu for f in rx.frames if f.fcs_ok] == [psdu]
        ends = [e for e in rx.events if e[0] == "end"]
        assert ends[-1][2:6] == (1, 1, 1, 0)
        rx0 = D.receive60(i, q, 0, mac=E.MAC)
        ends0 = [e for e in rx0.events if e[0] == "end"]
        assert ends0[-1][5] == 1 and not [e for e in rx0.events if e[0] == "byte"]


def test_capture_takes_a_stronger_ack_inside_a_frame():
    """capture=True: an ACK 6 dB stronger than a 10 dB frame, starting inside its PSDU at a random timing, is
    received in most trials (the trials where both peaks fall within CAP_D samples are not); without the option
    never. A lone frame decodes the same with and without it."""
    rng = np.random.default_rng(41)
    got = {False: 0, True: 0}
    n = 6
    for k in range(n):
        weak = D.tx_frame_any(E.data_frame(60, rng), 0, scale=120.0)
        ack = D.ack_psdu(E.MAC, 0)
        x2 = D.tx_frame_any(ack, 0, scale=120.0) * 10 ** (6 / 20)
        o = 450 * 60 + int(rng.integers(0, 60))
        x = np.zeros(max(len(weak), o + len(x2)), complex)
        x[:len(weak)] += weak
        x[o:o + len(x2)] += x2
        i, q = E.channel(x, 10 + 10 * np.log10(np.mean(np.abs(x) ** 2) / np.mean(np.abs(weak) ** 2)), rng)
        for cap in (False, True):
            rx = D.receive60(i, q, 0, mac=E.MAC, capture=cap)
            got[cap] += any(f.fcs_ok and f.psdu == ack for f in rx.frames)
    assert got[False] == 0 and got[True] >= n - 2
    for rate, short in ((0, False), (1, True)):
        psdu = E.data_frame(40, rng)
        oi, oq = D.tx_frame(psdu, rate, short)
        i, q = E.channel(oi + 1j * oq, 4, rng, 60e3, int(rng.integers(0, 60)))
        a = D.receive60(i, q, 0, mac=E.MAC)
        b = D.receive60(i, q, 0, mac=E.MAC, capture=True)
        assert [f.psdu for f in a.frames if f.fcs_ok] == [f.psdu for f in b.frames if f.fcs_ok]


def test_no_false_frames_on_noise():
    rng = np.random.default_rng(5)
    for sd in (3, 200):
        x = sd * (rng.standard_normal(600_000) + 1j * rng.standard_normal(600_000))
        rx = D.receive60(np.round(x.real).astype(int), np.round(x.imag).astype(int), 0)
        assert rx.cnt["frames"] == 0 and rx.cnt["hdr_crc"] == 0


def test_ack_psdu_and_tx_constants():
    ra = bytes.fromhex("0a294dd8b458")
    p = D.ack_psdu(ra, 0)
    assert p[:2] == b"\xd4\x00" and p[4:10] == ra and zlib.crc32(p[:10]).to_bytes(4, "little") == p[10:]
    pre, hdr, data = D.ppdu_bits(p, 0)
    assert len(pre) == 144 and len(hdr) == 48 and len(data) == 112
    assert hdr[:8] == D._bits(0x0A, 8) and hdr[16:32] == D._bits(112, 16)
    assert D.first_chip_offset() == D.PULSE_HALF == 24


from amaranth_wifi import airrec

# user recordings that have an airmac reference decode next to them (<name>.airmac.json, from airmac.py --out)
CASES = [p for p in airrec.recordings() if os.path.exists(p[:-4] + ".airmac.json")]


@pytest.mark.air
@pytest.mark.skipif(not CASES, reason="no air recordings with an airmac reference (set AMARANTH_WIFI_AIR_DIR)")
@pytest.mark.parametrize("path", CASES, ids=os.path.basename)
def test_air_against_airmac(path):
    """The bit-exact DSSS model finds at least 85 % of the header-valid DSSS frames the float decoder found."""
    from amaranth_wifi import dsss_air
    fc, lo = airrec.meta(path)
    rx = dsss_air.run_file(path, fc, lo=lo)
    res = dsss_air.compare(rx, path[:-4] + ".airmac.json")
    assert res["found"] >= 0.85 * res["ref_hdr_ok"]
    assert res["fcs_ok_both"] == res["ref_fcs_ok"]          # every frame the reference got with a good FCS, too
