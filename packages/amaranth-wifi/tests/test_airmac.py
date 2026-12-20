"""Synthetic checks for airmac.py: every legacy rate decodes, DSSS long/short preambles decode, and the
end-to-end SIFS measurement (60 MS/s file -> census_file -> pair_responses) reads the gap that was put in."""
import numpy as np
import pytest
from scipy import signal as sps

from amaranth_wifi import airmac as am
from amaranth_wifi import model as m


def mac(kind, sub, a1, a2=None, body=b"", flags=0, seq=0):
    fc = (kind << 2) | (sub << 4) | (flags << 8)
    p = bytes([fc & 255, fc >> 8, 0x2c, 0]) + bytes.fromhex(a1.replace(":", ""))
    if a2:
        p += bytes.fromhex(a2.replace(":", "")) + bytes.fromhex(a1.replace(":", "")) + (seq << 4).to_bytes(2, "little")
    p += body
    return p + m.fcs(p)


STA, AP = "02:00:00:00:00:02", "02:00:00:00:00:01"


@pytest.mark.parametrize("rate", [6, 9, 12, 18, 24, 36, 48, 54])
def test_all_legacy_rates_decode(rate):
    psdu = mac(2, 0, AP, STA, bytes(range(80)))
    x = np.concatenate([np.zeros(400), m.tx_frame(psdu, rate), np.zeros(400)])
    y = m.apply_channel(x, np.array([1, 0.3j, 0.1]), cfo_hz=40e3, snr_db=32, rng=rate)
    fr = [f for f in m.Receiver(data_rates=tuple(m.RATE_BITS)).run(y) if f.sig_ok]
    assert len(fr) == 1 and fr[0].rate == rate and fr[0].fcs_ok
    assert fr[0].header["addr2"] == STA


@pytest.mark.parametrize("short,rate", [(False, 1), (False, 2), (True, 2)])
def test_dsss_preambles_and_chained_ack(short, rate):
    rng = np.random.default_rng(1)
    x1 = am.tx_dsss(mac(0, 4, "ff:ff:ff:ff:ff:ff", STA, bytes(20)), rate, short)
    x2 = am.tx_dsss(mac(1, 13, STA), rate, short)
    y = np.concatenate([np.zeros(30000), x1, np.zeros(600), x2 * np.exp(0.7j), np.zeros(30000)])
    y = y * np.exp(2j * np.pi * 12e3 / 60e6 * np.arange(len(y)))
    y = y + 0.05 * (rng.standard_normal(len(y)) + 1j * rng.standard_normal(len(y)))
    fr = am.DsssRx().run(y.astype(np.complex64))
    assert [(f.preamble, f.rate, f.fcs_ok) for f in fr] == [("short" if short else "long", rate, True)] * 2
    assert fr[0].t0_60 == 30000 and fr[0].end == 30000 + len(x1) and fr[1].t0_60 == 30000 + len(x1) + 600
    assert abs(fr[0].cfo_hz - 12e3) < 300
    assert fr[0].header["subtype"] == 4 and fr[1].header["subtype"] == 13


def test_census_measures_sifs(tmp_path):
    """OFDM 24M data -> ACK 16.0 us later, DSSS 1M data -> DSSS ACK 10.0 us later, on channel 1 at -17 MHz."""
    rng = np.random.default_rng(5)
    n = 60 * 12000                                  # 12 ms at 60 MS/s
    x = np.zeros(n, complex)

    def put_ofdm(psdu, rate, at60):
        s = sps.resample_poly(m.tx_frame(psdu, rate), 3, 1)
        x[at60:at60 + len(s)] += s * 0.7
        return at60 + len(s)

    a = 60 * 1000
    e = put_ofdm(mac(2, 8, AP, STA, bytes(200), seq=7), 24, a)
    put_ofdm(mac(1, 13, STA), 6, e + 60 * 16)
    b = 60 * 5000
    d1 = am.tx_dsss(mac(2, 0, STA, AP, bytes(40), flags=2, seq=9), 1)
    x[b:b + len(d1)] += 0.25 * d1
    d2 = am.tx_dsss(mac(1, 13, AP), 1)
    x[b + len(d1) + 600:b + len(d1) + 600 + len(d2)] += 0.25 * d2
    x = x * np.exp(2j * np.pi * (-17e6 + 5e3) / 60e6 * np.arange(n))
    x = 1500 * x + 4 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    arr = np.stack([np.round(x.real), np.round(x.imag)], 1).clip(-2048, 2047).astype(np.int16)
    p = tmp_path / "syn.npy"
    np.save(p, arr)
    recs = am.census_file(str(p))
    kinds = [(r.phy, r.kind) for r in recs if r.fcs_ok]
    assert ("ofdm", "qos-data") in kinds and ("dsss-long", "data") in kinds and kinds.count(("ofdm", "ack")) == 1
    labels, _, _ = am.classify(recs)
    pr = am.pair_responses(recs, labels)
    o = [q for q in pr if q["elicit_phy"] == "ofdm"]
    dd = [q for q in pr if q["elicit_phy"] == "dsss-long"]
    assert len(o) == 1 and len(dd) == 1
    assert abs(o[0]["gap_us"] - 16.0) <= 0.06 and o[0]["ra_match"]
    assert abs(dd[0]["gap_us"] - 10.0) <= 0.06 and dd[0]["ra_match"]
    assert abs(o[0]["egap_us"] - 16.0) < 0.5 and abs(dd[0]["egap_us"] - 10.0) < 0.5
