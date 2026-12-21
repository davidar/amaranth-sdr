# SPDX-License-Identifier: MIT
"""Band power (amaranth_dsp.bandpower) against the 802.15.4 and BLE receivers: a band code means what a frame RSSI
code means on the same source. It lives outside amaranth-dsp because it needs the 802.15.4 and BLE receiver models. The package's own test proves BankPower == bank_model bit for bit; this one
checks bank_model's codes against ZigbeeRx's and BleRx's RSSI models for the same steady tones and noise.

Worked for one level, a tone of amplitude A = 1000 on the bank's output bus:
  802.15.4: x = A^2 >> 6 = 15625; ZigbeeRx's EMA settles at acc >> 6 = x; code (13 - 2) * 8 + 7 = 95 on both.
  BLE:      BleRx's CORDIC returns about 4K * A = 6587, its EMA (alpha 1/16) settles 0-15 LSBs under that; the band
            word reports 6586 - 8; code (12 - 2) * 8 + 4 = 84 on both.
"""
import math
import numpy as np
import pytest

from amaranth_dsp.bandpower import bank_model, CORDIC_K
from amaranth_dsp.logenc import log_encode_np
from amaranth_ieee802154 import model as zm
from amaranth_ble import model as bm


def tone(A, n, f=0.013, ph=0.0):
    t = np.arange(n)
    return np.round(A * np.cos(2 * np.pi * f * t + ph)) + 1j * np.round(A * np.sin(2 * np.pi * f * t + ph))


def zig_rssi(z, n=3000):
    """ZigbeeRx's RSSI code for a steady input z (complex samples at the receiver input)."""
    r = zm._Rssi(np.real(z).astype(np.int64), np.imag(z).astype(np.int64))
    return r.at(n - 1)


def ble_rssi(z, n=3000):
    """BleRx's RSSI code for a steady input: EMA (alpha 1/16) of the CORDIC magnitude, log-encoded."""
    _, mag = bm.cordic(np.real(z).astype(np.int64), np.imag(z).astype(np.int64))
    e = 0
    for v in mag[:n]:
        e = e + ((int(v) - e) >> 4)
    return log_encode_np(e)


ZAMPS = [0, 1, 3, 10, 30, 100, 300, 1000, 3000, 10000, 23000]
BAMPS = [0] + [int(round(v)) for v in np.logspace(0, math.log10(30000), 28)]


@pytest.mark.parametrize("kind", ["zigbee", "ble"])
def test_band_codes_match_receiver_rssi(kind):
    amps = ZAMPS if kind == "zigbee" else BAMPS
    p, L = 6, 8
    frames = np.stack([tone(A, 3 << L, f=0.011 + 0.003 * k, ph=k) for k, A in enumerate(amps)], axis=1)
    got = bank_model(frames, p, L, magnitude=(kind == "ble"))[2]
    rssi = zig_rssi if kind == "zigbee" else ble_rssi
    for k, A in enumerate(amps):
        r = rssi(tone(A, 3000, f=0.011 + 0.003 * k, ph=k))
        if A < 10: continue                                    # codes under ~25: below any real noise floor
        assert abs(got[k][0] - r) <= 1, (kind, A, r, got[k])
        assert abs(got[k][1] - r) <= 1, (kind, A, r, got[k])


def test_ble_noise_reads_rms_over_mean_magnitude():
    """For noise the BLE band code is rms amplitude, the receiver's EMA the mean magnitude: sqrt(pi/4) = +1.05 dB."""
    rng = np.random.default_rng(3)
    n = 3 << 8
    noise = np.round(rng.normal(size=n) * 400 / math.sqrt(2)) + 1j * np.round(rng.normal(size=n) * 400 / math.sqrt(2))
    got = bank_model(noise[:, None], 6, 8, magnitude=True)[2][0][0]
    _, mag = bm.cordic(np.real(noise).astype(np.int64), np.imag(noise).astype(np.int64))
    d = got - log_encode_np(int(mag.mean()))
    assert 0 <= d <= 3, d


def test_cordic_model_gain_is_k():
    _, mag = bm.cordic(np.array([10000]), np.array([0]))
    assert abs(mag[0] / 40000 - CORDIC_K) < 1e-3
