# SPDX-License-Identifier: MIT
"""Requirements of spec section 14: the logged SNR and the Modem bundle."""

import numpy as np
import pytest

from amaranth_lora import Modem, model, rx, tx


def _awgn(x, fs, bw, snr_db, rs, pad):
    x = np.concatenate([np.zeros(pad), x, np.zeros(pad)])
    noise = (rs.standard_normal(len(x)) + 1j * rs.standard_normal(len(x))) / np.sqrt(2)
    return x + noise * np.sqrt(10 ** (-snr_db / 10) * fs / bw)


@pytest.mark.parametrize("sf,bw", [(7, 125e3), (9, 125e3), (11, 250e3)])
def test_logged_snr_tracks_the_channel_snr(sf, bw):
    """Spec 14.2: within 1 dB from -5 to +5 dB, 1.5 dB at +10, monotone, within 4 dB at +20 dB."""
    rs = np.random.default_rng(sf)
    fs = 4 * bw
    got = []
    for snr in (-5, 0, 5, 10, 20):
        x = tx.frame_iq(bytes(range(24)), sf, bw, fs)
        fr = rx.receive(_awgn(x, fs, bw, snr, rs, 8 << sf), fs, sf, bw)
        assert len(fr) == 1 and fr[0].ok
        got.append(fr[0].snr_db)
        assert abs(fr[0].snr_db - snr) <= {-5: 1.0, 0: 1.0, 5: 1.0, 10: 1.5, 20: 4.0}[snr], (snr, fr[0].snr_db)
    assert got == sorted(got)


def test_modem_round_trip_and_fields():
    m = Modem(sf=11, bw=250e3, cr=1, sync_word=0x2B, preamble=16, signed_sync=True, long_interleaving=True)
    assert m.n == 2048 and m.cr_field == 5 and not m.ldro_enabled
    assert m.sync_ids() == (16, 2008)
    pl = bytes(range(42))
    ids = m.encode(pl)
    assert len(ids) == m.payload_symbols(len(pl)) == 47
    d = m.decode(ids)
    assert d.ok and d.payload == pl and d.long_interleaving
    fs = 2 * m.bw
    x = m.frame_iq(pl, fs, t0_chips=-3 * m.n)
    assert abs(len(x) / fs - (m.airtime_s(len(pl)) + 3 * m.symbol_s)) < 1 / fs + 1e-9
    fr = m.receive(np.concatenate([x, np.zeros(4 * m.n)]), fs)
    assert len(fr) == 1 and fr[0].ok and fr[0].payload == pl and fr[0].sync_ids == (16, 2008)


def test_modem_ldro_follows_the_symbol_time():
    assert Modem(sf=12, bw=125e3).ldro_enabled and not Modem(sf=12, bw=500e3).ldro_enabled
    assert Modem(sf=7, bw=125e3, ldro=True).ldro_enabled
    m = Modem(sf=12, bw=125e3, cr=4)
    assert m.payload_symbols(10) == model.n_payload_symbols(12, 10, 4, True, True)
