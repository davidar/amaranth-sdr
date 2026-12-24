"""Measurements behind DSSS_NOTES.md: resampling choice, sensitivity, carrier offset and timing tolerance.

    python -m amaranth_wifi.dsss_eval resampler      # float study: 60 MS/s matched filter vs 22 MS/s polyphase vs 20 MS/s
    python -m amaranth_wifi.dsss_eval sweep [N]      # fixed model: FCS-ok fraction vs SNR, 1 and 2 Mbit/s
    python -m amaranth_wifi.dsss_eval cfo            # fixed model: FCS-ok vs carrier offset at a fixed SNR
    python -m amaranth_wifi.dsss_eval mask           # DsssTx spectrum against the clause 15.4.5.5 mask
    python -m amaranth_wifi.dsss_eval capture [N]    # capture=True: ACKs inside a frame, and lone frames paired

SNR convention: signal power over noise power in 11 MHz (the chip rate), i.e. Ec/N0 per chip. Eb/N0 at 1 Mbit/s is
SNR + 10.41 dB (processing gain 11). The noise is added at 60 MS/s, where its power in 11 MHz is sigma^2 x 11/60.
"""
from __future__ import annotations

import sys

import numpy as np

from . import dsss_fixed as D
from .model import fcs

MAC = bytes.fromhex("020000000001")
STA = bytes.fromhex("0a294dd8b458")


def data_frame(n_body, rng, ra=MAC):
    body = bytes([0x08, 0x01, 0x2c, 0x00]) + ra + STA + ra + bytes([0x10, 0x00]) + \
        bytes(rng.integers(0, 256, n_body, dtype=np.uint8))
    return body + fcs(body)


def channel(x, snr_db, rng, cfo_hz=0.0, toff=0, pre=2400, post=2400, taps=None, phase=None):
    """Complex 60 MS/s waveform -> int 12-bit I/Q with AWGN at snr_db (11 MHz), CFO, integer delay."""
    x = np.concatenate([np.zeros(pre + toff, complex), np.asarray(x, complex), np.zeros(post, complex)])
    if taps is not None:
        x = np.convolve(x, taps)[:len(x)]
    p = np.mean(np.abs(x[pre + toff:-post]) ** 2)
    n = np.arange(len(x))
    ph = rng.uniform(0, 2 * np.pi) if phase is None else phase
    x = x * np.exp(1j * (2 * np.pi * cfo_hz / 60e6 * n + ph))
    sig2 = p / 10 ** (snr_db / 10) * 60 / 11
    x = x + np.sqrt(sig2 / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    return (np.clip(np.round(x.real), -2048, 2047).astype(np.int64), np.clip(np.round(x.imag), -2048, 2047).astype(np.int64))


def fcs_rate(rate, short, snr_db, n=40, n_body=76, cfo_hz=0.0, seed=1, taps=None, toff_rand=True, **kw):
    rng = np.random.default_rng(seed)
    ok = 0
    for k in range(n):
        psdu = data_frame(n_body, rng)
        oi, oq = D.tx_frame(psdu, rate, short)
        i, q = channel(oi + 1j * oq, snr_db, rng, cfo_hz, int(rng.integers(0, 60)) if toff_rand else 0, taps=taps)
        rx = D.receive60(i, q, 0, mac=MAC, **kw)
        ok += any(f.fcs_ok and f.psdu == psdu for f in rx.frames)
    return ok / n


# ------------------------------------------------------------------------------------- resampler study (float)
def resampler_study(snrs=(-5, -4, -3, -2, -1), nsym=30000, seed=1):
    """DBPSK bit error rate of three front ends on the same shaped DSSS signal (float, known frame, timing from
    the energy profile): 60 MS/s matched filter (the shaped symbol itself), 22 MS/s (resample_poly 11/30, 2
    samples per chip, +-1 Barker taps), 20 MS/s (the OFDM receiver's third-band /3, +-1 taps per sample centre).
    Each with one phase ('one') and the masked differential rake ('rake')."""
    from scipy import signal as sps
    from . import fixed as fx
    rng = np.random.default_rng(seed)
    W = D.symbol_waveform()
    B = np.array(D.BARKER, float)
    res = {}
    for snr in snrs:
        bits = rng.integers(0, 2, nsym)
        a = np.exp(1j * np.pi * np.cumsum(bits))
        x = np.zeros(60 * (nsym + 2), complex)
        for m, v in enumerate(a):
            x[60 * m:60 * m + 180] += v * W
        x = np.concatenate([np.zeros(301), x, np.zeros(300)])
        p = np.mean(np.abs(x[400:-400]) ** 2)
        y = x + np.sqrt(p / 10 ** (snr / 10) * 60 / 11 / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
        row = {}
        for kind in ("60", "22", "20"):
            if kind == "60":
                z, sps_, c = y, 60, W[60:120]
            elif kind == "22":
                z, sps_, c = sps.resample_poly(y, 11, 30), 22, np.repeat(B, 2)
            else:
                z, sps_, c = np.convolve(y, fx.DEC_H / (1 << 17))[33::3], 20, np.array(D.COEF, float)
            corr = np.convolve(z, c[::-1])[:len(z)]
            nS = len(corr) // sps_
            E = np.mean(np.abs(corr[:nS * sps_].reshape(nS, sps_)), axis=0)
            sh = (int(np.argmax(E)) - sps_ // 2) % sps_
            C = corr[sh:sh + (nS - 1) * sps_].reshape(nS - 1, sps_)
            E = np.mean(np.abs(C), axis=0)
            pk = int(np.argmax(E))
            mask = (E - E.min()) >= 0.5 * (E[pk] - E.min())
            for name, d in (("one", C[1:, pk] * np.conj(C[:-1, pk])),
                            ("rake", np.sum(C[1:, mask] * np.conj(C[:-1, mask]), axis=1))):
                hb = (d.real < 0).astype(int)
                k = len(hb) - 30
                row[f"{kind}-{name}"] = min(float(np.mean(hb[20:k] != bits[20 + s:k + s])) for s in range(-6, 12))
        res[snr] = row
    return res


def capture_ack(strong_db, n=24, seed=0, capture=True, weak_snr=10, n_body=60, at_us=450):
    """FCS-good ACKs out of n when an ACK strong_db above a weak_snr-dB 1 Mbit/s frame starts at_us into it, at a
    random sub-microsecond timing (model, capture on or off; the same waveforms for the same seed)."""
    rng = np.random.default_rng(seed)
    got = 0
    ack = D.ack_psdu(MAC, 0)
    for _ in range(n):
        weak = D.tx_frame_any(data_frame(n_body, rng), 0, scale=120.0)
        x2 = D.tx_frame_any(ack, 0, scale=120.0) * 10 ** (strong_db / 20)
        o = at_us * 60 + int(rng.integers(0, 60))
        x = np.zeros(max(len(weak), o + len(x2)), complex)
        x[:len(weak)] += weak
        x[o:o + len(x2)] += x2
        snr = weak_snr + 10 * np.log10(np.mean(np.abs(x) ** 2) / np.mean(np.abs(weak) ** 2))
        i, q = channel(x, snr, rng)
        rx = D.receive60(i, q, 0, mac=MAC, capture=capture)
        got += any(f.fcs_ok and f.psdu == ack for f in rx.frames)
    return got


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    what = argv[0] if argv else "sweep"
    if what == "resampler":
        r = resampler_study()
        keys = list(next(iter(r.values())).keys())
        print("SNR(11MHz)  " + "  ".join(f"{k:>9}" for k in keys) + "   theory(DBPSK diff)")
        for snr, row in r.items():
            th = 0.5 * np.exp(-10 ** ((snr + 10.41) / 10))
            print(f"{snr:>6}      " + "  ".join(f"{row[k]:9.2e}" for k in keys) + f"   {th:9.2e}")
    elif what == "sweep":
        n = int(argv[1]) if len(argv) > 1 else 40
        for rate, short in ((0, False), (1, False), (1, True)):
            for snr in (-6, -5, -4, -3, -2, -1, 0, 1, 2, 3, 4, 5, 6):
                print(rate, short, snr, fcs_rate(rate, short, snr, n=n), flush=True)
    elif what == "sens1024":
        # clause 15.4.6.2: PER < 8 % at 1024 octets, 2 Mbit/s
        n = int(argv[1]) if len(argv) > 1 else 25
        for snr in (3, 4, 5, 6, 7, 8):
            print(1, snr, fcs_rate(1, False, snr, n=n, n_body=1024 - 28), flush=True)
    elif what == "cfo":
        for rate in (0, 1):
            for cfo in (-150e3, -100e3, -70e3, -40e3, 0, 40e3, 70e3, 100e3, 150e3):
                print(rate, cfo, fcs_rate(rate, False, 6 if rate else 2, n=20, cfo_hz=cfo), flush=True)
    elif what == "capture":
        n = int(argv[1]) if len(argv) > 1 else 40
        for dd in (0, 3, 6, 10, 20):
            print("ack", dd, "dB:", capture_ack(dd, n, seed=dd, capture=False), capture_ack(dd, n, seed=dd), "of", n,
                  flush=True)
        for rate, short, snr in ((0, False, -1), (0, False, 0), (0, False, 1), (1, False, 3), (1, False, 4),
                                 (1, True, 4)):
            print("lone", rate, short, snr, fcs_rate(rate, short, snr, n=n), fcs_rate(rate, short, snr, n=n,
                                                                                      capture=True), flush=True)
    elif what == "mask":
        rng = np.random.default_rng(0)
        psdu = bytes(rng.integers(0, 256, 1500, dtype=np.uint8))
        for rate in (0, 1):
            oi, oq = D.tx_frame(psdu, rate)
            m30, m50, f, db = D.mask_check(oi, oq)
            print(f"rate {D.RATE_MBPS[rate]}: margin to -30 dBr {m30:.1f} dB, to -50 dBr {m50:.1f} dB, "
                  f"peak |x| {max(np.abs(oi).max(), np.abs(oq).max())}, rms/axis {np.sqrt(np.mean(oi.astype(float)**2)):.0f}")


if __name__ == "__main__":
    main()
