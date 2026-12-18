"""Sensitivity sweep of the bit-exact receiver model (the HDL matches it event for event; see
test_rx.py). Run: venv/bin/python -m amaranth_ieee802154.sweep [frames per point]"""
import sys

import numpy as np

from amaranth_ieee802154 import model as M


def per(rng, ecn0, cfo, nframes, length=20, dbfs=-12.0, ppm=0.0):
    ok = 0
    for _ in range(nframes):
        psdu = M.make_psdu(rng, length)
        i, q, _ = M.make_rx_samples(rng, [M.ppdu(psdu)], cfo=cfo * rng.choice([-1, 1]),
                                    ecn0_db=ecn0, dbfs=dbfs, ppm=ppm * rng.choice([-1, 1]))
        fr = M.frames_from_events(M.rx_model(i, q))
        ok += any(f[2] == psdu and f[3] == 1 for f in fr)
    return 1 - ok / nframes


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 200
    rng = np.random.default_rng(2026_12_02)
    snrs = [0, 1, 2, 3, 4, 5, 6]
    print(f"PER, 20-byte PSDU, {n} frames/point, Ec/N0 in dB (chip energy / complex noise PSD)")
    print("cfo_kHz ppm   " + " ".join(f"{s:>6}" for s in snrs))
    for cfo, ppm in ((0, 0), (100e3, 0), (200e3, 0), (200e3, 80)):
        row = [per(rng, s, cfo, n, ppm=ppm) for s in snrs]
        print(f"{cfo / 1e3:7.0f} {ppm:3.0f}   " + " ".join(f"{p:6.3f}" for p in row))
    print("127-byte PSDU, 200 kHz, 80 ppm:",
          " ".join(f"{s}dB:{per(rng, s, 200e3, n // 4, length=127, ppm=80):.3f}" for s in (4, 5, 6, 8)))
    print("-30 dBFS / -3 dBFS at 5 dB, 200 kHz:",
          per(rng, 5, 200e3, n // 2, dbfs=-30), per(rng, 5, 200e3, n // 2, dbfs=-3))
    nn = 20_000_000
    i, q = M.noise_only(rng, nn)
    ev = M.rx_model(i, q)
    print(f"noise only, {nn / 10e6:.1f} s of air: {sum(e[0] == 'sof' for e in ev)} sof, "
          f"{sum(e[0] == 'eof' and e[1] for e in ev)} crc_ok")


if __name__ == "__main__":
    main()
