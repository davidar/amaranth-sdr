"""sp80090b: cutoffs against the values SP 800-90B's formulas give, the health tests on constructed sequences, the
estimators on sources of known entropy, the restart check, and the NIST tool file formats."""
import math
import numpy as np
import pytest

from amaranth_crypto import sp80090b as S


def test_cutoffs():
    assert S.rct_cutoff(0.5) == 61 and S.rct_cutoff(1.0) == 31 and S.rct_cutoff(0.88) == 36
    assert S.apt_cutoff(0.5) == 810
    # critbinom_upper is the smallest c with P(X >= c) <= alpha: check both sides of the boundary directly
    n, p, a = 1024, 2 ** -0.5, 2.0 ** -30
    c = S.critbinom_upper(n, p, a)
    tail = lambda c: sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(c, n + 1))
    assert tail(c) <= a < tail(c - 1)


def test_health_tests_on_constructed_sequences():
    x = np.tile([0, 1], 5000).astype(np.uint8)
    assert S.health_tests(x)["rct_failures"] == 0 and S.health_tests(x)["apt_failures"] == 0
    y = x.copy(); y[100:161] = 1                                   # a run of 61 (or 62 with a neighbour)
    assert S.health_tests(y)["rct_failures"] == 1
    z = x.copy(); z[1024:2048] = 1; z[1024 + 900:2048] = np.tile([0, 1], 62)
    h = S.health_tests(z)
    assert h["apt_failures"] == 1 and h["apt_worst_count"] >= 810


def test_estimators():
    rng = np.random.default_rng(1)
    fair = rng.integers(0, 2, 1_000_000).astype(np.uint8)
    assert S.mcv_entropy(fair) > 0.99 and S.markov_entropy(fair)[0] > 0.99
    biased = (rng.random(1_000_000) < 0.75).astype(np.uint8)       # H_min = -log2(0.75) = 0.415
    assert abs(S.mcv_entropy(biased) - 0.415) < 0.01
    sticky = np.cumsum(rng.random(1_000_000) < 0.2) % 2             # p(stay) 0.8: Markov sees it, MCV does not
    assert S.mcv_entropy(sticky.astype(np.uint8)) > 0.99 and S.markov_entropy(sticky.astype(np.uint8))[0] < 0.4
    r, pairs = S.serial_corr(sticky.astype(np.uint8), lags=2)
    assert abs(r[0] - 0.6) < 0.01 and pairs > 0
    per = np.tile([1, 1, 0, 1, 0, 0, 0, 1], 4096).astype(np.uint8)  # period 8: the spectrum shows it
    sp = S.spectrum_peak(per)
    k = 8 / sp["period_bits"]                                      # the fundamental or a harmonic
    assert sp["peak_ratio"] > sp["threshold"] and abs(k - round(k)) < 1e-9
    assert S.spectrum_peak(fair)["peak_ratio"] < S.spectrum_peak(fair)["threshold"]
    assert S.longest_run(np.array([0, 1, 1, 1, 0], np.uint8)) == 3


def test_restart_test():
    rng = np.random.default_rng(2)
    m = rng.integers(0, 2, (1000, 1000)).astype(np.uint8)
    assert S.restart_test(m, 0.9)["pass"]
    m[:, :5] = 1                                                    # the start state visible for 5 samples
    m[::3, 3:5] ^= 1                                                # fading out
    r = S.restart_test(m, 0.9)
    assert not r["pass"] and r["settle_bits"] == 5
    assert S.restart_test(m, 0.9, discard=5)["pass"]


def test_files(tmp_path):
    bits = np.array([0, 1, 1, 0, 1], np.uint8)
    S.write_symbols(tmp_path / "s.bin", bits)
    assert (tmp_path / "s.bin").read_bytes() == bytes([0, 1, 1, 0, 1])
    m = np.random.default_rng(3).integers(0, 2, (1001, 1003)).astype(np.uint8)
    S.write_restart_matrix(tmp_path / "r.bin", m, discard=2)
    got = np.fromfile(tmp_path / "r.bin", np.uint8).reshape(1000, 1000)
    assert (got == m[:1000, 2:1002]).all()
    with pytest.raises(ValueError):
        S.write_restart_matrix(tmp_path / "x.bin", m[:999])
