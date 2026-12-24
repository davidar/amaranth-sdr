"""NIST SP 800-90B helpers for a binary noise source (numpy): health-test cutoffs, the health tests as RingOscTrng
runs them, quick entropy estimates, the restart sanity check, and files for NIST's own assessment tools.

The estimates here (most common value, Markov) are two of the ten in SP 800-90B section 6.3 and give a quick figure
while measuring. An assessment is NIST's SP800-90B_EntropyAssessment suite (`ea_non_iid`, `ea_iid`, `ea_restart`,
https://github.com/usnistgov/SP800-90B_EntropyAssessment) run on the saved bits: `write_symbols` and
`write_restart_matrix` produce its input files. docs/TRNG_NOTES.md has a worked measurement.

Bit arrays are numpy uint8 arrays of 0 / 1 in time order. Several functions take `seg`: the length of contiguous
segments (a dump made of separate bursts); lagged statistics never pair bits across a segment boundary.
"""
import math
import numpy as np

__all__ = ["rct_cutoff", "apt_cutoff", "critbinom_upper", "health_tests", "mcv_entropy", "markov_entropy",
           "serial_corr", "spectrum_peak", "longest_run", "restart_test", "write_symbols", "write_restart_matrix",
           "segments"]


def critbinom_upper(n, p, alpha):
    """Smallest c with P(X >= c) <= alpha for X ~ Binomial(n, p): 1 + Excel's CRITBINOM(n, p, 1 - alpha), the form
    SP 800-90B uses for its cutoffs."""
    if p <= 0: return 1
    if p >= 1: return n + 1
    lt = [math.lgamma(n + 1) - math.lgamma(i + 1) - math.lgamma(n - i + 1) + i * math.log(p) + (n - i) * math.log1p(-p)
          for i in range(n + 1)]
    tail = 0.0
    for i in range(n, -1, -1):
        tail += math.exp(lt[i])
        if tail > alpha: return i + 1
    return 0


def rct_cutoff(h, alpha_log2=30):
    """SP 800-90B 4.4.1 repetition count cutoff for min-entropy h per sample and false-positive rate 2^-alpha_log2:
    1 + ceil(alpha_log2 / h). h = 0.5, alpha 2^-30 gives 61 (RingOscTrng's default)."""
    return 1 + math.ceil(alpha_log2 / h)


def apt_cutoff(h, window=1024, alpha_log2=30):
    """SP 800-90B 4.4.2 adaptive proportion cutoff: 1 + CRITBINOM(window, 2^-h, 1 - 2^-alpha_log2). h = 0.5 with a
    1024-sample window and alpha 2^-30 gives 810 (RingOscTrng's default)."""
    return critbinom_upper(window, 2.0 ** -h, 2.0 ** -alpha_log2)


def segments(bits, seg=None):
    """Split a bit array into contiguous segments of length seg (the last one may be shorter). seg None: one."""
    if not seg or seg >= len(bits): return [bits]
    n = len(bits) // seg * seg
    return list(bits[:n].reshape(-1, seg)) + ([bits[n:]] if n < len(bits) else [])


def health_tests(bits, rct_cutoff=61, apt_window=1024, apt_cutoff=810):
    """The repetition count and adaptive proportion tests as RingOscTrng runs them in gateware: APT windows back to
    back from the first bit (the last, partial one included), a window's first bit is the value counted and counts
    itself. Returns failure counts (a run of rct_cutoff or more identical bits is one RCT failure, a window whose count
    reaches apt_cutoff one APT failure; the gateware's flags are sticky, so any failure sets them) and rct_first /
    apt_first, the index of the bit at which the first failure is reached (the bit after which the gateware raises its
    flag), or None."""
    bits = np.asarray(bits, dtype=np.uint8)
    n = len(bits)
    rct, rct_first = 0, None
    if n:
        d = np.flatnonzero(np.diff(bits.astype(np.int8)))
        starts = np.concatenate(([0], d + 1))
        runs = np.diff(np.concatenate((starts, [n])))
        hit = np.flatnonzero(runs >= rct_cutoff)
        rct = len(hit)
        if rct: rct_first = int(starts[hit[0]] + rct_cutoff - 1)
    apt, apt_first, worst = 0, None, 0
    for w0 in range(0, n, apt_window):
        w = bits[w0:w0 + apt_window]
        cum = np.cumsum(w == w[0])
        worst = max(worst, int(cum[-1]))
        if cum[-1] >= apt_cutoff:
            apt += 1
            if apt_first is None: apt_first = int(w0 + np.argmax(cum >= apt_cutoff))
    return {"rct_failures": int(rct), "apt_failures": apt, "rct_first": rct_first, "apt_first": apt_first,
            "apt_worst_count": worst, "apt_windows": -(-n // apt_window),
            "rct_cutoff": rct_cutoff, "apt_window": apt_window, "apt_cutoff": apt_cutoff}


def mcv_entropy(bits):
    """SP 800-90B 6.3.1 most common value estimate, min-entropy per bit (99 % upper bound on the MCV probability)."""
    bits = np.asarray(bits, dtype=np.uint8)
    n = len(bits); c1 = int(bits.sum()); p = max(c1, n - c1) / n
    pu = min(1.0, p + 2.576 * math.sqrt(p * (1 - p) / (n - 1)))
    return -math.log2(pu)


def markov_entropy(bits, seg=None):
    """SP 800-90B 6.3.3 Markov estimate for binary data, min-entropy per bit (transitions counted inside segments).
    Returns (h, transition probabilities)."""
    bits = np.asarray(bits, dtype=np.uint8)
    n = len(bits); p1 = int(bits.sum()) / n; p0 = 1 - p1
    t = np.zeros((2, 2))
    for s in segments(bits, seg):
        if len(s) > 1:
            t += np.bincount(s[:-1].astype(np.int64) * 2 + s[1:], minlength=4).reshape(2, 2)
    r0, r1 = t[0].sum(), t[1].sum()
    p00, p01 = (t[0, 0] / r0, t[0, 1] / r0) if r0 else (0.0, 0.0)
    p10, p11 = (t[1, 0] / r1, t[1, 1] / r1) if r1 else (0.0, 0.0)
    cand = [p0 * p00 ** 127, p0 * p01 ** 64 * p10 ** 63, p0 * p01 * p11 ** 126,
            p1 * p10 * p00 ** 126, p1 * p10 ** 64 * p01 ** 63, p1 * p11 ** 127]
    pmax = max(cand)
    h = min(-math.log2(pmax) / 128, 1.0) if pmax > 0 else 1.0
    return h, {"p0": p0, "p1": p1, "p00": p00, "p01": p01, "p10": p10, "p11": p11}


def serial_corr(bits, lags=32, seg=None):
    """Autocorrelation coefficients at lags 1..lags (pairs inside segments only) and the number of pairs per lag, for
    a bound: |r| < 4.5 / sqrt(pairs) per lag is about a 1e-5 false alarm each."""
    x = np.asarray(bits, dtype=np.float64)
    m, v = x.mean(), x.var()
    out = []
    for k in range(1, lags + 1):
        num, cnt = 0.0, 0
        for s in segments(x, seg):
            if len(s) > k:
                num += float(np.dot(s[:-k] - m, s[k:] - m)); cnt += len(s) - k
        out.append(num / cnt / v if cnt and v > 0 else (1.0 if v == 0 else 0.0))
    return out, (sum(max(0, len(s) - lags) for s in segments(x, seg)) or 1)


def spectrum_peak(bits, seg=2048):
    """Averaged periodogram over segments: the largest bin over the mean bin and its period in bits. A periodic
    component (rings locked to each other or to the clock) stands out; white noise stays under `threshold`
    (1 + 7 / sqrt(segments))."""
    bits = np.asarray(bits, dtype=np.uint8)
    n = (len(bits) // seg) * seg
    if n < seg: seg = n = len(bits)
    if n < 64: return None
    x = bits[:n].astype(np.float64).reshape(-1, seg); x = x - x.mean()
    p = (np.abs(np.fft.rfft(x, axis=1)) ** 2).mean(axis=0)[1:]
    thr = 1 + 7 / math.sqrt(x.shape[0])
    if p.mean() == 0: return {"peak_ratio": 0.0, "period_bits": None, "segments": int(x.shape[0]), "threshold": thr}
    k = int(np.argmax(p))
    return {"peak_ratio": float(p[k] / p.mean()), "period_bits": float(seg / (k + 1)), "segments": int(x.shape[0]),
            "threshold": thr}


def longest_run(bits):
    bits = np.asarray(bits, dtype=np.uint8)
    if len(bits) == 0: return 0
    d = np.flatnonzero(np.diff(bits.astype(np.int8)))
    return int(np.diff(np.concatenate(([-1], d, [len(bits) - 1]))).max())


def restart_test(rows, h, alpha=0.01, discard=0):
    """SP 800-90B 3.1.4.3 restart sanity check on a (restarts x bits) matrix: row i = the bits after restart i.
    h: the min-entropy per bit claimed. A column whose most common value occurs at least `col_cutoff` times still
    remembers the start state; `settle_bits` is one past the last such column (after `discard` leading columns are
    dropped). `pass` is the sanity check's verdict (no column and no row over its cutoff)."""
    m = np.asarray(rows, dtype=np.uint8)
    if discard: m = m[:, discard:]
    R, C = m.shape
    h = max(min(h, 1.0), 1e-3)
    p = 2.0 ** -h
    a = alpha / (R + C)
    col_cut, row_cut = critbinom_upper(R, p, a), critbinom_upper(C, p, a)
    c1 = m.sum(axis=0); cm = np.maximum(c1, R - c1)
    r1 = m.sum(axis=1); rm = np.maximum(r1, C - r1)
    over = np.flatnonzero(cm >= col_cut)
    return {"restarts": R, "bits": C, "h_claimed": h, "col_cutoff": col_cut, "row_cutoff": row_cut,
            "col_failures": int((cm >= col_cut).sum()), "row_failures": int((rm >= row_cut).sum()),
            "col_max": int(cm.max()), "row_max": int(rm.max()), "discarded": discard,
            "settle_bits": int(over[-1]) + 1 if len(over) else 0,
            "pass": bool((cm < col_cut).all() and (rm < row_cut).all())}


def write_symbols(path, bits):
    """One symbol per byte (0 / 1), the input format of ea_non_iid / ea_iid with bits_per_symbol 1."""
    np.asarray(bits, dtype=np.uint8).tofile(path)


def write_restart_matrix(path, rows, discard=0, size=1000):
    """The ea_restart input: a size x size matrix of symbols, row-major (restart i, then sample j), one per byte;
    `discard` leading columns dropped first. Raises if there are fewer than size restarts or columns."""
    m = np.asarray(rows, dtype=np.uint8)[:, discard:]
    if m.shape[0] < size or m.shape[1] < size:
        raise ValueError(f"restart matrix {m.shape} is smaller than {size} x {size}")
    np.ascontiguousarray(m[:size, :size]).tofile(path)
