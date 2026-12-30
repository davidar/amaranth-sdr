# SPDX-License-Identifier: MIT
"""Float numpy LoRa receiver for recorded complex baseband.

Structure (see NOTES.md for the choices):

1. Resample the capture to 2 samples per chip (FFT resampler, any input rate, band-limited to the LoRa channel).
2. Detect: non-overlapping symbol windows, dechirp, FFT, fold the two chirp segments' bins; a preamble is K windows
   whose peaks agree within +-1 bin.
3. Regrid so the preamble lands on bin 0, find the SFD (two windows where the down-chirp correlation wins), read
   the two sync ids from the windows before it.
4. Coarse CFO and timing from the preamble (u = CFO - tau) and down-chirp (d = CFO + tau) peaks, fractional by
   zero-padded FFT + parabolic interpolation.
5. Re-extract the frame from the raw capture with the CFO removed and the timing applied (fractional delay inside
   the resampler); refine from the residuals on the aligned grid (twice), then from the header block (its ids are
   4m+1, so its residual is known modulo 4 bins).
6. Demodulate every payload window (argmax of the folded spectrum), decode with ``model.decode``.
"""

from dataclasses import dataclass, field
from fractions import Fraction

import numpy as np

from . import model

__all__ = ["Frame", "resample", "receive", "load_cu8"]

OS = 2          # samples per chip used internally
ZP = 8          # zero-padding factor for fractional peaks
DETECT_K = 4    # windows of agreement that make a preamble
SNR_CUTOFF = 0.6  # low-pass (x BW) of the extraction the SNR is measured on (spec 14.2)


@dataclass
class Frame:
    start_s: float               # time of the first down-chirp, seconds from the capture start
    cfo_hz: float
    cfo_bins: float
    sync_ids: tuple
    snr_db: float
    ids: list
    decoded: model.Decoded
    extra: dict = field(default_factory=dict)

    @property
    def ok(self):
        return self.decoded.ok

    @property
    def payload(self):
        return self.decoded.payload

    @property
    def header(self):
        return self.decoded.header


def load_cu8(path_or_array):
    """rtl_sdr unsigned 8-bit I/Q (flat bytes or shape (n, 2)) -> complex64, value - 127.5."""
    a = np.load(path_or_array) if isinstance(path_or_array, str) else np.asarray(path_or_array)
    a = a.reshape(-1, 2).astype(np.float32) - 127.5
    return (a[:, 0] + 1j * a[:, 1]).astype(np.complex64)


def _smooth(n):
    """Smallest 2,3,5-smooth integer >= n."""
    best = None
    p5 = 1
    while p5 < 2 * n:
        p3 = p5
        while p3 < 2 * n:
            p2 = p3
            while p2 < n:
                p2 *= 2
            if best is None or p2 < best:
                best = p2
            p3 *= 3
        p5 *= 5
    return best


def resample(x, fs_in, fs_out, offset_s=0.0, cutoff_hz=None, n_out=None, freq_shift_hz=0.0):
    """Band-limited resampling by FFT. Output sample m is the input signal at time ``offset_s + m / fs_out``
    (seconds from x[0]), shifted down by ``freq_shift_hz`` and low-passed to |f| <= ``cutoff_hz`` (raised-cosine
    edge over the top 20 %). The rate ratio is taken as a fraction (denominator limited to 2^20)."""
    x = np.asarray(x, dtype=np.complex128)
    if freq_shift_hz:
        x = x * np.exp(-2j * np.pi * freq_shift_hz * np.arange(len(x)) / fs_in)
    r = Fraction(fs_out / fs_in).limit_denominator(1 << 20)
    p, q = r.denominator, r.numerator          # L_in must be a multiple of p; L_out = L_in * q / p
    L = p * _smooth(-(-(len(x) + 64) // p))
    M = L * q // p
    X = np.fft.fft(x, L)
    f = np.fft.fftfreq(L, 1.0 / fs_in)
    if offset_s:
        X *= np.exp(2j * np.pi * f * offset_s)
    lim = min(fs_in, fs_out) / 2 if cutoff_hz is None else min(cutoff_hz, fs_in / 2, fs_out / 2)
    a = np.abs(f)
    edge = 0.8 * lim
    w = np.where(a <= edge, 1.0, np.where(a >= lim, 0.0, 0.5 * (1 + np.cos(np.pi * (a - edge) / (lim - edge)))))
    X *= w
    Y = np.zeros(M, dtype=np.complex128)
    h = min(L, M) // 2
    Y[:h] = X[:h]
    Y[M - h:] = X[L - h:]
    y = np.fft.ifft(Y) * (M / L)
    if n_out is not None:
        y = y[:n_out]
    return y


def _refs(sf):
    N = 1 << sf
    tau = np.arange(N * OS) / OS
    up = np.exp(1j * 2 * np.pi * (tau * tau / (2 * N) - 0.5 * tau))
    return up, np.conj(up)


def _fold_power(X, N, zp=1):
    P = np.abs(X) ** 2
    return P[..., :N * zp] + P[..., N * zp:]


def _spectra(windows, ref, N, zp=1):
    return _fold_power(np.fft.fft(windows * ref, N * OS * zp, axis=-1), N, zp)


def _frac_peak(P, zp):
    """Circular argmax with parabolic interpolation; returns bins (float) in [0, N)."""
    n = len(P)
    m = int(np.argmax(P))
    a, b, c = P[(m - 1) % n], P[m], P[(m + 1) % n]
    den = a - 2 * b + c
    d = 0.5 * (a - c) / den if den != 0 else 0.0
    return ((m + d) / zp) % (n / zp)


def _wrap(x, N):
    """Representative of x mod N in [-N/2, N/2)."""
    return x - N * np.floor(x / N + 0.5)


def _windows(y, starts, W):
    idx = np.asarray(starts)[:, None] + np.arange(W)[None, :]
    ok = (idx >= 0) & (idx < len(y))
    out = np.zeros(idx.shape, dtype=np.complex128)
    out[ok] = y[idx[ok]]
    return out


def _max_symbols(sf, ldro):
    worst = 0
    for li in (False, True):
        for cr in (1, 2, 4):
            worst = max(worst, model.n_payload_symbols(sf, 255, cr, True, ldro, False, li, "reduced"),
                        model.n_payload_symbols(sf, 255, cr, True, ldro, False, li, "full"))
    return max(worst, model.n_payload_symbols(sf, 255, 3, True, ldro))


def _measure(z, sf, n_pre):
    """On an aligned 2-sps grid (preamble windows 0..n_pre-1, down-chirps at n_pre+2, n_pre+3): residual
    preamble peak u and down-chirp peak d, in bins, near 0."""
    N = 1 << sf
    W = N * OS
    up, dn = _refs(sf)
    pre = _windows(z, [m * W for m in range(n_pre)], W)
    u = _wrap(_frac_peak(_spectra(pre, dn, N, ZP).sum(0), ZP), N)
    dwin = _windows(z, [(n_pre + 2 + m) * W for m in range(2)], W)
    d = _wrap(_frac_peak(_spectra(dwin, up, N, ZP).sum(0), ZP), N)
    return u, d


def _demod(z, sf, start, count, drift=0.0):
    """Hard ids, peak powers and noise-per-bin per window from sample ``start``."""
    N = 1 << sf
    W = N * OS
    up, dn = _refs(sf)
    starts = [int(round(start + i * (W + OS * drift))) for i in range(count)]
    win = _windows(z, starts, W)
    P = _spectra(win, dn, N)
    ids = np.argmax(P, axis=1)
    pk = P[np.arange(count), ids]
    noise = (P.sum(1) - pk) / (N - 1)
    return ids, pk, noise


def _snr_terms(z, sf, start, count, drift=0.0):
    """Per payload window: (signal energy, noise energy per bin) on the chip-rate dechirp (spec 14.2): the
    window's chip-aligned samples times the down reference, N-point FFT; signal = peak bin and its two neighbours
    minus their share of the floor, floor = mean of the other N - 3 bins."""
    N = 1 << sf
    W = N * OS
    up, dn = _refs(sf)
    starts = [int(round(start + i * (W + OS * drift))) for i in range(count)]
    win = _windows(z, starts, W)[:, 0::OS] * dn[0::OS]
    Q = np.abs(np.fft.fft(win, axis=1)) ** 2
    r = np.arange(count)
    k = np.argmax(Q, axis=1)
    near = Q[r, k] + Q[r, (k - 1) % N] + Q[r, (k + 1) % N]
    floor = (Q.sum(1) - near) / (N - 3)
    return near - 3 * floor, floor


class _Receiver:
    def __init__(self, iq, fs, sf, bw, ldro, implicit, carrier_hz, li_ldro):
        self.raw = np.asarray(iq)
        self.fs, self.sf, self.bw = float(fs), sf, float(bw)
        self.N = 1 << sf
        self.ldro = model.ldro_auto(sf, bw) if ldro is None else ldro
        self.implicit = implicit
        self.carrier_hz = carrier_hz
        self.li_ldro = li_ldro
        self.fs2 = self.bw * OS

    def coarse(self):
        self.y = resample(self.raw, self.fs, self.fs2, cutoff_hz=0.6 * self.bw)

    def detect_from(self, start):
        """Scan non-overlapping windows from sample ``start`` of the coarse stream; return the first candidate
        window index (absolute sample) or None."""
        N, W = self.N, self.N * OS
        y = self.y
        nwin = (len(y) - start) // W
        if nwin < DETECT_K + 4:
            return None
        up, dn = _refs(self.sf)
        win = y[start:start + nwin * W].reshape(nwin, W)
        P = _spectra(win, dn, N)
        pk = np.argmax(P, axis=1)
        ratio = P.max(1) / (P.mean(1) + 1e-30)
        for i in range(nwin - DETECT_K - 3):
            ok = True
            for j in range(1, DETECT_K):
                dd = (int(pk[i + j]) - int(pk[i])) % N
                if min(dd, N - dd) > 1 or ratio[i + j] < 4:
                    ok = False
                    break
            if ok and ratio[i] >= 4:
                return start + i * W, int(pk[i])
        return None

    def acquire(self, w0):
        """From a detected window start, find the SFD and coarse CFO / timing. Returns a dict or None."""
        N, W = self.N, self.N * OS
        y = self.y
        up, dn = _refs(self.sf)
        win = _windows(y, [w0 + m * W for m in range(DETECT_K)], W)
        u0 = _wrap(_frac_peak(_spectra(win, dn, N, ZP).sum(0), ZP), N)
        g0 = w0 - int(round(u0)) * OS
        # walk forward: the SFD is the first pair of windows where the down-chirp correlation wins; stop once no
        # window has shown the preamble for a while (payload ids near bin 0 must not extend the preamble)
        limit = (len(y) - g0) // W - 2
        last, sfd, prev = -1, None, None
        for m in range(0, limit):
            wins = _windows(y, [g0 + m * W], W)
            Pu = _spectra(wins, dn, N)[0]
            pd = _spectra(wins, up, N)[0].max()
            k = int(np.argmax(Pu))
            if min(k, N - k) <= 1 and Pu[k] > pd:
                last = m
            down = pd > Pu[k]
            if down and prev and m >= 3 and last >= 1:
                sfd = m - 1
                break
            prev = down
            if m - last > 6:
                break
        if sfd is None:
            return None
        lo, hi = 1, sfd - 3
        if hi < lo:
            lo, hi = 0, max(sfd - 3, 0)
        pre = _windows(y, [g0 + m * W for m in range(lo, hi + 1)], W)
        u = _wrap(_frac_peak(_spectra(pre, dn, N, ZP).sum(0), ZP), N)
        dw = _windows(y, [g0 + (sfd + m) * W for m in range(2)], W)
        d = _wrap(_frac_peak(_spectra(dw, up, N, ZP).sum(0), ZP), N)
        cfo, tau = (u + d) / 2, (d - u) / 2
        if abs(tau) > N / 4:
            s = np.sign(tau)
            cfo -= s * N / 2
            tau -= s * N / 2
        sw = _windows(y, [g0 + (sfd - 2 + m) * W for m in range(2)], W)
        sp = _spectra(sw, dn, N)
        sync = tuple(int(round(((np.argmax(p) - u) % N))) % N for p in sp)
        t_down = (g0 / OS + sfd * N + tau) / self.bw
        return dict(t_down=t_down, cfo=cfo, n_pre=max(hi - lo + 1, 1), sync=sync, sfd_sample=g0 + sfd * W)

    def extract(self, t_down, cfo_bins, n_pre, n_sym, cutoff=0.55):
        """Aligned 2-sps stream: preamble windows 0..n_pre-1, sync, two down-chirps at n_pre+2, payload at
        (n_pre + 4.25) symbols."""
        N = self.N
        tsym = N / self.bw
        t_a = t_down - (n_pre + 2) * tsym
        t_b = t_down + (2.25 + n_sym + 1) * tsym
        i_a = max(int(np.floor(t_a * self.fs)) - 64, 0)
        i_b = min(int(np.ceil(t_b * self.fs)) + 64, len(self.raw))
        seg = self.raw[i_a:i_b]
        cfo_hz = cfo_bins * self.bw / N
        n_out = int(round((t_b - t_a) * self.fs2))
        z = resample(seg, self.fs, self.fs2, offset_s=t_a - i_a / self.fs, cutoff_hz=cutoff * self.bw,
                     freq_shift_hz=cfo_hz)
        # the frequency shift above restarted the phase at i_a; only the phase slope matters here
        return z[:n_out]

    def frame(self, acq):
        N, W = self.N, self.N * OS
        sf = self.sf
        n_pre = min(acq["n_pre"], 8)
        t_down, cfo = acq["t_down"], acq["cfo"]
        n_max = _max_symbols(sf, self.ldro)
        for _ in range(2):
            z = self.extract(t_down, cfo, n_pre, 8)
            u, d = _measure(z, sf, n_pre)
            cfo += (u + d) / 2
            t_down += (d - u) / 2 / self.bw
        pay0 = (n_pre + 4.25) * W
        z = self.extract(t_down, cfo, n_pre, 8)
        # header block refinement: header ids are 4m+1, so the residual is known modulo 4 bins
        win = _windows(z, [int(pay0 + i * W) for i in range(8)], W)
        up, dn = _refs(sf)
        S = _spectra(win, dn, N, ZP)
        res = []
        for s in S:
            k = _frac_peak(s, ZP)
            res.append(((k - 1 + 2) % 4) - 2)
        e = float(np.median(res))        # = dCFO - dtau
        u, d = _measure(z, sf, n_pre)    # d = dCFO + dtau
        dc, dt = (e + d) / 2, (d - e) / 2
        cfo += dc
        t_down += dt / self.bw
        drift = 0.0
        if self.carrier_hz:
            drift = -cfo * self.bw / self.carrier_hz
        z = self.extract(t_down, cfo, n_pre, 8)
        sid, _, _ = _demod(z, sf, n_pre * W, 2)
        acq["sync"] = tuple(int(k) for k in sid)
        hid, _, _ = _demod(z, sf, pay0, 8, drift)
        if self.implicit is None:
            hdr, _, _ = model.decode_header(list(hid), sf)
            if not hdr.valid:
                dec = model.Decoded(header=hdr, reason="header")
                return Frame(t_down, cfo * self.bw / N, cfo, acq["sync"], float("nan"), list(hid), dec,
                             dict(n_symbols=8)), 8
            n_sym = max(model.n_payload_symbols(sf, hdr.length, hdr.cr, hdr.crc, self.ldro, False,
                                                hdr.long_interleaving, r) for r in ("reduced", "full"))
        else:
            length, cr, crc = self.implicit
            n_sym = model.n_payload_symbols(sf, length, cr, crc, self.ldro, True)
        n_sym = min(n_sym, n_max)
        z = self.extract(t_down, cfo, n_pre, n_sym)
        avail = int((len(z) - pay0) // W)
        cnt = min(n_sym, max(avail, 0))
        ids, pk, noise = _demod(z, sf, pay0, cnt, drift)
        dec = model.decode(list(int(i) for i in ids), sf, self.ldro, self.implicit,
                           self.li_ldro if self.ldro else "reduced")
        # snr_db: signal against noise in the channel bandwidth, from the chip-rate dechirp (spec 14.2);
        # peak_db: peak bin power against the mean of the other bins
        if cnt:
            # its own extraction with a wider low-pass: the decoding grid's 0.55 BW edge clips the chirp's ends and
            # leaves a distortion floor that would cap the reading near +15 dB (measured, spec 14.2)
            sig, flo = _snr_terms(self.extract(t_down, cfo, n_pre, n_sym, SNR_CUTOFF), sf, pay0, cnt, drift)
            snr = 10 * np.log10(max(float(np.mean(sig)), 1e-30) / (float(np.mean(flo)) * N + 1e-30))
        else:
            snr = float("nan")
        peak = 10 * np.log10(np.mean(pk) / np.mean(noise) + 1e-30) if cnt else float("nan")
        return Frame(t_down, cfo * self.bw / N, cfo, acq["sync"], float(snr), [int(i) for i in ids], dec,
                     dict(n_symbols=dec.n_symbols or cnt, peak_db=float(peak))), (dec.n_symbols or cnt)


def receive(iq, fs, sf, bw, ldro=None, implicit=None, centre_offset_hz=0.0, carrier_hz=None,
            li_ldro="both", max_frames=None):
    """Find and decode every LoRa frame of one SF / BW in a complex baseband capture.

    ``iq``: complex samples (or an (n, 2) uint8 rtl_sdr array). ``fs``: sample rate. ``centre_offset_hz``: channel
    centre relative to the capture's centre. ``ldro``: None = automatic (symbol > 16 ms). ``implicit``: None for
    explicit header mode, else (length, cr, crc). ``carrier_hz``: if given, sampling drift follows the CFO (one
    crystal for carrier and chip clock). ``li_ldro``: long interleaving under LDRO: "reduced", "full" or "both".
    Returns a list of ``Frame`` (header failures included, ``ok`` False).
    """
    if not 7 <= sf <= 12:
        raise ValueError("SF 7..12")
    a = np.asarray(iq)
    if a.dtype == np.uint8:
        a = load_cu8(a)
    if centre_offset_hz:
        a = a * np.exp(-2j * np.pi * centre_offset_hz * np.arange(len(a)) / fs)
    rx = _Receiver(a, fs, sf, bw, ldro, implicit, carrier_hz, li_ldro)
    rx.coarse()
    N, W = rx.N, rx.N * OS
    frames = []
    pos = 0
    while max_frames is None or len(frames) < max_frames:
        hit = rx.detect_from(pos)
        if hit is None:
            break
        w0, _ = hit
        acq = rx.acquire(w0)
        if acq is None:
            pos = w0 + W
            continue
        fr, n_sym = rx.frame(acq)
        frames.append(fr)
        pos = int(acq["sfd_sample"] + (2.25 + n_sym) * W)
        pos = max(pos, w0 + W)
    return frames
