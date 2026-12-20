"""Numpy reference model of an IEEE 802.11a/g OFDM receive front end for Wi-Fi sensing.

Written from IEEE Std 802.11-2020 clause 17 (OFDM PHY). Clause references are given at each
step. No code was taken from any other implementation.

Signal path (receive):
  60 MS/s complex window  -> mix to the Wi-Fi channel centre -> third-band FIR, decimate by 3
  -> 20 MS/s -> STF delay-16 autocorrelation detector (Schmidl-Cox style) -> coarse CFO (STF)
  -> LTF cross-correlation timing -> fine CFO (LTF1 vs LTF2) -> FFT64 of both LTF symbols
  -> H[k] on 52 subcarriers -> L-SIG: equalise, pilot phase, BPSK, deinterleave, Viterbi,
  parity -> (format check: legacy / HT-mixed / HE) -> for 6 and 9 Mbit/s legacy frames: DATA
  symbols, descramble, PSDU, FCS, MAC header.

Transmit (clause 17 encode path) is included to generate test frames.
"""
from __future__ import annotations

import zlib
from dataclasses import dataclass, field

import numpy as np
from scipy import signal as sps

try:                      # C inner loops (gcc at first import); None -> numpy
    from . import fastdsp as _fast
except Exception:         # noqa: BLE001
    _fast = None

FS = 20e6                 # OFDM sample rate (clause 17.3.2.4, 20 MHz channel spacing)
NFFT = 64
GI = 16

# ---------------------------------------------------------------- subcarrier tables
# Used subcarriers k = -26..26 without 0. Pilots at -21, -7, 7, 21 (clause 17.3.5.10).
USED_K = np.array([k for k in range(-26, 27) if k != 0])
PILOT_K = np.array([-21, -7, 7, 21])
PILOT_VAL = np.array([1, 1, 1, -1], dtype=float)
DATA_K = np.array([k for k in USED_K if k not in PILOT_K])        # 48, in M(k) order (17.3.5.10)

# Short training field S_-26..26 (clause 17.3.3, equation 17-6), times sqrt(13/6).
_S = np.zeros(53, complex)
for _k, _v in {-24: 1, -20: -1, -16: 1, -12: -1, -8: -1, -4: 1,
               4: -1, 8: -1, 12: 1, 16: 1, 20: 1, 24: 1}.items():
    _S[_k + 26] = _v * (1 + 1j)
STF_F = np.sqrt(13 / 6) * _S

# Long training field L_-26..26 (clause 17.3.3, equation 17-8).
LTF_F = np.array([1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1,
                  0,
                  1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1],
                 dtype=float)
LTF_USED = LTF_F[USED_K + 26]


def k2bin(k):
    """Subcarrier index k (-32..31) to FFT bin."""
    return np.asarray(k) % NFFT


def ifft64(F53):
    """53-entry spectrum (k=-26..26) to one 64-sample symbol, normalised as in Annex I (1/64)."""
    X = np.zeros(NFFT, complex)
    X[k2bin(np.arange(-26, 27))] = F53
    return np.fft.ifft(X)          # numpy's ifft carries the 1/N


STF_T = ifft64(STF_F)              # 16-periodic
LTF_T = ifft64(LTF_F)


def scrambler_seq(state: int, n: int) -> np.ndarray:
    """Scrambler x^7 + x^4 + 1 (clause 17.3.5.5). state = 7-bit register x1..x7 (bit 6 = x7).

    Returns the n-bit sequence the scrambler xors onto the data.
    """
    s = [(state >> i) & 1 for i in range(7)]     # s[0]=x1 ... s[6]=x7
    out = np.empty(n, np.uint8)
    for i in range(n):
        b = s[6] ^ s[3]
        out[i] = b
        s = [b] + s[:6]
    return out


# Pilot polarity p_0..p_126 (clause 17.3.5.10): the scrambler with the all-ones state, 0 -> +1, 1 -> -1.
PILOT_POLARITY = 1 - 2 * scrambler_seq(0x7F, 127).astype(int)

# RATE field R1..R4 (clause 17.3.4.2, Table 17-6) -> (Mbit/s, bits per subcarrier, coding rate num/den)
RATES = {
    (1, 1, 0, 1): (6, 1, (1, 2)), (1, 1, 1, 1): (9, 1, (3, 4)),
    (0, 1, 0, 1): (12, 2, (1, 2)), (0, 1, 1, 1): (18, 2, (3, 4)),
    (1, 0, 0, 1): (24, 4, (1, 2)), (1, 0, 1, 1): (36, 4, (3, 4)),
    (0, 0, 0, 1): (48, 6, (2, 3)), (0, 0, 1, 1): (54, 6, (3, 4)),
}
RATE_BITS = {v[0]: k for k, v in RATES.items()}


def rate_params(mbps):
    bpsc, cr = RATES[RATE_BITS[mbps]][1:]
    ncbps = 48 * bpsc
    ndbps = ncbps * cr[0] // cr[1]
    return bpsc, cr, ncbps, ndbps


# ---------------------------------------------------------------- coding (clause 17.3.5.6)
G0, G1 = 0o133, 0o171
K = 7
NSTATES = 64


def _parity(x):
    return bin(x).count("1") & 1


def conv_encode(bits):
    """Rate-1/2 K=7 encoder; output A (g0), B (g1) interleaved A0 B0 A1 B1 ..."""
    st = 0                                      # last 6 input bits, newest in bit 5
    out = np.empty(2 * len(bits), np.uint8)
    for i, b in enumerate(bits):
        reg = (int(b) << 6) | st                # bit 6 = current input, bits 5..0 = previous
        out[2 * i] = _parity(reg & G0_MASK)
        out[2 * i + 1] = _parity(reg & G1_MASK)
        st = reg >> 1
    return out


def _bitrev7(g):
    # Generator taps in octal are written with the current input as the MSB of the 7-bit word.
    return g


G0_MASK = _bitrev7(G0)
G1_MASK = _bitrev7(G1)

# Puncturing patterns (clause 17.3.5.6, Figure 17-9): keep-mask over a period of A,B pairs.
PUNCT = {
    (1, 2): np.array([1, 1], bool),
    (2, 3): np.array([1, 1, 1, 0], bool),               # A0 B0 A1 (B1 stolen)
    (3, 4): np.array([1, 1, 1, 0, 0, 1], bool),         # A0 B0 A1 B2 (B1, A2 stolen)
}


def puncture(coded, cr):
    m = PUNCT[cr]
    reps = -(-len(coded) // len(m))
    return coded[np.tile(m, reps)[:len(coded)]]


def depuncture(soft, cr, n_coded):
    """Insert zeros (erasures) at stolen positions. n_coded = length of the unpunctured stream."""
    m = np.tile(PUNCT[cr], -(-n_coded // len(PUNCT[cr])))[:n_coded]
    out = np.zeros(n_coded, float)
    out[m] = soft[:m.sum()]
    return out


# Trellis tables: state = previous 6 inputs (newest in bit 5). next = (b<<5)|(s>>1).
_s = np.arange(NSTATES)
_OUT = np.zeros((NSTATES, 2, 2), np.int8)       # [state, input] -> (A, B) in +-1
for st in range(NSTATES):
    for b in range(2):
        reg = (b << 6) | st
        _OUT[st, b] = (1 - 2 * _parity(reg & G0_MASK), 1 - 2 * _parity(reg & G1_MASK))
# Predecessors of state n: input bit = n>>5, previous states p with (p>>1) == (n & 31): p = 2*(n&31)+{0,1}
_PRED = np.stack([2 * (_s & 31), 2 * (_s & 31) + 1], axis=1)
_PIN = _s >> 5
_PA = np.stack([_OUT[_PRED[:, 0], _PIN, 0], _OUT[_PRED[:, 1], _PIN, 0]], 1).astype(float)
_PB = np.stack([_OUT[_PRED[:, 0], _PIN, 1], _OUT[_PRED[:, 1], _PIN, 1]], 1).astype(float)


def viterbi(soft, terminated=True):
    """Soft-input Viterbi for the K=7 code. soft: 2N values, >0 means bit 0 (i.e. symbol +1).

    Soft convention: coded bit 0 -> +1, 1 -> -1 as in the trellis tables. Zero = erasure.
    Returns N decoded bits (uint8).
    """
    soft = np.asarray(soft, float)
    n = len(soft) // 2
    a = soft[0::2]
    b = soft[1::2]
    pm = np.full(NSTATES, -1e18)
    pm[0] = 0.0
    dec = np.empty((n, NSTATES), np.uint8)
    for i in range(n):
        cand = pm[_PRED] + a[i] * _PA + b[i] * _PB           # (64, 2)
        sel = cand[:, 1] > cand[:, 0]
        dec[i] = sel
        pm = np.where(sel, cand[:, 1], cand[:, 0])
        pm -= pm.max()
    st = 0 if terminated else int(np.argmax(pm))
    bits = np.empty(n, np.uint8)
    for i in range(n - 1, -1, -1):
        bits[i] = st >> 5
        st = _PRED[st, dec[i, st]]
    return bits


# ---------------------------------------------------------------- interleaver (clause 17.3.5.7)
def interleave_perm(ncbps, bpsc):
    """j(k): position of input bit k after both permutations."""
    s = max(bpsc // 2, 1)
    k = np.arange(ncbps)
    i = (ncbps // 16) * (k % 16) + k // 16
    j = s * (i // s) + (i + ncbps - (16 * i // ncbps)) % s
    return j


def interleave(bits, ncbps, bpsc):
    j = interleave_perm(ncbps, bpsc)
    out = np.empty_like(bits)
    out[j] = bits
    return out


def deinterleave(vals, ncbps, bpsc):
    return vals[interleave_perm(ncbps, bpsc)]


# ---------------------------------------------------------------- mapping (clause 17.3.5.8)
def _gray_pam(bits):
    """Gray PAM per Table 17-9..17-11: bits b0 b1 ... -> level. Works for 1, 2, 3 bits per axis."""
    n = len(bits)
    if n == 1:
        return 2 * int(bits[0]) - 1
    if n == 2:
        bits = [int(b) for b in bits]
        return {(0, 0): -3, (0, 1): -1, (1, 1): 1, (1, 0): 3}[tuple(bits)]
    bits = [int(b) for b in bits]
    return {(0, 0, 0): -7, (0, 0, 1): -5, (0, 1, 1): -3, (0, 1, 0): -1,
            (1, 1, 0): 1, (1, 1, 1): 3, (1, 0, 1): 5, (1, 0, 0): 7}[tuple(bits)]


KMOD = {1: 1.0, 2: 1 / np.sqrt(2), 4: 1 / np.sqrt(10), 6: 1 / np.sqrt(42)}


def map_bits(bits, bpsc):
    bits = np.asarray(bits).reshape(-1, bpsc)
    if bpsc == 1:
        return (2.0 * bits[:, 0] - 1).astype(complex)
    h = bpsc // 2
    out = np.array([_gray_pam(b[:h]) + 1j * _gray_pam(b[h:]) for b in bits])
    return out * KMOD[bpsc]


def demap_soft(E, h2, bpsc):
    """Max-log soft bits for equalised data subcarriers (inverse of map_bits; Gray PAM per axis).

    E: equalised values (unit-power constellation), h2: |H|^2 reliability weights. Returns bpsc
    values per subcarrier in map_bits order (I bits, then Q bits), >0 meaning bit 0 (viterbi's
    convention). Per axis, with x on the integer grid (+-1, +-3, ...): b0 = sign, b1 = inner/outer
    (|x| < 2 or < 4), b2 (64-QAM) = middle pair. Linear piecewise metrics, scaled by |H|^2.
    """
    if bpsc == 1:
        return -np.real(E) * h2
    x = np.asarray(E) / KMOD[bpsc]
    out = []
    for ax in (np.real(x), np.imag(x)):
        if bpsc == 2:
            out.append([-ax])
        elif bpsc == 4:
            out.append([-ax, np.abs(ax) - 2])
        else:
            out.append([-ax, np.abs(ax) - 4, np.abs(np.abs(ax) - 4) - 2])
    cols = out[0] + out[1]
    return (np.stack(cols, axis=1) * h2[:, None]).ravel()


# ---------------------------------------------------------------- CRC-32 (FCS) and bits
def bytes_to_bits(data: bytes) -> np.ndarray:
    a = np.frombuffer(bytes(data), np.uint8)
    return np.unpackbits(a, bitorder="little")


def bits_to_bytes(bits) -> bytes:
    bits = np.asarray(bits, np.uint8)
    return np.packbits(bits[:len(bits) // 8 * 8], bitorder="little").tobytes()


def fcs(data: bytes) -> bytes:
    """IEEE 802.11 FCS (clause 9.2.4.8): CRC-32, appended least significant byte first."""
    return (zlib.crc32(data) & 0xFFFFFFFF).to_bytes(4, "little")


# ---------------------------------------------------------------- transmitter (clause 17.3)
def signal_bits(mbps, length):
    """L-SIG 24 bits (clause 17.3.4): RATE R1-R4, reserved, LENGTH (LSB first), parity, 6 tail."""
    r = list(RATE_BITS[mbps])
    ln = [(length >> i) & 1 for i in range(12)]
    b = r + [0] + ln
    b = b + [sum(b) & 1] + [0] * 6
    return np.array(b, np.uint8)


def ofdm_symbol(data48, pilot_pol):
    """48 data values + pilots -> 80 time samples with GI (clause 17.3.5.10, 17.3.5.9)."""
    F = np.zeros(53, complex)
    F[DATA_K + 26] = data48
    F[PILOT_K + 26] = PILOT_VAL * pilot_pol
    t = ifft64(F)
    return np.concatenate([t[-GI:], t])


def preamble():
    """STF (10 x 16) and LTF (GI2 32 + 2 x 64): 320 samples (clause 17.3.3)."""
    stf = np.concatenate([STF_T, STF_T, STF_T[:32]])
    ltf = np.concatenate([LTF_T[-32:], LTF_T, LTF_T])
    return np.concatenate([stf, ltf])


def tx_frame(psdu: bytes, mbps=6, seed=0x5D):
    """Build one PPDU at 20 MS/s (no windowing). seed: 7-bit scrambler state, nonzero."""
    bpsc, cr, ncbps, ndbps = rate_params(mbps)
    sig = signal_bits(mbps, len(psdu))
    sig_c = interleave(conv_encode(sig), 48, 1)
    syms = [ofdm_symbol(map_bits(sig_c, 1), PILOT_POLARITY[0])]
    nbits = 16 + 8 * len(psdu) + 6
    nsym = -(-nbits // ndbps)
    data = np.zeros(nsym * ndbps, np.uint8)
    data[16:16 + 8 * len(psdu)] = bytes_to_bits(psdu)
    scr = data ^ scrambler_seq(seed, len(data))
    tail = 16 + 8 * len(psdu)
    scr[tail:tail + 6] = 0                                   # tail bits forced to zero after scrambling
    coded = puncture(conv_encode(scr), cr)
    for n in range(nsym):
        blk = interleave(coded[n * ncbps:(n + 1) * ncbps], ncbps, bpsc)
        syms.append(ofdm_symbol(map_bits(blk, bpsc), PILOT_POLARITY[(n + 1) % 127]))
    return np.concatenate([preamble()] + syms)


# ---------------------------------------------------------------- channeliser 60 -> 20 MS/s
def design_decimator(ntaps=67, atten_db=60.0):
    """Third-band (Nyquist-3) lowpass at 60 MS/s, cutoff fs/6 = 10 MHz, Kaiser window.

    Every third coefficient from the centre is zero (windowed sinc at fs/6), so a polyphase
    decimator needs ~2/3 of the multiplies; symmetric taps halve that again.
    Passband edge 8.3 MHz (subcarrier 26 + margin), stopband from 11.7 MHz: 67 taps give
    0.01 dB ripple and -59.5 dB in the alias band (61 taps reach only -48.5 dB).
    """
    beta = sps.kaiser_beta(atten_db)
    h = sps.firwin(ntaps, 10e6, window=("kaiser", beta), fs=60e6)
    return h


DECIM_H = design_decimator()


def channelise(x60, f_off_hz, n0=0, h=DECIM_H):
    """x60: complex samples at 60 MS/s. f_off_hz: channel centre minus LO.

    Mix by -f_off, filter, keep every third output. n0 = absolute index of x60[0] (keeps the
    NCO phase continuous across chunks). Returns 20 MS/s samples; output m corresponds to
    input index 3*m (filter group delay removed).
    """
    y = x60.astype(np.complex64) * nco60(len(x60), f_off_hz, n0)
    return decimate3(y, h)


def nco60(n, f_off_hz, n0=0):
    """exp(-2 pi i f_off (n0 + k) / 60 MHz) as complex64, k = 0..n-1 (phase index modulo 60 M samples).

    Bit-identical to np.exp(-2j * np.pi * (f_off_hz / 60e6) * (n % 60000000)).astype(np.complex64), the form this
    was written in, at half the cost: the argument is the same float64 product and exp(i theta) of a purely
    imaginary argument is cos + i sin (checked over whole chunks, 20 Dec 2026)."""
    c = -2 * np.pi * (f_off_hz / 60e6)
    if _fast is not None and _fast.lib is not None:
        return _fast.nco60(n, c, n0)
    th = c * ((n0 + np.arange(n)) % 60000000)
    lo = np.empty(n, np.complex64)
    lo.real = np.cos(th)
    lo.imag = np.sin(th)
    return lo


def decimate3(y, h=DECIM_H):
    """The filter + decimate half of channelise() on samples already mixed to the channel centre (complex64)."""
    d = (len(h) - 1) // 2                      # group delay; DECIM_H has 67 taps -> d = 33
    assert d % 3 == 0
    if _fast is not None and _fast.lib is not None and y.dtype == np.complex64:
        return _fast.decim3(y, h.astype(np.float32), d // 3, len(y) // 3)     # bit-identical C loop
    return sps.upfirdn(h.astype(np.float32), y, up=1, down=3)[d // 3:d // 3 + len(y) // 3]


# ---------------------------------------------------------------- receiver
@dataclass
class Frame:
    t: int                      # detection index at 20 MS/s (absolute within the processed stream)
    t_ltf: int = 0              # LTF1 FFT window start
    cfo_hz: float = 0.0
    cfo_coarse_hz: float = 0.0
    metric: float = 0.0
    snr_db: float = 0.0
    power_db: float = 0.0
    sig_ok: bool = False
    parity_ok: bool = False
    rate: int = 0
    length: int = 0
    fmt: str = ""               # legacy / ht / he / ?
    H: np.ndarray = field(default_factory=lambda: np.zeros(52, complex))
    mean_absH: float = 0.0
    clipped: bool = False       # any ADC sample at the rails between detection and frame end
    clipped_ltf: bool = False   # any rail sample in the LTF window the CSI is computed from
    psdu: bytes | None = None
    fcs_ok: bool = False
    header: dict | None = None
    H_dd: np.ndarray | None = None  # decision-directed CSI (LTF + every data symbol), FCS-ok BPSK frames
    n_train: int = 2                # symbols behind H_dd (2 = LTF only)
    ht: dict | None = None
    end: int = 0                # end index (20 MS/s) of what was decoded


def autocorr_metric(y, lag=16, win=48):
    """Delay-16 autocorrelation c[n] = sum_{i<win} y[n+i] conj(y[n+i+lag]) and power p[n]."""
    # float64 accumulation: channelise() returns complex64, and a float32 cumulative sum over a 2M-sample chunk
    # quantises p to multiples of ~128 (found 19 Dec 2026 by the gateware comparison: spurious weak detections)
    y = np.asarray(y, dtype=np.complex128)
    prod = y[:-lag] * np.conj(y[lag:])
    pw = np.abs(y[lag:]) ** 2
    cs = np.concatenate([[0], np.cumsum(prod)])
    ps = np.concatenate([[0], np.cumsum(pw)])
    c = cs[win:] - cs[:-win]
    p = ps[win:] - ps[:-win]
    return c, p


def ltf_window_symbols(y, t1):
    return np.fft.fft(y[t1:t1 + 64]), np.fft.fft(y[t1 + 64:t1 + 128])


def _equalise(y, start, H, pol, track_slope=True):
    """FFT one symbol at start, equalise by H, correct the common phase (and slope) from pilots.

    Returns (data48 equalised, pilot residual magnitude, |H|^2 for data carriers).
    """
    Y = np.fft.fft(y[start:start + 64])
    Yu = Y[k2bin(USED_K)]
    E = Yu / H
    pidx = np.searchsorted(USED_K, PILOT_K)
    pe = E[pidx] * PILOT_VAL * pol            # should be ~1
    w = np.abs(H[pidx]) ** 2
    ph = np.angle(np.sum(w * pe))
    if track_slope:
        r = np.angle(pe * np.exp(-1j * ph))
        slope = np.sum(w * r * PILOT_K) / np.sum(w * PILOT_K ** 2)
    else:
        slope = 0.0
    E = E * np.exp(-1j * (ph + slope * USED_K))
    didx = np.searchsorted(USED_K, DATA_K)
    return E[didx], np.abs(H[didx]) ** 2


def decode_signal_soft(E, h2):
    soft = -np.real(E) * h2                    # bit 1 -> +1 constellation -> negative soft
    soft = deinterleave(soft, 48, 1)
    return viterbi(soft)


def parse_signal(bits):
    r = tuple(int(b) for b in bits[:4])
    length = int(sum(int(bits[5 + i]) << i for i in range(12)))
    parity_ok = (int(bits[:18].sum()) & 1) == 0
    ok = parity_ok and r in RATES and bits[4] == 0 and not bits[18:24].any() and length > 0
    return ok, parity_ok, (RATES[r][0] if r in RATES else 0), length


def crc8_htsig(bits):
    """CRC-8 of HT-SIG (IEEE 802.11-2020 19.3.9.4.4): G(D) = D^8 + D^2 + D + 1, init ones, output inverted."""
    c = [1] * 8
    for b in bits:
        fb = int(b) ^ c[7]
        c = [fb] + c[:7]
        c[1] ^= fb
        c[2] ^= fb
    return np.array([1 - v for v in c[::-1]], np.uint8)


def parse_mac_header(p: bytes):
    """Frame control and addresses (clause 9.2.3, 9.3)."""
    if len(p) < 10:
        return None
    fc = p[0] | (p[1] << 8)
    ftype = (fc >> 2) & 3
    sub = (fc >> 4) & 0xF
    mac = lambda b: ":".join(f"{x:02x}" for x in b)
    h = {"fc": fc, "type": ftype, "subtype": sub, "to_ds": (fc >> 8) & 1, "from_ds": (fc >> 9) & 1,
         "dur": p[2] | (p[3] << 8), "addr1": mac(p[4:10])}
    if len(p) >= 16 and not (ftype == 1 and sub in (12, 13)):      # CTS / ACK carry only addr1
        h["addr2"] = mac(p[10:16])
    if len(p) >= 24 and ftype in (0, 2):
        h["addr3"] = mac(p[16:22])
        h["seq"] = (p[22] | (p[23] << 8)) >> 4
    if ftype == 0 and sub in (5, 8) and len(p) >= 36 + 4:           # beacon / probe response: TS, interval, cap, IEs
        h["beacon_interval_tu"] = p[32] | (p[33] << 8)
        h["timestamp_us"] = int.from_bytes(p[24:32], "little")
        i = 36
        while i + 2 <= len(p) - 4:
            eid, ln = p[i], p[i + 1]
            if eid == 0 and i + 2 + ln <= len(p):
                h["ssid"] = p[i + 2:i + 2 + ln].decode("utf-8", "replace")
            if eid == 3 and ln == 1:
                h["ds_channel"] = p[i + 2]
            i += 2 + ln
    return h


class Receiver:
    """Frame detector and decoder on a 20 MS/s stream.

    Thresholds: metric |c|/p > det_thr held for det_hold samples, power above noise floor x pwr_k.
    """

    def __init__(self, det_thr=0.8, det_hold=32, pwr_k=4.0, backoff=3, decode_data=True, format_weighted=False,
                 data_rates=(6, 9)):
        # data_rates: legacy rates whose PSDU is decoded (the sensing receiver needs only 6/9; airmac.py passes
        # all eight for the frame census).
        self.data_rates = tuple(data_rates)
        # format_weighted: the gateware's variant of the format test (fixed.py, WIFI_NOTES "Gateware vs model"):
        # the QBPSK statistic and the phase reference use W = Y conj(H) (|H|^2-weighted) instead of Y / H.
        self.format_weighted = format_weighted
        self.det_thr = det_thr
        self.det_hold = det_hold
        self.pwr_k = pwr_k
        self.backoff = backoff
        self.decode_data = decode_data

    # -- detection
    def detect(self, y, lo=0, hi=None, noise=None):
        """Candidate frame starts in y[lo:hi]; returns list of indices."""
        c, p = autocorr_metric(y)
        m = np.abs(c) / np.maximum(p, 1e-30)
        if noise is None:
            noise = np.percentile(p, 10)
        good = (m > self.det_thr) & (p > self.pwr_k * noise)
        hi = len(good) if hi is None else min(hi, len(good))
        # rising edges of runs of length >= det_hold
        g = good.astype(np.int8)
        d = np.diff(np.concatenate([[0], g, [0]]))
        starts = np.where(d == 1)[0]
        ends = np.where(d == -1)[0]
        out = [s for s, e in zip(starts, ends) if e - s >= self.det_hold and lo <= s < hi]
        return out, c, p

    # -- one frame
    def process(self, y, t, c, p):
        """Acquire and decode a frame whose STF plateau starts at t. Returns Frame or None."""
        f = Frame(t=t)
        if t + 400 + 160 > len(y):
            return None
        # coarse CFO over the plateau (clause 17.3.3: 10 short symbols of 0.8 us)
        seg = c[t + 8:t + 8 + 64]
        f.metric = float(np.mean(np.abs(c[t:t + 32]) / np.maximum(p[t:t + 32], 1e-30)))
        ang = np.angle(np.sum(seg))
        f.cfo_coarse_hz = -ang * FS / (2 * np.pi * 16)
        z = self._derot(y, t, f.cfo_coarse_hz, 1200)       # local copy from t; extended on demand
        # timing: LTF cross-correlation over the region where LTF1 can start
        ref = np.conj(LTF_T[::-1])
        search = z[:400]
        xc = np.abs(np.convolve(search, ref, mode="valid"))   # xc[i] = |<z[i:i+64], LTF_T>|
        if len(xc) < 129:
            return None
        pair = xc[:-64] + xc[64:]
        i1 = int(np.argmax(pair))
        t1 = i1 - self.backoff
        if t1 < 0 or t1 + 128 + 80 > len(z):
            return None
        # fine CFO from LTF1 vs LTF2 (64-sample lag)
        g = min(32, i1)                           # GI2 is a cyclic prefix of LTF: 96-sample lag-64 window
        a = z[i1 - g:i1 + 64]
        b = z[i1 - g + 64:i1 + 128]
        dfine = -np.angle(np.sum(a * np.conj(b))) * FS / (2 * np.pi * 64)
        f.cfo_hz = f.cfo_coarse_hz + dfine
        z = z * np.exp(-2j * np.pi * dfine / FS * np.arange(len(z)))
        Y1, Y2 = ltf_window_symbols(z, t1)
        u = k2bin(USED_K)
        Yavg = 0.5 * (Y1[u] + Y2[u])
        H = Yavg / LTF_USED
        noise = np.mean(np.abs(Y1[u] - Y2[u]) ** 2) / 2      # per-symbol noise var on Y
        sig = np.mean(np.abs(Yavg) ** 2)
        f.snr_db = float(10 * np.log10(max(sig, 1e-30) / max(noise, 1e-30)))
        f.power_db = float(10 * np.log10(max(sig, 1e-30)))
        f.H = H
        f.mean_absH = float(np.mean(np.abs(H)))
        f.t_ltf = t + t1
        # L-SIG (clause 17.3.4)
        s0 = t1 + 128 + GI
        E, h2 = _equalise(z, s0, H, PILOT_POLARITY[0])
        bits = decode_signal_soft(E, h2)
        f.sig_ok, f.parity_ok, f.rate, f.length = parse_signal(bits)
        f.end = t + s0 + 64
        if not f.sig_ok:
            return f
        f.end = t + s0 + 64 + 80 * self._nsym(f)       # L-SIG duration covers every format
        # format check on the symbol after L-SIG
        s1 = s0 + 80
        if s1 + 64 > len(z):
            f.fmt = "?"
            return f
        Y1s = np.fft.fft(z[s1:s1 + 64])[k2bin(USED_K)] / H
        didx = np.searchsorted(USED_K, DATA_K)
        d1 = Y1s[didx]
        # remove the L-SIG common phase so axes are comparable
        pidx = np.searchsorted(USED_K, PILOT_K)
        if self.format_weighted:
            Y0 = np.fft.fft(z[s0:s0 + 64])[k2bin(USED_K)]
            ph0 = np.angle(np.sum((Y0 * np.conj(H))[pidx] * PILOT_VAL))
            d1 = (np.fft.fft(z[s1:s1 + 64])[k2bin(USED_K)] * np.conj(H))[didx] * np.exp(-1j * ph0)
        else:
            ph0 = np.angle(np.sum((np.fft.fft(z[s0:s0 + 64])[k2bin(USED_K)] / H)[pidx] * PILOT_VAL))
            d1 = d1 * np.exp(-1j * ph0)
        ire = np.mean(np.real(d1) ** 2)
        iim = np.mean(np.imag(d1) ** 2)
        # RL-SIG repeats L-SIG (HE, IEEE 802.11ax clause 27.3.11.6)
        rl = np.abs(np.sum(np.sign(np.real(d1)) * np.sign(np.real(E)))) / 48
        if f.rate == 6 and iim > 2 * ire:
            ht = self._ht_sig(z, s1, H, ph0)
            if ht is not None and ht["crc_ok"]:
                f.fmt = "ht"
                f.ht = ht
                return f
            f.ht = ht                              # QBPSK-looking but CRC failed: try legacy
        if f.rate == 6 and rl > 0.8:
            f.fmt = "he"
            return f
        f.fmt = "legacy"
        if self.decode_data and f.rate in self.data_rates:
            need = s1 + 80 * self._nsym(f) + 80
            if need > len(z):
                z = self._derot(y, t, f.cfo_hz, need)
            self._decode_data(z, s1, H, f)
        return f

    @staticmethod
    def _derot(y, t, cfo, n):
        seg = y[t:t + n]
        return seg * np.exp(-2j * np.pi * cfo / FS * np.arange(len(seg)))

    @staticmethod
    def _nsym(f):
        _, _, _, ndbps = rate_params(f.rate)
        return -(-(16 + 8 * f.length + 6) // ndbps)

    def _ht_sig(self, z, s1, H, ph0):
        """HT-SIG (802.11-2020 19.3.9.4.3): two QBPSK symbols, rate 1/2, interleaved per symbol."""
        soft = []
        for i in range(2):
            st = s1 + 80 * i
            if st + 64 > len(z):
                return None
            E, h2 = _equalise(z, st, H, PILOT_POLARITY[1 + i], track_slope=False)
            soft.append(deinterleave(-np.imag(E) * h2, 48, 1))
        bits = viterbi(np.concatenate(soft))
        crc_ok = bool(np.array_equal(crc8_htsig(bits[:34]), bits[34:42]))
        mcs = int(sum(int(bits[i]) << i for i in range(7)))
        cbw40 = int(bits[7])
        htlen = int(sum(int(bits[8 + i]) << i for i in range(16)))
        return {"crc_ok": crc_ok, "mcs": mcs, "cbw40": cbw40, "length": htlen,
                "sgi": int(bits[24 + 7]), "stbc": int(bits[24 + 4]) | (int(bits[24 + 5]) << 1)}

    def _decode_data(self, z, s1, H, f):
        bpsc, cr, ncbps, ndbps = rate_params(f.rate)
        nsym = self._nsym(f)
        if s1 + 80 * nsym > len(z):
            return
        soft = []
        for n in range(nsym):
            E, h2 = _equalise(z, s1 + 80 * n, H, PILOT_POLARITY[(n + 1) % 127])
            soft.append(deinterleave(demap_soft(E, h2, bpsc), ncbps, bpsc))
        soft = np.concatenate(soft)
        nbits = nsym * ndbps
        dsoft = depuncture(soft, cr, 2 * nbits)
        bits = viterbi(dsoft, terminated=False)
        bits = bits[:nbits]
        # descrambler (clause 17.3.5.5): the first 7 SERVICE bits are zero before scrambling, so the
        # received first 7 bits are the scrambler sequence itself; it obeys s[n] = s[n-4] ^ s[n-7].
        s = np.zeros(nbits, np.uint8)
        s[:7] = bits[:7]
        for i in range(7, nbits):
            s[i] = s[i - 4] ^ s[i - 7]
        d = bits ^ s
        psdu = bits_to_bytes(d[16:16 + 8 * f.length])
        f.psdu = psdu
        f.fcs_ok = len(psdu) >= 4 and fcs(psdu[:-4]) == psdu[-4:]
        if f.fcs_ok:
            f.header = parse_mac_header(psdu)
            self._refine(z, s1, H, f, bits)

    def _refine(self, z, s1, H, f, bits):
        """Decision-directed channel estimate once the FCS has validated the frame.

        The Viterbi output is the scrambled bit stream as sent, so re-encoding it (conv code, puncture,
        interleave, map) reproduces every transmitted data subcarrier; with the pilots each data
        symbol becomes a 52-subcarrier training symbol like an LTF. Per symbol the common phase and
        slope are removed first (pilots against the LTF estimate), then
        H_dd[k] = (Y1 L + Y2 L + sum_n Y_n[k] conj(X_n[k]) / |X_n[k]|^2) / (2 + N).
        """
        bpsc, cr, ncbps, ndbps = rate_params(f.rate)
        nsym = self._nsym(f)
        coded = puncture(conv_encode(bits), cr)
        u = k2bin(USED_K)
        pidx = np.searchsorted(USED_K, PILOT_K)
        didx = np.searchsorted(USED_K, DATA_K)
        acc = 2 * H.copy()
        for n in range(nsym):
            X = np.zeros(52, complex)
            X[didx] = map_bits(interleave(coded[n * ncbps:(n + 1) * ncbps], ncbps, bpsc), bpsc)
            X[pidx] = PILOT_VAL * PILOT_POLARITY[(n + 1) % 127]
            Y = np.fft.fft(z[s1 + 80 * n:s1 + 80 * n + 64])[u]
            pe = Y[pidx] / H[pidx] * PILOT_VAL * PILOT_POLARITY[(n + 1) % 127]
            w = np.abs(H[pidx]) ** 2
            ph = np.angle(np.sum(w * pe))
            r = np.angle(pe * np.exp(-1j * ph))
            sl = np.sum(w * r * PILOT_K) / np.sum(w * PILOT_K ** 2)
            acc += Y * np.exp(-1j * (ph + sl * USED_K)) * np.conj(X) / np.abs(X) ** 2
        f.H_dd = acc / (2 + nsym)
        f.n_train = 2 + nsym

    def run(self, y, lo=0, hi=None, noise=None):
        """Detect and decode all frames starting in y[lo:hi]."""
        cands, c, p = self.detect(y, lo, hi, noise)
        frames = []
        busy_until = -1
        for t in cands:
            if t < busy_until:
                continue
            fr = self.process(y, t, c, p)
            if fr is None:
                continue
            frames.append(fr)
            busy_until = fr.end if fr.sig_ok else t + 320
        return frames


# ---------------------------------------------------------------- channel helpers for tests
def apply_channel(x, taps, cfo_hz=0.0, snr_db=30.0, rng=None, delay=0):
    rng = np.random.default_rng(rng)
    y = np.convolve(x, taps)[:len(x) + len(taps) - 1]
    y = np.concatenate([np.zeros(delay, complex), y])
    y = y * np.exp(2j * np.pi * cfo_hz / FS * np.arange(len(y)))
    ps = np.mean(np.abs(x) ** 2) * np.sum(np.abs(taps) ** 2)
    nv = ps / 10 ** (snr_db / 10)
    y = y + np.sqrt(nv / 2) * (rng.standard_normal(len(y)) + 1j * rng.standard_normal(len(y)))
    return y


def channel_freq_response(taps, delay_samples=0):
    """True H[k] on USED_K for a tap vector (time-domain, 20 MS/s), with an extra FFT-window offset."""
    k = USED_K
    n = np.arange(len(taps)) - delay_samples
    return np.array([np.sum(taps * np.exp(-2j * np.pi * kk * n / NFFT)) for kk in k])
