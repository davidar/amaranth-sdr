"""Numpy reference transmitter for IEEE 802.11a/g OFDM (non-HT, 20 MHz), plus the MPDU builders an
access point needs (beacon, probe response, authentication, association response, ACK, null data).

Written from IEEE Std 802.11-2020 clause 17 (OFDM PHY) and clause 9 (frame formats). Clause numbers are
given at each step. Table numbers follow the 2016/2020 edition and should be checked against the PDF when
it matters: the clause numbers are the reliable references. The PHY is independent of model.py (the
receiver) on purpose, so that a loopback through model.py tests two implementations against each other;
the Annex I.1 example frame of 802.11-2024 (annex_i1.json) tests both against the standard.

Conventions (shared with model.py):
  - 20 MS/s complex baseband, 64-point FFT, subcarrier k = -26..26 in FFT bin k mod 64.
  - Time samples x = numpy.fft.ifft(X): the 1/64 normalisation of the Annex example (data symbol RMS
    sqrt(52)/64 = 0.113). The preamble fields have the same mean power as the data symbols.
  - Bits are transmitted LSB of each octet first (clause 17.3.5.2 / 17.3.4: "transmitted bit 0 first").
  - Scrambler state written as the integer x7..x1 (bit 6 = x7); Annex I.1's state 1011101 is 0x5D (the
    2024 text names it by its first seven output bits, SCRAMBLER_INITIAL_VALUE 54).

Everything is pure numpy; functions return new arrays.
"""
from __future__ import annotations

import zlib

import numpy as np

FS = 20e6                  # clause 17.3.2.4 (Table 17-5): 20 MHz channel spacing, T = 50 ns
NFFT = 64
NGI = 16                   # T_GI = 0.8 us
T_SYM_US = 4.0             # T_SYM = 4 us
T_PREAMBLE_US = 16.0       # T_PREAMBLE = T_SHORT + T_LONG = 8 + 8 us
T_SIGNAL_US = 4.0

# ------------------------------------------------------------------ subcarrier tables (clause 17.3.3, 17.3.5.10)
_K53 = np.arange(-26, 27)
PILOT_K = np.array([-21, -7, 7, 21])                        # clause 17.3.5.9
PILOT_BASE = np.array([1.0, 1.0, 1.0, -1.0])                # P_-26..26 values at the pilots (eq. 17-24)
DATA_K = np.array([k for k in range(-26, 27) if k != 0 and k not in PILOT_K])   # M(k) order, eq. 17-23

# STF S_-26..26 (eq. 17-6): sqrt(13/6) * (1+j) * sign at every 4th subcarrier
_STF_SIGN = {-24: 1, -20: -1, -16: 1, -12: -1, -8: -1, -4: 1, 4: -1, 8: -1, 12: 1, 16: 1, 20: 1, 24: 1}
STF_FREQ = np.zeros(53, complex)
for _k, _s in _STF_SIGN.items():
    STF_FREQ[_k + 26] = np.sqrt(13 / 6) * _s * (1 + 1j)

# LTF L_-26..26 (eq. 17-8)
LTF_FREQ = np.array(
    [1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
     1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1], float)

# ------------------------------------------------------------------ rates (clause 17.3.4.2 Table 17-6, Table 17-4)
# Mbit/s -> (R1 R2 R3 R4, N_BPSC, coding rate (num, den))
RATE_TABLE = {
    6: ((1, 1, 0, 1), 1, (1, 2)), 9: ((1, 1, 1, 1), 1, (3, 4)),
    12: ((0, 1, 0, 1), 2, (1, 2)), 18: ((0, 1, 1, 1), 2, (3, 4)),
    24: ((1, 0, 0, 1), 4, (1, 2)), 36: ((1, 0, 1, 1), 4, (3, 4)),
    48: ((0, 0, 0, 1), 6, (2, 3)), 54: ((0, 0, 1, 1), 6, (3, 4)),
}
RATES = tuple(RATE_TABLE)


def rate_info(rate_mbps):
    """(rate bits, N_BPSC, (num, den), N_CBPS, N_DBPS) for a legacy rate (Table 17-4)."""
    bits, nbpsc, cr = RATE_TABLE[rate_mbps]
    ncbps = 48 * nbpsc
    return bits, nbpsc, cr, ncbps, ncbps * cr[0] // cr[1]


def n_sym(length, rate_mbps):
    """Number of DATA symbols, eq. 17-11: ceil((16 + 8 LENGTH + 6) / N_DBPS)."""
    return -(-(16 + 8 * length + 6) // rate_info(rate_mbps)[4])


def txtime_us(length, rate_mbps, erp=True):
    """PPDU duration (clause 17.4.3 TXTIME = T_PREAMBLE + T_SIGNAL + T_SYM N_SYM).

    erp=True adds the 6 us aSignalExtension of ERP-OFDM in the 2.4 GHz band (clause 18, ERP): the
    transmitter is silent for those 6 us, but TXTIME and the Duration field count them.
    """
    t = T_PREAMBLE_US + T_SIGNAL_US + T_SYM_US * n_sym(length, rate_mbps)
    return t + (6.0 if erp else 0.0)


# ------------------------------------------------------------------ bit helpers
def octets_to_bits(data: bytes) -> np.ndarray:
    """Octets to bits, LSB of each octet first (clause 17.3.5.2)."""
    return np.unpackbits(np.frombuffer(bytes(data), np.uint8), bitorder="little")


def bits_from_msb_bytes(b, n=None) -> np.ndarray:
    """Unpack bytes whose MSB is the first bit."""
    out = np.unpackbits(np.asarray(b, np.uint8))
    return out if n is None else out[:n]


# ------------------------------------------------------------------ scrambler (clause 17.3.5.5)
def scrambler_sequence(init: int, n: int) -> np.ndarray:
    """x^7 + x^4 + 1 generator. init = x7..x1 as an integer (bit 6 = x7, bit 0 = x1).

    Each output bit is x7 xor x4; it is shifted in as the new x1. With init 0x7F the first 16 outputs
    are 0000 1110 1111 0010 (clause 17.3.5.5: the 127-bit sequence starts 00001110 11110010 ...).
    """
    if not 0 < init < 128:
        raise ValueError("scrambler state must be a nonzero 7-bit value")
    reg = init
    out = np.empty(n, np.uint8)
    for i in range(n):
        b = ((reg >> 6) ^ (reg >> 3)) & 1
        out[i] = b
        reg = ((reg << 1) | b) & 0x7F
    return out


# Pilot polarity p_0..p_126 (eq. 17-25): the scrambler from the all-ones state, 0 -> +1, 1 -> -1.
PILOT_POLARITY = 1 - 2 * scrambler_sequence(0x7F, 127).astype(int)


# ------------------------------------------------------------------ convolutional code (clause 17.3.5.6)
G0, G1 = 0o133, 0o171      # generator polynomials, MSB = the current input bit (Figure 17-8)


def conv_encode(bits) -> np.ndarray:
    """Rate 1/2, K = 7. Output A0 B0 A1 B1 ... (A from g0 = 133, B from g1 = 171 octal). Starts from zero state."""
    bits = np.asarray(bits, np.uint8)
    reg = 0
    out = np.empty(2 * len(bits), np.uint8)
    for i, b in enumerate(bits):
        reg = ((int(b) << 6) | (reg >> 1)) & 0x7F           # bit 6 = newest input
        out[2 * i] = bin(reg & G0).count("1") & 1
        out[2 * i + 1] = bin(reg & G1).count("1") & 1
    return out


# Puncturing (Figure 17-9): keep pattern over one period of the A,B stream
_PUNCTURE = {(1, 2): (1, 1), (2, 3): (1, 1, 1, 0), (3, 4): (1, 1, 1, 0, 0, 1)}


def puncture(coded, cr) -> np.ndarray:
    keep = np.array(_PUNCTURE[tuple(cr)], bool)
    if len(coded) % len(keep):
        raise ValueError("coded length is not a whole puncturing period")
    return np.asarray(coded)[np.tile(keep, len(coded) // len(keep))]


# ------------------------------------------------------------------ interleaver (clause 17.3.5.7)
def interleaver_index(ncbps, nbpsc) -> np.ndarray:
    """j(k): output position of coded bit k (eq. 17-16 then eq. 17-17)."""
    s = max(nbpsc // 2, 1)
    k = np.arange(ncbps)
    i = (ncbps // 16) * (k % 16) + k // 16
    return s * (i // s) + (i + ncbps - (16 * i) // ncbps) % s


def interleave(bits, ncbps, nbpsc) -> np.ndarray:
    bits = np.asarray(bits)
    out = np.empty_like(bits)
    out[interleaver_index(ncbps, nbpsc)] = bits
    return out


# ------------------------------------------------------------------ mapping (clause 17.3.5.8, Tables 17-8..17-11)
# Gray coded levels per axis: first bit of the group -> MSB of the level index. The BPSK/QPSK/16/64-QAM
# tables of the standard map b0 (b0 b1, b0 b1 b2) to these levels; Q takes the second half of the group.
_PAM = {
    1: {(0,): -1, (1,): 1},
    2: {(0, 0): -3, (0, 1): -1, (1, 1): 1, (1, 0): 3},
    3: {(0, 0, 0): -7, (0, 0, 1): -5, (0, 1, 1): -3, (0, 1, 0): -1,
        (1, 1, 0): 1, (1, 1, 1): 3, (1, 0, 1): 5, (1, 0, 0): 7},
}
K_MOD = {1: 1.0, 2: 1 / np.sqrt(2), 4: 1 / np.sqrt(10), 6: 1 / np.sqrt(42)}   # Table 17-7


def _pam_lut(nb):
    lut = np.zeros(1 << nb)
    for bits, v in _PAM[nb].items():
        idx = 0
        for b in bits:
            idx = (idx << 1) | b
        lut[idx] = v
    return lut


_PAM_LUT = {nb: _pam_lut(nb) for nb in (1, 2, 3)}


def map_symbols(bits, nbpsc) -> np.ndarray:
    """Group bits N_BPSC at a time into complex points d = (I + jQ) K_MOD."""
    g = np.asarray(bits, np.int64).reshape(-1, nbpsc)
    if nbpsc == 1:
        return (2.0 * g[:, 0] - 1).astype(complex)
    h = nbpsc // 2
    w = 1 << np.arange(h - 1, -1, -1)
    i = _PAM_LUT[h][g[:, :h] @ w]
    q = _PAM_LUT[h][g[:, h:] @ w]
    return (i + 1j * q) * K_MOD[nbpsc]


# ------------------------------------------------------------------ OFDM symbols (clause 17.3.5.10, 17.3.2.5)
def freq53_to_time(F53) -> np.ndarray:
    """53 values for k = -26..26 to 64 time samples (IFFT, 1/64 as numpy)."""
    X = np.zeros(NFFT, complex)
    X[_K53 % NFFT] = F53
    return np.fft.ifft(X)


def symbol_spectrum(data48, n) -> np.ndarray:
    """Data values on M(k) and pilots P_k p_n (eq. 17-23..17-25). n = 0 for SIGNAL, n = i + 1 for DATA symbol i."""
    F = np.zeros(53, complex)
    F[DATA_K + 26] = data48
    F[PILOT_K + 26] = PILOT_BASE * PILOT_POLARITY[n % 127]
    return F


def _with_extra(t64, ngi):
    """Cyclic prefix of ngi samples, the 64 samples, plus one more sample of the periodic waveform
    (the overlap sample used by the window; dropped again when windowing is off)."""
    return np.concatenate([t64[-ngi:], t64, t64[:1]])


def stf_field() -> np.ndarray:
    """Short training field: 10 x 0.8 us = 160 samples (+1 overlap sample), clause 17.3.3."""
    t = freq53_to_time(STF_FREQ)                 # period 16
    return np.concatenate([np.tile(t, 2), t[:33]])


def ltf_field() -> np.ndarray:
    """Long training field: GI2 (32) + 2 x 64 = 160 samples (+1), clause 17.3.3."""
    t = freq53_to_time(LTF_FREQ)
    return np.concatenate([t[-32:], t, t, t[:1]])


def ofdm_symbol(data48, n) -> np.ndarray:
    """One 4 us symbol: 80 samples (+1)."""
    return _with_extra(freq53_to_time(symbol_spectrum(data48, n)), NGI)


def assemble(fields, window=False) -> np.ndarray:
    """Concatenate fields of length L+1 (L samples and one overlap sample).

    window=False: drop the overlap samples (rectangular pulses), length sum(L).
    window=True: the clause 17.3.2.5 window with T_TR = 100 ns as used in the Annex example: the first and
    last sample of each field weigh 0.5 and consecutive fields overlap by one sample, length sum(L) + 1.
    """
    if not window:
        return np.concatenate([f[:-1] for f in fields])
    out = np.zeros(sum(len(f) - 1 for f in fields) + 1, complex)
    pos = 0
    for f in fields:
        w = np.ones(len(f))
        w[0] = w[-1] = 0.5
        out[pos:pos + len(f)] += f * w
        pos += len(f) - 1
    return out


# ------------------------------------------------------------------ SIGNAL and DATA fields
def signal_bits(rate_mbps, length) -> np.ndarray:
    """L-SIG (clause 17.3.4): R1-R4, reserved 0, LENGTH LSB first (12), even parity over bits 0-16, 6 tail zeros."""
    if not 1 <= length <= 4095:
        raise ValueError("LENGTH must be 1..4095")
    b = list(RATE_TABLE[rate_mbps][0]) + [0] + [(length >> i) & 1 for i in range(12)]
    b.append(sum(b) & 1)
    return np.array(b + [0] * 6, np.uint8)


def signal_coded(rate_mbps, length) -> np.ndarray:
    """SIGNAL: rate 1/2 code, BPSK interleaver (N_CBPS 48, N_BPSC 1), not scrambled (clause 17.3.4)."""
    return interleave(conv_encode(signal_bits(rate_mbps, length)), 48, 1)


def data_bits(psdu: bytes, rate_mbps) -> np.ndarray:
    """SERVICE (16 zeros, clause 17.3.5.2) + PSDU + 6 tail + pad zeros to N_SYM N_DBPS (clause 17.3.5.4)."""
    ndbps = rate_info(rate_mbps)[4]
    n = n_sym(len(psdu), rate_mbps) * ndbps
    d = np.zeros(n, np.uint8)
    d[16:16 + 8 * len(psdu)] = octets_to_bits(psdu)
    return d


def scramble_data(d, length, scrambler_init) -> np.ndarray:
    """XOR with the scrambler, then force the six tail bits back to zero (clause 17.3.5.3)."""
    s = np.asarray(d, np.uint8) ^ scrambler_sequence(scrambler_init, len(d))
    t = 16 + 8 * length
    s[t:t + 6] = 0
    return s


def encode_data(scrambled, rate_mbps) -> np.ndarray:
    """Code, puncture, interleave per symbol: N_SYM x N_CBPS bits in transmit order."""
    _, nbpsc, cr, ncbps, _ = rate_info(rate_mbps)
    c = puncture(conv_encode(scrambled), cr)
    return np.concatenate([interleave(c[i:i + ncbps], ncbps, nbpsc) for i in range(0, len(c), ncbps)])


def data_symbols(interleaved, rate_mbps) -> list:
    _, nbpsc, _, ncbps, _ = rate_info(rate_mbps)
    out = []
    for i in range(len(interleaved) // ncbps):
        out.append(ofdm_symbol(map_symbols(interleaved[i * ncbps:(i + 1) * ncbps], nbpsc), i + 1))
    return out


def ofdm_frame(psdu: bytes, rate_mbps=6, fs=20e6, scrambler_init=0x5D, window=False) -> np.ndarray:
    """One non-HT PPDU as complex64 baseband (clause 17.3.2: STF, LTF, SIGNAL, DATA).

    rate_mbps: 6, 9, 12, 18, 24, 36, 48 or 54. scrambler_init: nonzero 7-bit state (x7..x1); a real
    transmitter should vary it per frame (clause 17.3.5.5 says pseudorandom). window: see assemble().
    fs: 20e6, or 60e6 for a 60 MS/s DAC (to_60msps). Scale: the Annex's (RMS ~0.113).
    Length at 20 MS/s: 400 + 80 N_SYM samples (+1 when windowed).
    """
    psdu = bytes(psdu)
    sig = ofdm_symbol(map_symbols(signal_coded(rate_mbps, len(psdu)), 1), 0)
    scr = scramble_data(data_bits(psdu, rate_mbps), len(psdu), scrambler_init)
    syms = data_symbols(encode_data(scr, rate_mbps), rate_mbps)
    x = assemble([stf_field(), ltf_field(), sig] + syms, window)
    if fs == 60e6:
        x = to_60msps(x)
    elif fs != 20e6:
        raise ValueError("fs must be 20e6 or 60e6")
    return x.astype(np.complex64)


# ------------------------------------------------------------------ 20 -> 60 MS/s interpolator
def design_interpolator(ntaps=67, atten_db=60.0):
    """x3 interpolation filter at 60 MS/s: third-band (Nyquist-3) Kaiser lowpass at 10 MHz, gain 3.

    Every third tap from the centre is zero and the centre tap is 1, so output sample 3m equals input
    sample m exactly; the images of the 8.3 MHz signal edge start at 20 - 8.3 = 11.7 MHz. Same family
    as model.DECIM_H (67 taps, about -59 dB stopband, 0.01 dB ripple), designed here without scipy.
    """
    beta = 0.1102 * (atten_db - 8.7)                 # Kaiser's formula for A > 50 dB
    n = np.arange(ntaps) - (ntaps - 1) / 2
    h = np.sinc(n / 3) * np.kaiser(ntaps, beta)      # cutoff fs/6 at 60 MS/s, gain 3 at DC
    return h


INTERP_H = design_interpolator()


def to_60msps(x, h=INTERP_H) -> np.ndarray:
    """Zero-stuff x3 and filter; group delay removed so output 3m lines up with input m."""
    x = np.asarray(x)
    up = np.zeros(3 * len(x), complex)
    up[::3] = x
    d = (len(h) - 1) // 2
    return np.convolve(up, h)[d:d + len(up)]


# ------------------------------------------------------------------ spectral mask (clause 17.3.9.3)
MASK_POINTS = ((0.0, 0.0), (9.0, 0.0), (11.0, -20.0), (20.0, -28.0), (30.0, -40.0))   # MHz offset, dBr


def mask_limit_dbr(f_mhz):
    """Transmit spectrum mask for 20 MHz channel spacing: 0 dBr to 9 MHz, -20 at 11, -28 at 20, -40 at 30
    and beyond, linear in dB between (clause 17.3.9.3, Figure 17-13)."""
    f = np.abs(np.asarray(f_mhz, float))
    fp, lp = zip(*MASK_POINTS)
    return np.where(f >= 30.0, -40.0, np.interp(f, fp, lp))


def psd_dbr(x, fs, rbw_hz=100e3):
    """Averaged periodogram with a Hann window whose noise bandwidth equals rbw_hz, in dB relative to its peak.

    The clause 17.3.9.3 measurement uses 100 kHz resolution bandwidth (30 kHz video bandwidth); the reference
    is the maximum spectral density. Returns (f_mhz, dBr) fftshifted.
    """
    nper = int(round(1.5 * fs / rbw_hz))            # Hann ENBW = 1.5 bins
    w = np.hanning(nper)
    step = nper // 2
    segs = [x[i:i + nper] * w for i in range(0, len(x) - nper + 1, step)]
    p = np.mean(np.abs(np.fft.fft(np.array(segs), axis=1)) ** 2, axis=0)
    p = np.fft.fftshift(p)
    f = np.fft.fftshift(np.fft.fftfreq(nper, 1 / fs)) / 1e6
    return f, 10 * np.log10(p / p.max())


def mask_margin_db(x, fs):
    """Smallest (mask - measured) in dB over |f| >= 9 MHz within the sampled band. Positive = passes."""
    f, d = psd_dbr(x, fs)
    sel = np.abs(f) >= 9.0
    return float(np.min(mask_limit_dbr(f[sel]) - d[sel]))


# ------------------------------------------------------------------ MAC: FCS and headers (clause 9.2)
def fcs(data: bytes) -> bytes:
    """FCS (clause 9.2.4.8): CRC-32 (IEEE 802.3 polynomial), sent least significant octet first."""
    return (zlib.crc32(bytes(data)) & 0xFFFFFFFF).to_bytes(4, "little")


def with_fcs(data: bytes) -> bytes:
    return bytes(data) + fcs(data)


def mac_addr(a) -> bytes:
    """'aa:bb:cc:dd:ee:ff', bytes or a 6-element sequence -> 6 bytes."""
    if isinstance(a, str):
        b = bytes(int(x, 16) for x in a.replace("-", ":").split(":"))
    else:
        b = bytes(a)
    if len(b) != 6:
        raise ValueError(f"bad MAC address {a!r}")
    return b


BROADCAST = b"\xff" * 6

# Frame types and subtypes (clause 9.2.4.1.3, Table 9-1)
TYPE_MGMT, TYPE_CTRL, TYPE_DATA = 0, 1, 2
ST_ASSOC_REQ, ST_ASSOC_RESP, ST_PROBE_REQ, ST_PROBE_RESP = 0, 1, 4, 5
ST_BEACON, ST_DISASSOC, ST_AUTH, ST_DEAUTH = 8, 10, 11, 12
ST_ACK = 13                      # control
ST_DATA, ST_NULL, ST_QOS_DATA, ST_QOS_NULL = 0, 4, 8, 12


def frame_control(ftype, subtype, to_ds=0, from_ds=0, more_frag=0, retry=0, pwr_mgt=0, more_data=0,
                  protected=0, order=0) -> bytes:
    """Frame Control field (clause 9.2.4.1): protocol version 0, type B2-B3, subtype B4-B7, flags B8-B15."""
    fc = (ftype & 3) << 2 | (subtype & 15) << 4
    for bit, v in enumerate((to_ds, from_ds, more_frag, retry, pwr_mgt, more_data, protected, order)):
        fc |= (1 if v else 0) << (8 + bit)
    return fc.to_bytes(2, "little")


def seq_control(seq, frag=0) -> bytes:
    """Sequence Control (clause 9.2.4.4): fragment number B0-B3, sequence number B4-B15."""
    return (((seq & 0xFFF) << 4) | (frag & 15)).to_bytes(2, "little")


def duration_field(us) -> bytes:
    """Duration/ID (clause 9.2.4.2): microseconds, rounded up, 0..32767."""
    v = int(np.ceil(us))
    if not 0 <= v <= 32767:
        raise ValueError("duration out of range")
    return v.to_bytes(2, "little")


def ack_duration_us(ack_rate=6, erp=True):
    """Duration for a unicast frame that expects an ACK and ends the exchange: aSIFSTime + TXTIME(ACK).

    aSIFSTime is 10 us in the 2.4 GHz band (ERP, clause 18) and 16 us in 5 GHz (clause 17.4.4); the ACK
    is sent at a basic rate not above the eliciting frame's (clause 10.6.6). With 6 Mbit/s and ERP: 10 + 44 + 6.
    """
    return (10.0 if erp else 16.0) + txtime_us(14, ack_rate, erp)


def mpdu(ftype, subtype, addr1, addr2=None, addr3=None, seq=0, body=b"", duration_us=0, frag=0,
         addr4=None, qos=None, add_fcs=True, **flags) -> bytes:
    """Generic MPDU (clause 9.2.3): FC, Duration, Address 1-3, Sequence Control, [Address 4], [QoS], body, FCS.

    Control frames carry only the fields that exist for them; use ack_frame for ACK. flags go to frame_control.
    """
    h = frame_control(ftype, subtype, **flags) + duration_field(duration_us) + mac_addr(addr1)
    if ftype == TYPE_CTRL:
        if addr2 is not None:
            h += mac_addr(addr2)
    else:
        h += mac_addr(addr2) + mac_addr(addr3) + seq_control(seq, frag)
        if addr4 is not None:
            h += mac_addr(addr4)
        if ftype == TYPE_DATA and subtype & 8:
            h += (qos or 0).to_bytes(2, "little")           # QoS Control (clause 9.2.4.5)
    f = h + bytes(body)
    return with_fcs(f) if add_fcs else f


def mgmt_header(subtype, da, sa, bssid, seq, duration_us=0, **flags) -> bytes:
    """Management frame header (clause 9.3.3.2): Address 1 = DA, 2 = SA, 3 = BSSID. 24 octets, no FCS."""
    return mpdu(TYPE_MGMT, subtype, da, sa, bssid, seq, b"", duration_us, add_fcs=False, **flags)


def ack_frame(ra, duration_us=0) -> bytes:
    """ACK (clause 9.3.1.4): FC, Duration, RA, FCS = 14 octets. Duration is 0 unless More Fragments was set."""
    return mpdu(TYPE_CTRL, ST_ACK, ra, duration_us=duration_us)


def null_data_frame(ra, ta, bssid, seq, to_ds=True, pwr_mgt=0, duration_us=None) -> bytes:
    """Null (no data) frame (clause 9.3.2.1, subtype 4), 28 octets with FCS.

    Address fields per Table 9-26: ToDS=1 (STA -> AP): A1 = BSSID (= RA), A2 = TA, A3 = DA.
    ToDS=0 FromDS=0 (e.g. our illuminators): A1 = RA (= DA), A2 = TA, A3 = BSSID.
    duration_us defaults to SIFS + ACK for a unicast RA, 0 for a group RA.
    """
    ra = mac_addr(ra)
    if duration_us is None:
        duration_us = 0 if ra[0] & 1 else ack_duration_us()
    a3 = mac_addr(bssid)
    return mpdu(TYPE_DATA, ST_NULL, ra, ta, a3, seq, b"", duration_us, to_ds=to_ds, pwr_mgt=pwr_mgt)


def data_frame(ra, ta, a3, seq, payload=b"", to_ds=0, from_ds=0, duration_us=None, qos=None, **flags) -> bytes:
    """Data frame (subtype 0, or QoS Data when qos is given). The caller picks A3 per Table 9-26:
    FromDS=1 (AP -> STA): A1 = DA, A2 = BSSID, A3 = SA. ToDS=1: A1 = BSSID, A2 = SA, A3 = DA."""
    ra = mac_addr(ra)
    if duration_us is None:
        duration_us = 0 if ra[0] & 1 else ack_duration_us()
    st = ST_QOS_DATA if qos is not None else ST_DATA
    return mpdu(TYPE_DATA, st, ra, ta, a3, seq, payload, duration_us, qos=qos, to_ds=to_ds, from_ds=from_ds, **flags)


# ------------------------------------------------------------------ MAC: fields and elements (clause 9.4)
EID_SSID, EID_SUPP_RATES, EID_DS_PARAMS, EID_TIM, EID_ERP, EID_EXT_RATES = 0, 1, 3, 5, 42, 50   # Table 9-77

OFDM_RATES = (6, 9, 12, 18, 24, 36, 48, 54)


def element(eid, payload: bytes) -> bytes:
    """Element (clause 9.4.2.1): Element ID, Length, information."""
    payload = bytes(payload)
    if len(payload) > 255:
        raise ValueError("element too long")
    return bytes([eid, len(payload)]) + payload


def ssid_element(ssid) -> bytes:
    """SSID element (clause 9.4.2.2), 0-32 octets."""
    s = ssid.encode() if isinstance(ssid, str) else bytes(ssid)
    if len(s) > 32:
        raise ValueError("SSID longer than 32 octets")
    return element(EID_SSID, s)


def rate_octet(mbps, basic=False) -> int:
    """Supported Rates octet (clause 9.4.2.3): rate in 500 kb/s units, MSB set for a basic rate."""
    return int(round(mbps * 2)) | (0x80 if basic else 0)


def supported_rates_elements(rates=OFDM_RATES, basic=(6,)) -> bytes:
    """Supported Rates (at most 8 rates) and, if needed, Extended Supported Rates (clause 9.4.2.13)."""
    octs = bytes(rate_octet(r, r in basic) for r in rates)
    out = element(EID_SUPP_RATES, octs[:8])
    if len(octs) > 8:
        out += element(EID_EXT_RATES, octs[8:])
    return out


def ds_params_element(channel) -> bytes:
    """DSSS Parameter Set (clause 9.4.2.4): Current Channel."""
    return element(EID_DS_PARAMS, bytes([channel]))


def tim_element(dtim_count=0, dtim_period=1, bitmap_control=0, partial_bitmap=b"\x00") -> bytes:
    """TIM (clause 9.4.2.5): DTIM Count, DTIM Period, Bitmap Control, Partial Virtual Bitmap (1-251 octets).
    The minimal form, nobody buffered, is 05 04 00 01 00 00."""
    return element(EID_TIM, bytes([dtim_count, dtim_period, bitmap_control]) + bytes(partial_bitmap))


def erp_element(non_erp_present=0, use_protection=0, barker_long=0) -> bytes:
    """ERP element (clause 9.4.2.11), one octet of flags. An ERP AP in 2.4 GHz includes it in beacons."""
    return element(EID_ERP, bytes([(non_erp_present & 1) | (use_protection & 1) << 1 | (barker_long & 1) << 2]))


def capability_info(ess=1, ibss=0, privacy=0, short_preamble=0, short_slot=1) -> bytes:
    """Capability Information (clause 9.4.1.4): B0 ESS, B1 IBSS, B4 Privacy, B5 Short Preamble,
    B10 Short Slot Time (ERP: 9 us slot when every member supports it)."""
    v = (ess & 1) | (ibss & 1) << 1 | (privacy & 1) << 4 | (short_preamble & 1) << 5 | (short_slot & 1) << 10
    return v.to_bytes(2, "little")


def channel_mhz(ch) -> int:
    """2.4 GHz channel centre (clause 19.3.15 / 17.3.8.4.3 numbering): 2407 + 5 ch MHz for ch 1..13, 2484 for 14."""
    if ch == 14:
        return 2484
    if not 1 <= ch <= 13:
        raise ValueError("2.4 GHz channel must be 1..14")
    return 2407 + 5 * ch


def beacon_body(ssid, channel, timestamp_us=0, beacon_interval_tu=100, rates=OFDM_RATES, basic=(6,),
                dtim_period=1, dtim_count=0, erp=True, capability=None) -> bytes:
    """Beacon frame body (clause 9.3.3.3, Table 9-27 order): Timestamp (8), Beacon Interval (2, TU = 1024 us),
    Capability (2), SSID, Supported Rates, DSSS Parameter Set, TIM, ERP, Extended Supported Rates."""
    cap = capability if capability is not None else capability_info()
    b = int(timestamp_us).to_bytes(8, "little") + int(beacon_interval_tu).to_bytes(2, "little") + cap
    rates_el = supported_rates_elements(rates, basic)
    b += ssid_element(ssid) + rates_el[:2 + rates_el[1]] + ds_params_element(channel)
    b += tim_element(dtim_count, dtim_period)
    if erp:
        b += erp_element()
    b += rates_el[2 + rates_el[1]:]                      # Extended Supported Rates, if any
    return b


def beacon_frame(bssid, ssid, channel, seq=0, timestamp_us=0, beacon_interval_tu=100, **kw) -> bytes:
    """Beacon MPDU with FCS: DA broadcast, SA = BSSID, Duration 0 (group addressed)."""
    return with_fcs(mgmt_header(ST_BEACON, BROADCAST, bssid, bssid, seq)
                    + beacon_body(ssid, channel, timestamp_us, beacon_interval_tu, **kw))


def probe_response_frame(da, bssid, ssid, channel, seq=0, timestamp_us=0, beacon_interval_tu=100,
                         duration_us=None, **kw) -> bytes:
    """Probe Response (clause 9.3.3.10 in 2016 numbering): the beacon body without the TIM element
    (Table 9-35 has no TIM), unicast to the prober, Duration = SIFS + ACK."""
    kw.pop("dtim_period", None)
    kw.pop("dtim_count", None)
    erp = kw.pop("erp", True)
    rates = kw.pop("rates", OFDM_RATES)
    basic = kw.pop("basic", (6,))
    cap = kw.pop("capability", None) or capability_info()
    if kw:
        raise TypeError(f"unexpected arguments {sorted(kw)}")
    rates_el = supported_rates_elements(rates, basic)
    b = int(timestamp_us).to_bytes(8, "little") + int(beacon_interval_tu).to_bytes(2, "little") + cap
    b += ssid_element(ssid) + rates_el[:2 + rates_el[1]] + ds_params_element(channel)
    if erp:
        b += erp_element()
    b += rates_el[2 + rates_el[1]:]
    dur = ack_duration_us() if duration_us is None else duration_us
    return with_fcs(mgmt_header(ST_PROBE_RESP, da, bssid, bssid, seq, dur) + b)


def auth_frame(da, bssid, seq=0, auth_seq=2, status=0, algorithm=0, duration_us=None) -> bytes:
    """Authentication (clause 9.3.3.12): Algorithm Number (0 = Open System, clause 9.4.1.1), Transaction
    Sequence Number (clause 9.4.1.2; the AP's reply in Open System is 2), Status Code (clause 9.4.1.9; 0 = success)."""
    body = algorithm.to_bytes(2, "little") + auth_seq.to_bytes(2, "little") + status.to_bytes(2, "little")
    dur = ack_duration_us() if duration_us is None else duration_us
    return with_fcs(mgmt_header(ST_AUTH, da, bssid, bssid, seq, dur) + body)


def assoc_response_frame(da, bssid, seq=0, aid=1, status=0, rates=OFDM_RATES, basic=(6,), erp=True,
                         capability=None, duration_us=None) -> bytes:
    """Association Response (clause 9.3.3.7): Capability, Status Code, AID, Supported Rates, [Ext Rates], [ERP].

    The AID field (clause 9.4.1.8) carries the AID (1..2007) with its two MSBs set to 1."""
    if not 1 <= aid <= 2007:
        raise ValueError("AID must be 1..2007")
    cap = capability if capability is not None else capability_info()
    body = cap + status.to_bytes(2, "little") + (aid | 0xC000).to_bytes(2, "little")
    body += supported_rates_elements(rates, basic)
    if erp:
        body += erp_element()
    dur = ack_duration_us() if duration_us is None else duration_us
    return with_fcs(mgmt_header(ST_ASSOC_RESP, da, bssid, bssid, seq, dur) + body)
