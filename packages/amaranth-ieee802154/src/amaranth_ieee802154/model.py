"""Numpy golden model for the IEEE 802.15.4 2.4 GHz O-QPSK PHY (250 kb/s, 2 Mchip/s, half-sine).

Three parts:
- the standard's constants (chip table, SFD, CRC) and frame building;
- a waveform generator (analytic half-sine O-QPSK at any sample rate, with timing offset, clock error,
  carrier offset, phase, noise, a DDC-like channel filter and int16 quantisation), plus the bit-exact
  60 MS/s integer waveform that `ZigbeeTx` must produce;
- `rx_model`: a bit-exact model of `ZigbeeRx` (same integer arithmetic, same state machine, same
  sample indices), so the Amaranth simulation can be checked event-for-event against it and the
  sensitivity sweeps can run here at numpy speed.

Bit order (802.15.4-2020 12.2.3/12.2.4): each octet goes out low nibble first; a nibble's value is the
symbol number; chip c0 of a symbol is sent first, even chips on I, odd chips on Q (Q delayed by Tc).
"""
import numpy as np

from amaranth_dsp.logenc import log_encode_np
from scipy import signal

CHIP_RATE = 2_000_000
TC = 1.0 / CHIP_RATE

# Symbol 0, chips c0..c31 (802.15.4 Table 12-1). Symbols 1..7 are this rotated right by 4k chips;
# symbols 8..15 are 0..7 with the odd-indexed chips inverted.
SYM0 = "11011001110000110101001000101110"
SFD = 0xA7
PREAMBLE = bytes(4)


def chip_table():
    base = [int(c) for c in SYM0]
    t = []
    for s in range(8):
        t.append(base[len(base) - 4 * s:] + base[:len(base) - 4 * s])
    for s in range(8):
        t.append([c ^ (n & 1) for n, c in enumerate(t[s])])
    return t


CHIPS = chip_table()


def freq_patterns():
    """The 16 symbols as MSK frequency-sign chips: bit j (1..31) = 1 when the carrier phase rises over
    chip interval j of the symbol (between the centres of chips j-1 and j). Bit 0 depends on the
    previous symbol's last chip and is left 0 (masked by the receiver).

    Over interval n, the phase moves from chip n-1's axis to chip n's axis; with a = 2c-1 the sign of
    that quarter turn is (-1)^(n+1) * a[n-1] * a[n]."""
    pats = []
    for s in range(16):
        c = CHIPS[s]
        v = 0
        for n in range(1, 32):
            same = c[n - 1] == c[n]
            f = same if (n & 1) else not same
            v |= int(f) << n
        pats.append(v)
    return pats


FPAT = freq_patterns()
MASK = 0xFFFFFFFE


def crc16(data, crc=0):
    """802.15.4 FCS: ITU-T x^16+x^12+x^5+1, init 0, bits LSB first (= CRC-16/KERMIT). Appended
    low byte first; the residue over PSDU+FCS is 0."""
    for byte in data:
        for k in range(8):
            fb = ((byte >> k) & 1) ^ (crc & 1)
            crc >>= 1
            if fb:
                crc ^= 0x8408
    return crc


def with_fcs(mpdu_wo_fcs):
    c = crc16(mpdu_wo_fcs)
    return bytes(mpdu_wo_fcs) + bytes([c & 0xFF, c >> 8])


def make_psdu(rng, length, ack_req=None, seq=None):
    """Random MAC frame of `length` bytes (incl. FCS), FCF bit 5 = AR, byte 2 = sequence number."""
    assert 5 <= length <= 127
    body = bytearray(rng.integers(0, 256, length - 2, dtype=np.uint8).tobytes())
    if ack_req is not None:
        body[0] = (body[0] & ~0x20) | (0x20 if ack_req else 0)
    if seq is not None:
        body[2] = seq
    return with_fcs(bytes(body))


def ppdu(psdu):
    """Preamble + SFD + PHR + PSDU, as transmitted."""
    assert len(psdu) <= 127
    return PREAMBLE + bytes([SFD, len(psdu)]) + bytes(psdu)


def bytes_to_symbols(data):
    out = []
    for b in data:
        out += [b & 0xF, b >> 4]
    return out


def bytes_to_chips(data):
    chips = []
    for s in bytes_to_symbols(data):
        chips += CHIPS[s]
    return np.array(chips, dtype=np.int8)


def oqpsk_baseband(chips, t):
    """Unit-amplitude half-sine O-QPSK evaluated at times t (seconds, chip 0 starts at t=0).
    I carries even chips, Q odd chips; each pulse spans 2*Tc. Zero outside the frame."""
    a = 2.0 * chips.astype(np.float64) - 1.0
    n = len(a)
    x = t / TC
    k = np.floor(x).astype(np.int64)
    out = np.zeros(len(t), dtype=np.complex128)
    for back in (0, 1):                      # the pulses of chip k and chip k-1 are the active ones
        m = k - back
        ok = (m >= 0) & (m < n)
        tau = x - m                          # 0..2 in chip periods
        p = np.where(ok, np.sin(np.pi * tau / 2.0), 0.0) * np.where(ok, a[np.clip(m, 0, n - 1)], 0.0)
        even = (m & 1) == 0
        out += np.where(even, p, 0.0) + 1j * np.where(even, 0.0, p)
    return out


def frame_duration(nchips):
    return (nchips + 1) * TC


# ---- bit-exact modulator output -------------------------------------------------------------------

TX_SPS = 30                     # 60 MS/s / 2 Mchip/s
TX_AMP = 2047                   # 12-bit amplitude in the 16-bit field
SIN_Q = [int(round(TX_AMP * np.sin(np.pi * k / 60))) for k in range(31)]   # sin(pi k/60), k=0..30


def _s(k):                      # sin(pi k/60) * 2047 for k=0..59, from the quarter table
    return SIN_Q[k] if k <= 30 else SIN_Q[60 - k]


def tx_golden(ppdu_bytes):
    """The exact integer (i, q) sequence ZigbeeTx emits for these PPDU bytes: one sample per stb,
    30 per chip, plus a one-chip tail where the last (odd, Q) pulse finishes."""
    chips = bytes_to_chips(ppdu_bytes)
    n = len(chips)
    a = [1 if c else -1 for c in chips]
    i_out, q_out = [], []
    for u in range((n + 1) * TX_SPS):
        k, ph = divmod(u, TX_SPS)
        iv = qv = 0
        for m in (k, k - 1):
            if 0 <= m < n:
                v = a[m] * _s(u - m * TX_SPS)
                if m & 1:
                    qv += v
                else:
                    iv += v
        i_out.append(iv)
        q_out.append(qv)
    return np.array(i_out, dtype=np.int64), np.array(q_out, dtype=np.int64)


# ---- channel --------------------------------------------------------------------------------------

def channel_taps():
    """Stand-in for the DDC's channel filter at 10 MS/s (same remez spec as amaranth_dsp.ddc's
    'zigbee' taps when this was written: pass 1.1 MHz, stop from 3.4 MHz, 19 taps), unity DC gain."""
    h = signal.remez(19, [0, 1.1, 3.4, 5.0], [1, 0], weight=[1, 30], fs=10.0)
    return h / h.sum()


def make_rx_samples(rng, frames, fs=10e6, gap_before=400, gap_after=400, cfo=0.0, phase=None,
                    ecn0_db=None, dbfs=-12.0, timing=None, ppm=0.0, filt=True):
    """Complex int16 samples at fs holding `frames` (list of PPDU byte strings) back to back with
    gaps (in samples). Ec/N0 is chip energy over complex noise PSD; noise is white at fs before the
    channel filter. dbfs is the signal's envelope level (|x| of the clean signal) re full scale."""
    if phase is None:
        phase = rng.uniform(0, 2 * np.pi)
    if timing is None:
        timing = rng.uniform(0, 1)
    pieces = [np.zeros(gap_before, dtype=np.complex128)]
    starts = []
    pos = gap_before
    for f in frames:
        chips = bytes_to_chips(f)
        nsamp = int(np.ceil(frame_duration(len(chips)) * fs)) + 2
        t = (np.arange(nsamp) - timing) / fs * (1.0 + ppm * 1e-6)
        pieces.append(oqpsk_baseband(chips, t))
        starts.append(pos + timing)
        pos += nsamp
        pieces.append(np.zeros(gap_after, dtype=np.complex128))
        pos += gap_after
    x = np.concatenate(pieces)
    nn = np.arange(len(x))
    x = x * np.exp(1j * (2 * np.pi * cfo * nn / fs + phase))
    if ecn0_db is not None:
        sigma2 = (fs / CHIP_RATE) / (10 ** (ecn0_db / 10))       # unit signal power
        x = x + np.sqrt(sigma2 / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    if filt:
        x = np.convolve(x, channel_taps(), mode="full")[:len(x)]
    amp = 32767 * 10 ** (dbfs / 20)
    i = np.clip(np.round(x.real * amp), -32768, 32767).astype(np.int64)
    q = np.clip(np.round(x.imag * amp), -32768, 32767).astype(np.int64)
    return i, q, starts


def noise_only(rng, n, dbfs=-12.0, filt=True):
    x = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2)
    if filt:
        x = np.convolve(x, channel_taps(), mode="full")[:n]
        x /= np.sqrt(np.mean(np.abs(x) ** 2))
    amp = 32767 * 10 ** (dbfs / 20)
    return (np.clip(np.round(x.real * amp), -32768, 32767).astype(np.int64),
            np.clip(np.round(x.imag * amp), -32768, 32767).astype(np.int64))


def tx_to_rx_rate(i60, q60):
    """60 MS/s modulator output -> 10 MS/s, filtered and decimated by 6 (a crude DDC stand-in)."""
    x = (i60 + 1j * q60).astype(np.complex128) / TX_AMP
    h = signal.firwin(61, 2.0e6, fs=60e6)
    y = np.convolve(x, h, mode="full")[30:30 + len(x)]
    return y[::6]


# ---- bit-exact receiver model ---------------------------------------------------------------------
#
# Front end: b[n] = sign of Im(x[n] conj(x[n-5])), the MSK frequency sign over one chip (5 samples).
# Correlator: the last 160 bits (one symbol) against each symbol's frequency pattern with every chip
# repeated over all 5 of its sample phases, i.e. a 155-bit Hamming match (the first chip, which depends
# on the previous symbol, is masked). Summing the five sample phases is worth about 3 dB over slicing
# one phase per chip (measured: symbol error rate 9 % vs 29 % at Ec/N0 = 0 dB), for no multipliers.

SPS = 5                 # samples per chip at 10 MS/s
SYM_LEN = 32 * SPS      # 160 samples per symbol
NBITS = SYM_LEN - SPS   # 155 bits compared per symbol
T_ACQ = 106             # symbol-0 matches (of 155) that start a timing window in search
T_SYM = 98              # matches a preamble/SFD symbol needs to keep the lock
WIN = 4                 # samples after the first hit in which the correlation peak is picked
RESUME = 32             # after an abort or a frame, search restarts at (last symbol's sample) + this
MAX_ZEROS = 12          # preamble symbols tolerated after acquisition before giving up
MIN_LEN_CRC = 5         # shortest PSDU that can have crc_ok (an ACK); all-zero short frames pass CRC
OFFSETS = (0, -1, 1)    # timing offsets tried per symbol, in this order (ties keep the first)


def expanded_patterns():
    """16 x 160 bits as ints: bit p (0 = oldest sample of the window) = FPAT bit p // 5."""
    out = []
    for s in range(16):
        v = 0
        for p in range(SYM_LEN):
            v |= ((FPAT[s] >> (p // SPS)) & 1) << p
        out.append(v)
    return out


EPAT = expanded_patterns()
EMASK = ((1 << SYM_LEN) - 1) & ~((1 << SPS) - 1)


def rx_bits(i, q):
    """b[n] = 1 when Im(x[n] * conj(x[n-5])) > 0, i.e. q[n]*i[n-5] > i[n]*q[n-5] (x[<0] = 0)."""
    i = np.asarray(i, dtype=np.int64)
    q = np.asarray(q, dtype=np.int64)
    i5 = np.concatenate([np.zeros(SPS, np.int64), i[:-SPS]])
    q5 = np.concatenate([np.zeros(SPS, np.int64), q[:-SPS]])
    return (q * i5 > i * q5).astype(np.int64)


def _pm(pat):
    """Pattern as +-1 per window position, 0 where masked."""
    a = np.array([1 if (pat >> p) & 1 else -1 for p in range(SYM_LEN)], dtype=np.int64)
    a[:SPS] = 0
    return a


EPM = np.array([_pm(p) for p in EPAT])          # 16 x 160


class _Rssi:
    """acc += min((i^2+q^2) >> 6, 2^24-1) - (acc >> 6), per sample; rssi = log_encode(acc >> 6). Lazily advanced."""

    def __init__(self, i, q):
        p = (np.asarray(i, np.int64) ** 2 + np.asarray(q, np.int64) ** 2) >> 6
        self.pw = np.minimum(p, (1 << 24) - 1).tolist()
        self.acc = 0
        self.n = -1

    def at(self, n):
        assert n >= self.n
        while self.n < n:
            self.n += 1
            self.acc = self.acc + self.pw[self.n] - (self.acc >> 6)
        return log_encode_np(self.acc >> 6)


def rx_front(i, q):
    """(bits as +-1 padded with 161 leading -1s, m0[n] = symbol-0 matches of the window ending at n)."""
    b = rx_bits(i, q)
    bp = np.concatenate([-np.ones(SYM_LEN + 1, np.int64), 2 * b - 1])
    c = np.correlate(bp[2:], EPM[0], mode="valid")       # c[n] = sum_p E0[p] * bpm[n-159+p]
    return bp, (NBITS + c) // 2


def window_matches(bp, n):
    """matches against all 16 patterns of the window ending at sample n."""
    w = bp[n + 2:n + 2 + SYM_LEN]                        # bpm[n-159 .. n]
    return (NBITS + EPM @ w) // 2


def rx_model(i, q, trace=None):
    """Returns the event list the gateware should produce, in order:
    ('sof', length, rssi), ('byte', value) ..., ('eof', crc_ok, ack_req, seq).
    If `trace` is a list, (sample, state, ...) diagnostics are appended to it."""
    bp, m0 = rx_front(i, q)
    N = len(m0)
    hits = np.flatnonzero(m0 >= T_ACQ)
    rssi = _Rssi(i, q)
    ev = []
    n = 0
    while True:
        h = np.searchsorted(hits, n)
        if h >= len(hits):
            break
        first = int(hits[h])
        if first + WIN >= N:
            break
        best, bestn = int(m0[first]), first
        for k in range(1, WIN + 1):
            if m0[first + k] > best:
                best, bestn = int(m0[first + k]), first + k
        if trace is not None:
            trace.append((bestn, "acq", best))
        t = bestn + SYM_LEN
        state, zeros, nib, length, cnt, crc = "pre", 0, 0, 0, 0, 0
        b0 = b2 = 0
        rssi_hold = 0
        while True:
            if t + 1 >= N:
                return ev
            cand_rssi = rssi.at(t)
            best, bsym, boff = -1, 0, 0
            for off in OFFSETS:
                ms = window_matches(bp, t + off)
                for s in range(16):
                    if ms[s] > best:
                        best, bsym, boff = int(ms[s]), s, off
            if trace is not None:
                trace.append((t, state, bsym, best, boff))
            done = False
            if state == "pre":
                if best < T_SYM:
                    done = True
                elif bsym == 0:
                    zeros += 1
                    done = zeros > MAX_ZEROS
                elif bsym == (SFD & 0xF) and zeros >= 1:
                    state = "sfd2"
                else:
                    done = True
            elif state == "sfd2":
                if bsym == (SFD >> 4) and best >= T_SYM:
                    state, rssi_hold = "phr0", cand_rssi
                else:
                    done = True
            elif state == "phr0":
                nib, state = bsym, "phr1"
            elif state == "phr1":
                length = ((bsym << 4) | nib) & 0x7F
                ev.append(("sof", length, rssi_hold))
                if length == 0:
                    ev.append(("eof", 0, 0, 0))
                    done = True
                else:
                    state, cnt, crc, b0, b2 = "d0", 0, 0, 0, 0
            elif state == "d0":
                nib, state = bsym, "d1"
            elif state == "d1":
                byte = (bsym << 4) | nib
                ev.append(("byte", byte))
                crc = crc16([byte], crc)
                if cnt == 0:
                    b0 = byte
                if cnt == 2:
                    b2 = byte
                cnt += 1
                state = "d0"
                if cnt == length:
                    ok = int(crc == 0 and length >= MIN_LEN_CRC)
                    ev.append(("eof", ok, (b0 >> 5) & 1, b2))
                    done = True
            if done:
                n = t + RESUME
                break
            t = t + SYM_LEN + boff
    return ev


def frames_from_events(ev):
    """Group events into [(length, rssi, bytes, crc_ok, ack_req, seq)]."""
    out, cur = [], None
    for e in ev:
        if e[0] == "sof":
            cur = [e[1], e[2], bytearray()]
        elif e[0] == "byte" and cur is not None:
            cur[2].append(e[1])
        elif e[0] == "eof" and cur is not None:
            out.append((cur[0], cur[1], bytes(cur[2]), e[1], e[2], e[3]))
            cur = None
    return out
