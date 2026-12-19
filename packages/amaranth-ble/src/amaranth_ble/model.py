"""Golden model for the BLE LE 1M PHY blocks (numpy).

Three layers:
  * bit-level link-layer framing (preamble, access address, whitening, CRC-24), used by tests and
    by the modulator's ROM generator;
  * signal generation and a channel/DDC emulation (carrier offset, phase, timing, AWGN, decimation to
    4 MS/s through the same kind of channel filter the Ddc uses);
  * `rx_model`: an integer model of the BleRx algorithm, step for step, so the hardware can be
    compared byte-for-byte and SNR sweeps can run without the (slow) simulator.

Bit order: every list of "air bits" is in transmission order. Bytes go LSB first. Bit value 1 is a
positive frequency deviation (BLE Core Vol 6 Part A 3.1), i.e. a counter-clockwise rotation of i+jq.
"""
import math

import numpy as np

from amaranth_dsp.logenc import log_encode_np
from scipy import signal

AA_ADV = 0x8E89BED6
CRC_INIT_ADV = 0x555555
SPS_RX = 4            # receiver input: 4 MS/s, 4 samples per symbol
SPS_TX = 60           # modulator output: 60 MS/s

# ---------------------------------------------------------------------------------------------
# Link layer
# ---------------------------------------------------------------------------------------------


def byte_bits(data):
    """Bytes -> bits, LSB of each byte first."""
    return [(b >> k) & 1 for b in data for k in range(8)]


def bits_bytes(bits):
    out = []
    for n in range(0, len(bits) - len(bits) % 8, 8):
        out.append(sum(bits[n + k] << k for k in range(8)))
    return bytes(out)


def preamble_bits(aa):
    """8 alternating bits whose last bit differs from the AA's first (LSB): 0xAA if AA[0]==0, else 0x55."""
    a0 = aa & 1
    return [a0 ^ (k & 1) for k in range(8)]


def aa_bits(aa):
    return [(aa >> k) & 1 for k in range(32)]


def reverse24(v):
    return int(f"{v & 0xFFFFFF:024b}"[::-1], 2)


def crc24_state(pdu, crc_init=CRC_INIT_ADV):
    """CRC-24 (poly x^24+x^10+x^9+x^6+x^4+x^3+x+1) over the PDU, LSB-first, reflected register.

    Register bit 0 is the first CRC bit on air. The register is preset with crc_init bit-reversed over
    all 24 bits (spec: position 0 = LSB of CRCInit, and position 23 goes out first).
    """
    state = reverse24(crc_init)
    for b in pdu:
        for k in range(8):
            nb = (state ^ (b >> k)) & 1
            state >>= 1
            if nb:
                state |= 1 << 23
                state ^= 0x5A6000
    return state


def crc24_bytes(pdu, crc_init=CRC_INIT_ADV):
    """The three CRC bytes as they appear after the PDU (each sent LSB first)."""
    s = crc24_state(pdu, crc_init)
    return bytes([s & 0xFF, (s >> 8) & 0xFF, (s >> 16) & 0xFF])


def whitening_bits(n, channel_index):
    """x^7 + x^4 + 1; position 0 preset to 1, positions 1..6 = channel index MSB..LSB; output from position 6."""
    p = [1] + [(channel_index >> (5 - k)) & 1 for k in range(6)]
    out = []
    for _ in range(n):
        o = p[6]
        out.append(o)
        p = [o, p[0], p[1], p[2], p[3] ^ o, p[4], p[5]]
    return out


def frame_bits(pdu, aa=AA_ADV, channel_index=37, crc_init=CRC_INIT_ADV, crc=None):
    """Air bits for one LE 1M packet: preamble, AA, whitened (PDU + CRC)."""
    if crc is None:
        crc = crc24_bytes(pdu, crc_init)
    body = byte_bits(bytes(pdu) + bytes(crc))
    w = whitening_bits(len(body), channel_index)
    return preamble_bits(aa) + aa_bits(aa) + [b ^ x for b, x in zip(body, w)]


def make_pdu(rng, length, header0=None):
    """A PDU: header byte, length byte, `length` random payload bytes."""
    if header0 is None:
        header0 = int(rng.integers(0, 256))
    return bytes([header0, length]) + bytes(rng.integers(0, 256, length, dtype=np.uint8).tolist())


# ---------------------------------------------------------------------------------------------
# Modulation
# ---------------------------------------------------------------------------------------------


def gauss_pulse(sps, bt=0.5, span=3, osr=32):
    """Gaussian-filtered rectangular frequency pulse, truncated to `span` symbols and normalised to
    unit area. Returned as per-sample areas, length span*sps; symbol's own interval is the middle third."""
    n = span * sps * osr
    t = (np.arange(n) + 0.5) / (sps * osr) - span / 2.0          # in symbols, centred on the pulse
    sig = math.sqrt(math.log(2)) / (2 * math.pi * bt)
    # rect(-1/2..1/2) convolved with a Gaussian of std sig: difference of two Gaussian CDFs
    from scipy.special import erf
    g = 0.5 * (erf((t + 0.5) / (sig * math.sqrt(2))) - erf((t - 0.5) / (sig * math.sqrt(2))))
    g = g.reshape(span * sps, osr).sum(axis=1)
    return g / g.sum()


def tx_inc_rom(sps=SPS_TX, acc_bits=20, bt=0.5, h=0.5):
    """Phase-increment ROM of the modulator: index = (pattern << log2) ... laid out [pattern][j].

    pattern = b_prev | b_cur << 1 | b_next << 2; value = phase step (2*pi = 2**acc_bits) at sample j
    of the current symbol.
    """
    p = gauss_pulse(sps, bt)
    scale = (1 << acc_bits) * h / 2.0      # h*pi per symbol, in units of 2*pi = 2**acc_bits
    rom = np.zeros((8, sps), dtype=np.int64)
    for pat in range(8):
        a_p = 2 * (pat & 1) - 1
        a_c = 2 * ((pat >> 1) & 1) - 1
        a_n = 2 * ((pat >> 2) & 1) - 1
        for j in range(sps):
            v = a_p * p[j + 2 * sps] + a_c * p[j + sps] + a_n * p[j]
            rom[pat, j] = int(round(scale * v))
    return rom


def tx_cos_table(phase_bits=10, amp=2047):
    n = 1 << phase_bits
    return [int(round(amp * math.cos(2 * math.pi * k / n))) for k in range(n)]


def tx_model(bits, sps=SPS_TX, acc_bits=20, phase_bits=10, amp=2047):
    """Bit-exact model of BleTx: integer I/Q (12-bit amplitude) for the given air bits.

    The symbol before the first bit is taken as its complement (continuing the alternation), and one
    pad symbol of 0 follows the last bit for the Gaussian tail; output covers len(bits) symbols.
    """
    rom = tx_inc_rom(sps, acc_bits)
    cos = tx_cos_table(phase_bits, amp)
    n = 1 << phase_bits
    seq = [bits[0] ^ 1] + list(bits) + [0]
    acc = 0
    out_i, out_q = [], []
    for k in range(len(bits)):
        pat = seq[k] | (seq[k + 1] << 1) | (seq[k + 2] << 2)
        for j in range(sps):
            acc = (acc + int(rom[pat, j])) & ((1 << acc_bits) - 1)
            idx = acc >> (acc_bits - phase_bits)
            out_i.append(cos[idx])
            out_q.append(cos[(idx - n // 4) % n])          # sin(x) = cos(x - pi/2)
    return np.array(out_i), np.array(out_q)


def gfsk(bits, sps, bt=0.5, h=0.5):
    """Float GFSK baseband (unit amplitude), same pulse and edge convention as tx_model."""
    p = gauss_pulse(sps, bt)
    seq = np.array([bits[0] ^ 1] + list(bits) + [0]) * 2 - 1
    up = np.zeros(len(seq) * sps)
    up[::sps] = seq
    # seq[k] starts at (k-1)*sps; its pulse spans one symbol either side, so output index o of the
    # convolution is time o - 2*sps relative to the first bit.
    f = np.convolve(up, p)[2 * sps:2 * sps + len(bits) * sps]
    ph = np.cumsum(f) * math.pi * h
    return np.exp(1j * ph)


# ---------------------------------------------------------------------------------------------
# Channel and DDC emulation
# ---------------------------------------------------------------------------------------------

def ble_channel_taps():
    """The Ddc's BLE channel filter (copied from amaranth_dsp/ddc.py design_taps('ble'), 2 Dec 2026)."""
    h = signal.remez(27, [0, 0.55, 1.35, 2.0], [1, 0], weight=[1, 30], fs=4.0)
    return h / h.sum()


def channel(x60, rng, ebn0_db=None, cfo_hz=0.0, level_dbfs=-10.0, lead=200, tail=100,
            phase=None, timing=None):
    """60 MS/s unit-amplitude baseband -> 4 MS/s int16 I/Q as the Ddc would deliver it.

    Adds `lead` and `tail` samples (at 4 MS/s) of signal-free time, a carrier offset, a random start
    phase, a random fractional timing offset (1/15-sample steps) and AWGN at the given Eb/N0 (defined
    at 60 MS/s before any filtering: sigma^2 = sps / (Eb/N0) for unit amplitude).
    """
    fs = 60e6
    x = np.concatenate([np.zeros(lead * 15, complex), x60, np.zeros(tail * 15, complex)])
    if timing is None:
        timing = int(rng.integers(0, 15))
    x = np.concatenate([np.zeros(timing, complex), x])
    if phase is None:
        phase = rng.uniform(0, 2 * math.pi)
    n = np.arange(len(x))
    x = x * np.exp(1j * (2 * math.pi * cfo_hz * n / fs + phase))
    if ebn0_db is not None:
        sigma2 = SPS_TX / 10 ** (ebn0_db / 10)
        x = x + math.sqrt(sigma2 / 2) * (rng.standard_normal(len(x)) + 1j * rng.standard_normal(len(x)))
    y = signal.resample_poly(x, 1, 15)
    y = np.convolve(y, ble_channel_taps())[:len(y)]
    amp = 32767 * 10 ** (level_dbfs / 20)
    i = np.clip(np.round(y.real * amp), -32768, 32767).astype(np.int64)
    q = np.clip(np.round(y.imag * amp), -32768, 32767).astype(np.int64)
    return i, q


def noise_only(rng, n, level_dbfs=-10.0):
    """Filtered complex noise at 4 MS/s with RMS amplitude at level_dbfs."""
    x = rng.standard_normal(n * 15 + 400) + 1j * rng.standard_normal(n * 15 + 400)
    y = signal.resample_poly(x, 1, 15)
    y = np.convolve(y, ble_channel_taps())[:len(y)][10:10 + n]
    y = y / np.sqrt(np.mean(np.abs(y) ** 2))
    amp = 32767 * 10 ** (level_dbfs / 20)
    i = np.clip(np.round(y.real * amp), -32768, 32767).astype(np.int64)
    q = np.clip(np.round(y.imag * amp), -32768, 32767).astype(np.int64)
    return i, q


# ---------------------------------------------------------------------------------------------
# Receiver model (mirrors BleRx)
# ---------------------------------------------------------------------------------------------

CORDIC_ITERS = 12
CORDIC_ATAN = [int(round(math.atan(2.0 ** -k) / math.pi * 32768)) for k in range(CORDIC_ITERS)]


def cordic(i, q):
    """Vectoring CORDIC exactly as BleRx does it: returns (phase 16-bit unsigned, magnitude x)."""
    x = np.asarray(i, np.int64) << 2
    y = np.asarray(q, np.int64) << 2
    neg = x < 0
    x = np.where(neg, -x, x)
    y = np.where(neg, -y, y)
    z = np.where(neg, 0x8000, 0).astype(np.int64)
    for k in range(CORDIC_ITERS):
        pos = y >= 0
        xs, ys = x >> k, y >> k
        x, y, z = (np.where(pos, x + ys, x - ys), np.where(pos, y - xs, y + xs),
                   np.where(pos, z + CORDIC_ATAN[k], z - CORDIC_ATAN[k]))
    return z & 0xFFFF, x


def discriminator(i, q):
    """s[n] = (phi[n] - phi[n-4]) as signed 16 bit, >> 4: 12-bit symbol-integrated frequency."""
    ph, mag = cordic(i, q)
    prev = np.concatenate([np.zeros(4, np.int64), ph[:-4]])
    f4 = (ph - prev) & 0xFFFF
    f4 = np.where(f4 >= 0x8000, f4 - 0x10000, f4)
    return f4 >> 4, mag


class RxParams:
    def __init__(self, hmax=4, cp_min=1600, caa_min=9000):
        self.hmax = hmax          # max AA bit errors
        self.cp_min = cp_min      # min preamble alternation energy  (sum of 8 taps, s units)
        self.caa_min = caa_min    # min AA soft correlation          (sum of 32 taps)


def correlate(s, aa, prm):
    """Per-sample detector outputs (vectorised): ok[n], metric[n], d[n] (DC estimate)."""
    n = len(s)
    pad = np.concatenate([np.zeros(156, np.int64), s])
    taps = np.stack([pad[156 - 4 * (39 - m): 156 - 4 * (39 - m) + n] for m in range(40)])
    pre = np.array(preamble_bits(aa))[:, None]
    aab = np.array(aa_bits(aa))[:, None]
    P = taps[:8].sum(axis=0)
    Cp = np.where(pre == 1, taps[:8], -taps[:8]).sum(axis=0)
    d = P >> 3
    e = taps[8:] - d
    bits = (e > 0).astype(np.int64)
    err = (bits != aab).sum(axis=0)
    Caa = np.where(aab == 1, e, -e).sum(axis=0)
    ok = (err <= prm.hmax) & (Cp >= prm.cp_min) & (Caa >= prm.caa_min)
    return ok, Caa + Cp, d


def rx_model(i, q, aa=AA_ADV, channel_index=37, crc_init=CRC_INIT_ADV, prm=None):
    """Returns a list of dicts: sof (sample index), data (bytes), crc_ok, rssi."""
    prm = prm or RxParams()
    s, mag = discriminator(i, q)
    ok, metric, d = correlate(s, aa, prm)
    # rssi: EMA of mag with alpha 1/16, latched at sync, log-encoded (amaranth_dsp/logenc.py)
    ema = np.zeros(len(s), np.int64)
    e = 0
    m3 = mag
    for n in range(len(s)):
        e = e + ((m3[n] - e) >> 4)
        ema[n] = e
    pkts = []
    n = 0
    N = len(s)
    while n < N:
        if not ok[n]:
            n += 1
            continue
        n0 = n
        best, boff = metric[n0], 0
        for k in range(1, 3):
            if n0 + k < N and ok[n0 + k] and metric[n0 + k] > best:
                best, boff = metric[n0 + k], k
        nb = n0 + boff
        dc = d[nb]
        commit = n0 + 2
        pkt = {"sof": commit, "rssi": log_encode_np(ema[commit]) if commit < N else 0, "data": b"", "crc_ok": False,
               "complete": False}
        w = whitening_bits(8 * 260, channel_index)
        crc = reverse24(crc_init)
        out_bits = []
        length = None
        bad = False
        k = 0
        t = nb + 4
        nbits_crc = 0
        while t < N:
            db = int(s[t] - dc > 0) ^ w[k]
            k += 1
            if length is None or len(out_bits) < 8 * (2 + length):
                out_bits.append(db)
                nb_ = (crc ^ db) & 1
                crc >>= 1
                if nb_:
                    crc |= 1 << 23
                    crc ^= 0x5A6000
                if len(out_bits) == 16:
                    length = bits_bytes(out_bits[8:16])[0]
            else:
                if db != (crc & 1):
                    bad = True
                crc >>= 1
                nbits_crc += 1
                if nbits_crc == 24:
                    pkt["complete"] = True
                    break
            t += 4
        pkt["data"] = bits_bytes(out_bits)
        pkt["crc_ok"] = pkt["complete"] and not bad
        pkt["eof"] = t
        pkts.append(pkt)
        n = t + 1
    return pkts
