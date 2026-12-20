"""Synthetic 60 MS/s test streams for the Wi-Fi gateware tests: model.tx_frame bursts through a small multipath
channel and a carrier offset, resampled x3, shifted to the window position of Wi-Fi channel 1 (LO - 17 MHz, at the
NCO's exact frequency), noise, 12-bit rounding."""
import numpy as np
from scipy import signal as sps

from . import model as m
from . import fixed as fx


def frames_spec(n, seed=3, rates=(6, 9, 24, 6, 54, 9), lens=(20, 60)):
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        rate = rates[k % len(rates)]
        psdu = bytes(rng.integers(0, 256, int(rng.integers(*lens)), dtype=np.uint8))
        psdu += m.fcs(psdu)
        taps = np.zeros(4, complex); taps[0] = 1
        taps[1:] = (rng.standard_normal(3) + 1j * rng.standard_normal(3)) * [0.3, 0.15, 0.05]
        out.append((psdu, rate, taps, float(rng.uniform(-60e3, 60e3))))
    return out


def _bpsk_syms(bits24_list, rotate, first_pol):
    out = []
    for n, b in enumerate(bits24_list):
        c = m.interleave(m.conv_encode(np.asarray(b, np.uint8)), 48, 1)
        d = m.map_bits(c, 1) * (1j if rotate else 1)
        out.append(m.ofdm_symbol(d, m.PILOT_POLARITY[first_pol + n]))
    return out


def tx_ht(length, mcs=7, seed=1, nextra=4):
    """HT-mixed preamble start: legacy preamble, L-SIG (6 Mbit/s, LENGTH), two QBPSK HT-SIG symbols with a correct
    CRC-8, then `nextra` random BPSK symbols (enough for the receiver's format test; not a decodable HT frame)."""
    rng = np.random.default_rng(seed)
    hl = int(rng.integers(100, 2000))
    s1 = [(mcs >> i) & 1 for i in range(7)] + [0] + [(hl >> i) & 1 for i in range(16)]
    s2 = [1, 1, 1, 0, 0, 0, 0, 1 if seed & 1 else 0, 0, 0]
    crc = m.crc8_htsig(np.array(s1 + s2, np.uint8))
    s2 = s2 + list(crc) + [0] * 6
    sig = m.interleave(m.conv_encode(m.signal_bits(6, length)), 48, 1)
    syms = [m.ofdm_symbol(m.map_bits(sig, 1), m.PILOT_POLARITY[0])]
    syms += _bpsk_syms([s1, s2], True, 1)
    syms += _bpsk_syms([rng.integers(0, 2, 24) for _ in range(nextra)], False, 3)
    return np.concatenate([m.preamble()] + syms)


def tx_he(length, seed=1, nextra=4):
    """HE-like start: L-SIG (6 Mbit/s) repeated as the next symbol (RL-SIG), then random BPSK symbols."""
    rng = np.random.default_rng(seed)
    sb = m.signal_bits(6, length)
    syms = _bpsk_syms([sb, sb], False, 0)
    syms += _bpsk_syms([rng.integers(0, 2, 24) for _ in range(nextra)], False, 2)
    return np.concatenate([m.preamble()] + syms)


def synth(frames, seed=0, snr=25, amp=300, gap=600, pre=20000, fc_off=-17e6, clip=False):
    rng = np.random.default_rng(seed)
    parts = [np.zeros(pre)]
    for psdu, rate, taps, cfo in frames:
        sd = int(rng.integers(1, 128))
        if rate == "ht":
            x = tx_ht(len(psdu), seed=sd)
        elif rate == "he":
            x = tx_he(len(psdu), seed=sd)
        else:
            x = m.tx_frame(psdu, rate, seed=sd)
        x = np.convolve(x, taps)
        x = x * np.exp(2j * np.pi * cfo / 20e6 * np.arange(len(x)))
        parts += [x, np.zeros(gap)]
    x20 = np.concatenate(parts)
    x60 = sps.resample_poly(x20, 3, 1)
    off = fx.inc_hz(fx.inc_for(fc_off))
    x60 = x60 * np.exp(2j * np.pi * off / 60e6 * np.arange(len(x60)))
    sig = np.sqrt(np.mean(np.abs(x60[3 * pre:]) ** 2)) if len(frames) else 1.0
    x60 = x60 / sig * amp
    nv = amp ** 2 / 10 ** (snr / 10)
    x60 += np.sqrt(nv / 2) * (rng.standard_normal(len(x60)) + 1j * rng.standard_normal(len(x60)))
    x60 += 6 * (rng.standard_normal(len(x60)) + 1j * rng.standard_normal(len(x60)))
    if clip:
        x60 *= 8
    i = np.clip(np.round(x60.real), -2048, 2047).astype(np.int64)
    q = np.clip(np.round(x60.imag), -2048, 2047).astype(np.int64)
    return i, q
