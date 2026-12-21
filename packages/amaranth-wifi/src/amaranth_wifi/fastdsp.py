"""C inner loops for the air decoders, built with gcc at first import and loaded with ctypes.

The C file (_fastdsp.c) reproduces the numpy/scipy operations it replaces in the same order and precision, so the
fast path is bit-identical (test_fastdsp.py checks every routine against the numpy form). The shared object goes to
$AMARANTH_WIFI_CACHE or ~/.cache/amaranth-wifi, keyed by a hash of the source and flags. If gcc is missing or the build fails,
`lib` is None and callers keep their numpy code; AMARANTH_WIFI_NO_C=1 forces that path (for A/B timing).
"""
from __future__ import annotations

import ctypes
import hashlib
import os
import subprocess
import tempfile

import numpy as np

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_fastdsp.c")
_FLAGS = ["-O3", "-ffp-contract=off", "-fno-fast-math", "-fPIC", "-shared"]
lib = None
error = None


def _build():
    src = open(_SRC, "rb").read()
    key = hashlib.sha256(src + " ".join(_FLAGS).encode()).hexdigest()[:16]
    cache = os.environ.get("AMARANTH_WIFI_CACHE") or os.path.join(os.path.expanduser("~"), ".cache", "amaranth-wifi")
    os.makedirs(cache, exist_ok=True)
    so = os.path.join(cache, f"fastdsp-{key}.so")
    if not os.path.exists(so):
        fd, tmp = tempfile.mkstemp(suffix=".so", dir=cache)
        os.close(fd)
        subprocess.run([os.environ.get("CC", "gcc"), *_FLAGS, "-o", tmp, _SRC, "-lm"], check=True,
                       capture_output=True)
        os.replace(tmp, so)                     # atomic: parallel workers may build at the same time
    L = ctypes.CDLL(so)
    i64, f32p, f64 = ctypes.c_int64, ctypes.POINTER(ctypes.c_float), ctypes.c_double
    L.decim3_c64.argtypes = [f32p, i64, f32p, i64, i64, i64, f32p]
    L.decim3_c64.restype = None
    L.nco60_c64.argtypes = [i64, f64, i64, f32p]
    L.nco60_c64.restype = None
    L.mix_raw_c64.argtypes = [ctypes.c_void_p, i64, f64, i64, f32p, ctypes.c_void_p]
    L.mix_raw_c64.restype = None
    L.has_fma.restype = ctypes.c_int
    return L


mix_ok = False          # mix_raw matches numpy's complex64 product on this machine (checked below)


def _f32p(a):
    return a.ctypes.data_as(ctypes.POINTER(ctypes.c_float))


def decim3(x, h, d0, n_out):
    """scipy.signal.upfirdn(h, x, 1, 3)[d0:d0 + n_out] for complex64 x, float32 h (bit-identical)."""
    x = np.ascontiguousarray(x, np.complex64)
    h = np.ascontiguousarray(h, np.float32)
    out = np.empty(max(n_out, 0), np.complex64)
    lib.decim3_c64(_f32p(x), len(x), _f32p(h), len(h), d0, len(out), _f32p(out))
    return out


def nco60(n, c, n0):
    """complex64(cos(c * ((n0 + k) % 60e6)), sin(...)) for k < n (the numpy form to float32 rounding)."""
    out = np.empty(n, np.complex64)
    lib.nco60_c64(n, float(c), int(n0), _f32p(out))
    return out


def mix_raw(raw, c, n0, want_abs=True):
    """(dsss.mix of raw int16 (n, 2) I/Q, max(|I|, |Q|) per sample) in one pass (bit-identical)."""
    raw = np.ascontiguousarray(raw, np.int16)
    y = np.empty(len(raw), np.complex64)
    ab = np.empty(len(raw), np.int16) if want_abs else None
    lib.mix_raw_c64(raw.ctypes.data, len(raw), float(c), int(n0), _f32p(y), ab.ctypes.data if want_abs else None)
    return y, ab


def _check_mix():
    """mix_raw must equal numpy's x.astype(complex64) * nco60 bit for bit; numpy's complex64 product depends on its
    CPU dispatch (FMA or not), so compare on a test vector instead of assuming."""
    if not lib.has_fma():
        return False
    rng = np.random.default_rng(0)
    raw = rng.integers(-2048, 2048, (20000, 2)).astype(np.int16)
    raw[:4] = [[-32768, 32767], [0, -1], [2047, -2048], [-32768, -32768]]
    c, n0 = -2 * np.pi * (18e6 / 60e6), 59_990_000
    k = n0 + np.arange(len(raw))
    th = c * (k % 60000000)
    lo = np.empty(len(raw), np.complex64)
    lo.real, lo.imag = np.cos(th), np.sin(th)
    ref = (raw[:, 0].astype(np.float32) + 1j * raw[:, 1].astype(np.float32)).astype(np.complex64) * lo
    y, ab = mix_raw(raw, c, n0)
    return (np.array_equal(y.view(np.uint32), ref.view(np.uint32))
            and np.array_equal(ab, np.maximum(np.abs(raw[:, 0]), np.abs(raw[:, 1]))))


if os.environ.get("AMARANTH_WIFI_NO_C") != "1":
    try:
        lib = _build()
        mix_ok = _check_mix()
    except Exception as e:                      # noqa: BLE001  numpy fallback
        error = e
        lib = None
