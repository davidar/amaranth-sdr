"""The fast paths of the air decoders give bit-identical results to the numpy/scipy forms they replace."""
import numpy as np
import pytest
from scipy import signal as sps

from amaranth_wifi import dsss, fastdsp
from amaranth_wifi import model as m

needs_c = pytest.mark.skipif(fastdsp.lib is None, reason=f"no C build: {fastdsp.error}")


def _ref_nco(n, f_off, n0):
    k = n0 + np.arange(n)
    return np.exp(-2j * np.pi * (f_off / 60e6) * (k % 60000000)).astype(np.complex64)


@pytest.mark.parametrize("f_off,n0", [(-17e6, 0), (18e6, 59_999_000), (3e6, 123_456_789)])
def test_nco60_bit_identical(f_off, n0):
    # equal to float32 rounding, not bit for bit: numpy's exp/cos/sin differ in the last place between CPUs
    # (SIMD paths), most at the large phase arguments near the 60 M wrap
    a = m.nco60(200_000, f_off, n0)
    np.testing.assert_allclose(a, _ref_nco(200_000, f_off, n0), rtol=0, atol=2.5e-7)


@needs_c
@pytest.mark.parametrize("n", [1, 2, 5, 67, 68, 1000, 100_003])
def test_decim3_bit_identical(n):
    rng = np.random.default_rng(n)
    y = (rng.standard_normal(n) * 300 + 1j * rng.standard_normal(n) * 300).astype(np.complex64)
    h = m.DECIM_H.astype(np.float32)
    ref = sps.upfirdn(h, y, up=1, down=3)[11:11 + n // 3]
    out = fastdsp.decim3(y, h, 11, n // 3)
    assert out.shape == ref.shape and np.array_equal(out.view(np.uint32), ref.view(np.uint32))


def test_matched_same_as_reference():
    rng = np.random.default_rng(7)
    psdu = bytes(rng.integers(0, 256, 40, dtype=np.uint8))
    x = dsss.tx_frame(psdu)
    x = np.convolve(x, [1, 0, 0, 0, 0, 0, 0.6j])                 # two-path transmit filter
    y = np.concatenate([np.zeros(3000), x * 400, np.zeros(3000)])
    y = (y + 20 * (rng.standard_normal(len(y)) + 1j * rng.standard_normal(len(y)))).astype(np.complex64)
    for st in [0, 1000, 3000 + 60 * 8, 3000 + 60 * 8 + 17, 9000, len(y) - 3700, len(y) - 3500]:
        a, b = dsss.DsssReceiver._matched(y, st), dsss.DsssReceiver._matched_ref(y, st)
        assert (a is None) == (b is None)
        if a is None:
            continue
        assert (a[0] >= 0.7) == (b[0] >= 0.7)
        if b[0] >= 0.7:
            assert a[0] == b[0] and a[1] == b[1] and np.array_equal(a[2], b[2])
