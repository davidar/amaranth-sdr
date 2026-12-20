/* Inner loops of the air decoders (airmac / model / dsss), compiled at import by fastdsp.py.
 *
 * Every routine reproduces the numpy/scipy code it replaces operation for operation, in the same order and the
 * same precision, so results are bit-identical (checked by test_fastdsp.py). Build flags keep it that way:
 * -O3 -ffp-contract=off -fno-fast-math, no -march (no FMA contraction, no reassociation).
 */
#define _GNU_SOURCE
#include <math.h>
#include <stdint.h>

/* scipy.signal.upfirdn(h, x, up=1, down=3)[d0:d0+n_out] for complex64 x and float32 h:
 * out[y] = sum_{k = max(0, 3y - L + 1)}^{min(3y, n_x - 1)} x[k] * h[3y - k], k ascending, complex64 accumulator
 * starting at 0 (scipy _apply_impl with h_trans_flip = reversed h). h * x with a real h: re = xr*hr - xi*0,
 * im = xr*0 + xi*hr, exactly as the complex-float product scipy's Cython does. */
static void decim3_one(const float *x, int64_t n_x, const float *h, int64_t L, int64_t y, float *o)
{
    int64_t xi = 3 * y;
    int64_t k0 = xi - L + 1;
    if (k0 < 0) k0 = 0;
    int64_t k1 = xi < n_x - 1 ? xi : n_x - 1;
    float ar = 0.0f, ai = 0.0f;
    for (int64_t k = k0; k <= k1; k++) {
        float hr = h[xi - k];
        float xr = x[2 * k], xq = x[2 * k + 1];
        float pr = xr * hr - xq * 0.0f;
        float pi = xr * 0.0f + xq * hr;
        ar = ar + pr;
        ai = ai + pi;
    }
    o[0] = ar;
    o[1] = ai;
}

#define B 8
void decim3_c64(const float *x, int64_t n_x, const float *h, int64_t L, int64_t d0, int64_t n_out, float *out)
{
    int64_t m = 0;
    while (m < n_out) {
        int64_t y = d0 + m;
        /* block of B outputs, all with the full tap range inside x: same per-output order, B accumulators */
        if (m + B <= n_out && 3 * y - L + 1 >= 0 && 3 * (y + B - 1) <= n_x - 1) {
            float ar[B], ai[B];
            for (int j = 0; j < B; j++) { ar[j] = 0.0f; ai[j] = 0.0f; }
            const float *xb = x + 2 * (3 * y - L + 1);
            for (int64_t t = 0; t < L; t++) {
                float hr = h[L - 1 - t];
                for (int j = 0; j < B; j++) {
                    float xr = xb[2 * (t + 3 * j)], xq = xb[2 * (t + 3 * j) + 1];
                    ar[j] = ar[j] + (xr * hr - xq * 0.0f);
                    ai[j] = ai[j] + (xr * 0.0f + xq * hr);
                }
            }
            for (int j = 0; j < B; j++) { out[2 * (m + j)] = ar[j]; out[2 * (m + j) + 1] = ai[j]; }
            m += B;
        } else {
            decim3_one(x, n_x, h, L, y, out + 2 * m);
            m += 1;
        }
    }
}

/* model.nco60: lo[k] = complex64(cos(th), sin(th)), th = c * ((n0 + k) % 60000000) in float64. */
void nco60_c64(int64_t n, double c, int64_t n0, float *lo)
{
    for (int64_t k = 0; k < n; k++) {
        double th = c * (double)((n0 + k) % 60000000);
        double sn, cs;
        sincos(th, &sn, &cs);
        lo[2 * k] = (float)cs;
        lo[2 * k + 1] = (float)sn;
    }
}

/* dsss.mix on raw int16 I/Q: complex64(float(I), float(Q)) * nco60, plus max(|I|, |Q|) per sample (numpy int16
 * abs, which wraps at -32768). numpy's complex64 multiply on an FMA machine computes re = fma(ar, br, -(ai*bi)),
 * im = fma(ar, bi, ai*br) (found by comparison, 20 Dec 2026); this does the same with explicit fmaf, so it needs
 * FMA hardware (has_fma()) and fastdsp.py checks it against numpy at import before using it. */
int has_fma(void) { __builtin_cpu_init(); return __builtin_cpu_supports("fma"); }

__attribute__((target("fma")))
void mix_raw_c64(const int16_t *raw, int64_t n, double c, int64_t n0, float *y, int16_t *absmax)
{
    for (int64_t k = 0; k < n; k++) {
        double th = c * (double)((n0 + k) % 60000000);
        double sn, cs;
        sincos(th, &sn, &cs);
        float br = (float)cs, bi = (float)sn;
        int16_t ri = raw[2 * k], rq = raw[2 * k + 1];
        float ar = (float)ri, ai = (float)rq;
        y[2 * k] = fmaf(ar, br, -(ai * bi));
        y[2 * k + 1] = fmaf(ar, bi, ai * br);
        if (absmax) {
            int16_t a = (int16_t)(ri < 0 ? -ri : ri), b = (int16_t)(rq < 0 ? -rq : rq);
            absmax[k] = a > b ? a : b;
        }
    }
}
