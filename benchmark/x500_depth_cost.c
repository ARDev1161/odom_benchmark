/* Experimental X500 residual kernel. Disable FP contraction and fast-math.
 * Do not change operation order or summation; NumPy owns the final mean.
 */
#include <math.h>
#include <stddef.h>
#ifdef X500_PACKED_PROJECTION
#include <smmintrin.h>
#endif

void x500_residuals(size_t n, const double *x0, const double *y, const float *z0,
                    const float *depth, size_t width, size_t height,
                    double c, double s, double fx, double fy, double cx, double cy,
                    int legacy_float_products, double *error)
{
#ifdef X500_PACKED_PROJECTION
    const __m128d center = _mm_set_pd(cy, cx);
#endif
    for (size_t i = 0; i < n; ++i) {
        // NumPy 1.x keeps these two products float32; NumPy 2.x promotes to float64.
        double sz = legacy_float_products ? (double)((float)s * z0[i]) : s * z0[i];
        double cz = legacy_float_products ? (double)((float)c * z0[i]) : c * z0[i];
        double xx = c * x0[i] + sz;
        double d = -s * x0[i] + cz;
#ifdef X500_PACKED_PROJECTION
        // Independent binary64 lanes, not reciprocal multiplication or a
        // change to the rounding rule. Preserve current mode and nearbyint's
        // suppression of FE_INEXACT; NumPy still owns the original reduction.
        __m128d pixels = _mm_add_pd(_mm_div_pd(_mm_set_pd(fy * y[i], fx * xx),
                                             _mm_set1_pd(d)), center);
        __m128d rounded = _mm_round_pd(pixels, _MM_FROUND_CUR_DIRECTION | _MM_FROUND_NO_EXC);
        double u = _mm_cvtsd_f64(rounded);
        double v = _mm_cvtsd_f64(_mm_unpackhi_pd(rounded, rounded));
#else
        double u = nearbyint(fx * xx / d + cx);
        double v = nearbyint(fy * y[i] / d + cy);
#endif
        double e = .30;
        if (u >= 0 && u < (double)width && v >= 0 && v < (double)height) {
            double diff = fabs(depth[(size_t)v * width + (size_t)u] - d);
            if (diff < e) {
                e = diff;
            }
        }
        error[i] = e;
    }
}
