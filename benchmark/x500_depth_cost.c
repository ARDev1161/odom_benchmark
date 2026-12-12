/* Experimental X500 residual kernel. Disable FP contraction and fast-math.
 * Do not change operation order or summation; NumPy owns the final mean.
 */
#include <math.h>
#ifdef X500_VECTOR_PIXELS
#include <immintrin.h>
#endif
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
    size_t i = 0;
#ifdef X500_VECTOR_PIXELS
    const __m256d sc = _mm256_set1_pd(s), cc = _mm256_set1_pd(c), ns = _mm256_set1_pd(-s);
    const __m256d fxc = _mm256_set1_pd(fx), fyc = _mm256_set1_pd(fy);
    const __m256d cxc = _mm256_set1_pd(cx), cyc = _mm256_set1_pd(cy);
    const __m128 sf = _mm_set1_ps((float)s), cf = _mm_set1_ps((float)c);
    for (; n-i >= 4; i += 4) {
        const __m128 zz = _mm_loadu_ps(z0+i);
        const __m256d x = _mm256_loadu_pd(x0+i);
        const __m256d dz = _mm256_cvtps_pd(zz);
        // Legacy NumPy rounds both sine/cosine products in float32.
        const __m256d sz = legacy_float_products
            ? _mm256_cvtps_pd(_mm_mul_ps(sf,zz)) : _mm256_mul_pd(sc,dz);
        const __m256d cz = legacy_float_products
            ? _mm256_cvtps_pd(_mm_mul_ps(cf,zz)) : _mm256_mul_pd(cc,dz);
        const __m256d xx = _mm256_add_pd(_mm256_mul_pd(cc,x),sz);
        const __m256d d = _mm256_add_pd(_mm256_mul_pd(ns,x),cz);
        const __m256d u = _mm256_add_pd(_mm256_div_pd(_mm256_mul_pd(fxc,xx),d),cxc);
        const __m256d v = _mm256_add_pd(_mm256_div_pd(_mm256_mul_pd(fyc,_mm256_loadu_pd(y+i)),d),cyc);
        double us[4],vs[4],ds[4];
        _mm256_storeu_pd(us,_mm256_round_pd(u,_MM_FROUND_CUR_DIRECTION | _MM_FROUND_NO_EXC));
        _mm256_storeu_pd(vs,_mm256_round_pd(v,_MM_FROUND_CUR_DIRECTION | _MM_FROUND_NO_EXC));
        _mm256_storeu_pd(ds,d);
        for (size_t lane = 0; lane < 4; ++lane) {
            double e = .30;
            // Check both coordinates before converting or loading.
            if (us[lane] >= 0 && us[lane] < (double)width &&
                vs[lane] >= 0 && vs[lane] < (double)height) {
                double diff = fabs(depth[(size_t)vs[lane]*width+(size_t)us[lane]]-ds[lane]);
                if (diff < e) e = diff;
            }
            error[i+lane] = e;
        }
    }
#endif
    for (; i < n; ++i) {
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
