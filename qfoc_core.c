/**
 * Author: luoqi
 * Created Date: 2026-09-06 00:08:49
 * Last Modified: 2026-12-26 20:39:0
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include <stdint.h>

#include "qfoc_core.h"

_Static_assert(sizeof(fp_t) == 4 && sizeof(int32_t) == 4,
               "qfoc_core requires 32-bit float and 32-bit int");

/**
 * @brief Fast fmod (remainder of x / y) without pulling in libm.
 *
 * Computes x - trunc(x / y) * y. Truncation toward zero matches the C fmod
 * semantics, i.e. the result keeps the sign of the dividend x.
 *
 * Optimizations compared with the plain `(int)(x / y)` version:
 *   - The quotient is cast to int32_t explicitly and the cast is range-guarded,
 *     because a float -> integer overflow is undefined behaviour in C.
 *   - A fast path covers the common case where the quotient fits in int32_t
 *     (y == 0 is also handled here without producing inf/NaN).
 *   - For huge quotients (|q| >= 2^31, hence |q| >= 2^24) the quotient is
 *     already integral in float, so truncation is the identity and a plain
 *     subtraction is used.
 *
 * @param x  Dividend.
 * @param y  Divisor.
 * @return Remainder of x / y with the sign of x; x if y == 0.
 */
static inline fp_t fmodf_(fp_t x, fp_t y)
{
    if(y == 0.0f) {
        return x; /* Undefined in C; return x to avoid NaN/inf propagation */
    }

    fp_t q = x / y;

    /* Fast path: quotient representable as int32_t -> a single truncating cast.
       Bounds are exclusive to stay clear of the +/-2^31 edge cases. */
    if(q > -2147483648.0f && q < 2147483648.0f) {
        return x - (fp_t)(int32_t)q * y;
    }

    /* |q| >= 2^31 implies |q| >= 2^24, so q is already an integer in float:
       truncation is a no-op, just subtract the multiple. */
    return x - q * y;
}

static inline fp_t deg_norm_(fp_t deg)
{
    deg = fmodf_(deg, 360.0f);
    if(deg < 0.0f) {
        deg += 360.0f;
        /* A tiny negative input rounds up to exactly 360.0f when the period is
           added back; fold it to 0 so the result stays in [0, 360). */
        if(deg >= 360.0f) {
            deg = 0.0f;
        }
    }
    return deg;
}

static inline fp_t rad_norm_(fp_t rad)
{
    const fp_t two_pi_ = 2.0f * 3.14159265358979323846f;
    rad = fmodf_(rad, two_pi_);
    if(rad < 0.0f) {
        rad += two_pi_;
        if(rad >= two_pi_) {
            rad = 0.0f;
        }
    }
    return rad;
}

// clang-format off
static const fp_t sin_table_[91] = {
    0.0f,           0.017452406f,   0.034899497f,   0.052335956f,   0.069756474f,
    0.087155743f,   0.104528463f,   0.121869343f,   0.139173101f,   0.156434465f,
    0.173648178f,   0.190809f,      0.207911f,      0.224951f,      0.241922f,
    0.258819f,      0.275637f,      0.292372f,      0.309017f,      0.325568f,
    0.342020f,      0.358368f,      0.374607f,      0.390731f,      0.406737f,
    0.422618f,      0.438371f,      0.453990f,      0.469472f,      0.48481f,
    0.5f,           0.515038f,      0.529919f,      0.544639f,      0.559193f,
    0.573576f,      0.587785f,      0.601815f,      0.615661f,      0.62932f,
    0.642788f,      0.656059f,      0.669131f,      0.681998f,      0.694658f,
    0.707107f,      0.71934f,       0.731354f,      0.743145f,      0.75471f,
    0.766044f,      0.777146f,      0.788011f,      0.798636f,      0.809017f,
    0.819152f,      0.829038f,      0.838671f,      0.848048f,      0.857167f,
    0.866025f,      0.87462f,       0.882948f,      0.891007f,      0.898794f,
    0.906308f,      0.913545f,      0.920505f,      0.927184f,      0.93358f,
    0.939693f,      0.945519f,      0.951057f,      0.956305f,      0.961262f,
    0.965926f,      0.970296f,      0.97437f,       0.978148f,      0.981627f,
    0.984808f,      0.987688f,      0.990268f,      0.992546f,      0.994522f,
    0.996195f,      0.997564f,      0.99863f,       0.999391f,      0.999848f,
    1.0f
};
// clang-format on

/* deg must be in [0, 360). */
static fp_t sin_norm_(fp_t deg)
{
    fp_t sign = 1.0f;
    /* Fold into [0, 180] with sin(x) = -sin(x - 180) */
    if(deg > 180.0f) {
        deg -= 180.0f;
        sign = -1.0f;
    }
    /* Fold into [0, 90] with sin(x) = sin(180 - x) */
    if(deg > 90.0f) {
        deg = 180.0f - deg;
    }

    /* Lookup-table interpolation, 1 deg resolution */
    int index = (int)deg;
    if(index >= 90) { /* deg == 90 exactly, table index would be 91 */
        return sign * sin_table_[90];
    }
    fp_t fraction = deg - (fp_t)index;
    fp_t sin_val = sin_table_[index] * (1.0f - fraction) + sin_table_[index + 1] * fraction;
    return sign * sin_val;
}

static fp_t sin_(fp_t deg)
{
    return sin_norm_(deg_norm_(deg));
}

static inline fp_t cos_(fp_t deg)
{
    return sin_(deg + 90);
}

void qfoc_sincos(fp_t edeg, fp_t *sin_edeg, fp_t *cos_edeg)
{
    if(!sin_edeg || !cos_edeg) {
        return;
    }
    fp_t deg = deg_norm_(edeg);
    fp_t deg_cos = deg + 90.0f;
    if(deg_cos >= 360.0f) {
        deg_cos -= 360.0f;
    }
    *sin_edeg = sin_norm_(deg);
    *cos_edeg = sin_norm_(deg_cos);
}

static inline fp_t sqrt_(fp_t x)
{
    /* Fast inverse-square-root trick; guard degenerate inputs */
    if(x <= 0) {
        return 0;
    }
    union {
        fp_t f;
        uint32_t u;
    } conv;
    fp_t x2 = x * 0.5f;
    conv.f = x;
    conv.u = 0x5f3504f3u - (conv.u >> 1);
    x = conv.f;
    x = x * (1.5f - (x2 * x * x)); // 1st Newton iteration
    x = x * (1.5f - (x2 * x * x)); // 2nd Newton iteration
    return 1 / x;
}

static inline fp_t max_(fp_t a, fp_t b)
{
    return (a > b) ? a : b;
}

static inline fp_t min_(fp_t a, fp_t b)
{
    return (a < b) ? a : b;
}

/* Requires vdc > 0; qfoc_svm() guarantees it before calling. */
static inline int svm_minmax_(fp_t inv_vdc, fp_t valpha, fp_t vbeta, fp_t *va, fp_t *vb, fp_t *vc)
{
    fp_t va_, vb_, vc_;
    qfoc_iclarke(valpha, vbeta, &va_, &vb_, &vc_);

    fp_t vmax = max_(va_, max_(vb_, vc_));
    fp_t vmin = min_(va_, min_(vb_, vc_));
    fp_t v0 = -0.5f * (vmax + vmin);

    *va = (va_ + v0) * inv_vdc + 0.5f;
    *vb = (vb_ + v0) * inv_vdc + 0.5f;
    *vc = (vc_ + v0) * inv_vdc + 0.5f;

    return 0;
}

static inline void vqd_limit_(fp_t vdc, fp_t *vq, fp_t *vd)
{
    /* Compare squared magnitudes so the normal (unsaturated) cycle skips the
       square root entirely. */
    fp_t vlim = vdc * QFOC_ONE_BY_SQRT3;
    fp_t v2 = *vq * *vq + *vd * *vd;
    if(v2 > vlim * vlim) {
        fp_t scale = vlim / sqrt_(v2);
        *vq *= scale;
        *vd *= scale;
    }
}

int qfoc_svm_sincos(fp_t vdc,
                    fp_t inv_vdc,
                    fp_t vq,
                    fp_t vd,
                    fp_t sin_edeg,
                    fp_t cos_edeg,
                    fp_t *va_norm,
                    fp_t *vb_norm,
                    fp_t *vc_norm)
{
    if(!va_norm || !vb_norm || !vc_norm) {
        return -1;
    }
    if(vdc <= 0.0f || inv_vdc <= 0.0f) {
        *va_norm = 0.0f;
        *vb_norm = 0.0f;
        *vc_norm = 0.0f;
        return -1;
    }

    vqd_limit_(vdc, &vq, &vd);

    fp_t alpha, beta;
    qfoc_ipark(vq, vd, sin_edeg, cos_edeg, &alpha, &beta);

    return svm_minmax_(inv_vdc, alpha, beta, va_norm, vb_norm, vc_norm);
}

int qfoc_svm(fp_t vdc, fp_t vq, fp_t vd, fp_t edeg, fp_t *va_norm, fp_t *vb_norm, fp_t *vc_norm)
{
    if(!va_norm || !vb_norm || !vc_norm) {
        return -1;
    }
    if(vdc <= 0) {
        *va_norm = 0.0f;
        *vb_norm = 0.0f;
        *vc_norm = 0.0f;
        return -1;
    }

    fp_t sin_edeg, cos_edeg;
    qfoc_sincos(edeg, &sin_edeg, &cos_edeg);

    return qfoc_svm_sincos(vdc, 1.0f / vdc, vq, vd, sin_edeg, cos_edeg, va_norm, vb_norm, vc_norm);
}

fp_t qfoc_sin(fp_t deg)
{
    return sin_(deg);
}

fp_t qfoc_cos(fp_t deg)
{
    return cos_(deg);
}

fp_t qfoc_deg_norm(fp_t deg)
{
    return deg_norm_(deg);
}

fp_t qfoc_rad_norm(fp_t rad)
{
    return rad_norm_(rad);
}

fp_t qfoc_abs(fp_t x)
{
    return (x >= 0) ? x : -x;
}

fp_t qfoc_fmod(fp_t x, fp_t y)
{
    return fmodf_(x, y);
}

fp_t qfoc_clamp(fp_t x, fp_t min, fp_t max)
{
    return (x > max) ? max : ((x < min) ? min : x);
}

fp_t qfoc_deg2rad(fp_t deg)
{
    return deg * 0.017453292519943295f;
}

fp_t qfoc_rad2deg(fp_t rad)
{
    return rad * 57.29577951308232088f;
}

int qfoc_core_init(QFocCore *core, QFocPwmSetFn pwm_set)
{
    if(!core || !pwm_set) {
        return -1;
    }
    core->vdc = 0.0f;
    core->edeg = 0.0f;
    core->vq = 0.0f;
    core->vd = 0.0f;
    core->pwm_set = pwm_set;
    return 0;
}

int qfoc_core_update(QFocCore *core, fp_t vdc, fp_t edeg)
{
    if(!core || !core->pwm_set) {
        return -1;
    }
    core->vdc = vdc;
    core->edeg = edeg;

    fp_t sin_edeg, cos_edeg;
    qfoc_sincos(edeg, &sin_edeg, &cos_edeg);

    fp_t va_norm, vb_norm, vc_norm;
    int ret = qfoc_svm_sincos(vdc, vdc > 0.0f ? 1.0f / vdc : 0.0f, core->vq, core->vd, sin_edeg, cos_edeg, &va_norm,
                              &vb_norm, &vc_norm);
    core->pwm_set(va_norm, vb_norm, vc_norm);
    return ret;
}

int qfoc_core_vqd_set(QFocCore *core, fp_t vq, fp_t vd)
{
    if(!core) {
        return -1;
    }
    core->vq = vq;
    core->vd = vd;
    return 0;
}

int qfoc_core_axis_align(QFocCore *core, fp_t vdc, fp_t edeg, fp_t vd)
{
    if(!core || !core->pwm_set) {
        return -1;
    }
    core->vq = 0.0f;
    core->vd = vd;
    return qfoc_core_update(core, vdc, edeg);
}
