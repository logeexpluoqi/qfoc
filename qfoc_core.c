/**
 * Author: luoqi
 * Created Date: 2026-09-06 00:08:49
 * Last Modified: 2026-12-06 17:01:36
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include <stdint.h>

#include "qfoc_core.h"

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

static const fp_t QFOC_ONE_BY_SQRT3_ = 0.577350269189626f; /* 1 / sqrt(3) */
// static const fp_t QFOC_TWO_BY_SQRT3_ = 1.154700538379252f; /* 2 / sqrt(3) */
static const fp_t QFOC_SQRT3_BY_2_ = 0.866025403784439f; /* sqrt(3) / 2 */
static const fp_t QFOC_2_BY_3_ = 0.666666666666667f;     /* 2 / 3       */

// clang-format off
static const fp_t sin_table_[91] = {
    0.0,           0.017452406,   0.034899497,   0.052335956,   0.069756474,
    0.087155743,   0.104528463,   0.121869343,   0.139173101,   0.156434465,
    0.173648178,   0.190809,      0.207911,      0.224951,      0.241922,
    0.258819,      0.275637,      0.292372,      0.309017,      0.325568,
    0.342020,      0.358368,      0.374607,      0.390731,      0.406737,
    0.422618,      0.438371,      0.453990,      0.469472,      0.48481,
    0.5,           0.515038,      0.529919,      0.544639,      0.559193,
    0.573576,      0.587785,      0.601815,      0.615661,      0.62932,
    0.642788,      0.656059,      0.669131,      0.681998,      0.694658,
    0.707107,      0.71934,       0.731354,      0.743145,      0.75471,
    0.766044,      0.777146,      0.788011,      0.798636,      0.809017,
    0.819152,      0.829038,      0.838671,      0.848048,      0.857167,
    0.866025,      0.87462,       0.882948,      0.891007,      0.898794,
    0.906308,      0.913545,      0.920505,      0.927184,      0.93358,
    0.939693,      0.945519,      0.951057,      0.956305,      0.961262,
    0.965926,      0.970296,      0.97437,       0.978148,      0.981627,
    0.984808,      0.987688,      0.990268,      0.992546,      0.994522,
    0.996195,      0.997564,      0.99863,       0.999391,      0.999848,
    1.0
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
        int i;
    } conv;
    fp_t x2 = x * 0.5f;
    conv.f = x;
    conv.i = 0x5f3504f3 - (conv.i >> 1);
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

static inline void clarke_(fp_t a, fp_t b, fp_t c, fp_t *alpha, fp_t *beta)
{
    *alpha = (a - 0.5f * (b + c)) * QFOC_2_BY_3_;
    *beta = QFOC_SQRT3_BY_2_ * (b - c) * QFOC_2_BY_3_;
}

static inline void inv_clarke_(fp_t alpha, fp_t beta, fp_t *a, fp_t *b, fp_t *c)
{
    *a = alpha;
    *b = -0.5f * alpha + QFOC_SQRT3_BY_2_ * beta;
    *c = -0.5f * alpha - QFOC_SQRT3_BY_2_ * beta;
}

static inline void park_(fp_t alpha, fp_t beta, fp_t edeg, fp_t *q, fp_t *d)
{
    *q = beta * cos_(edeg) - alpha * sin_(edeg);
    *d = alpha * cos_(edeg) + beta * sin_(edeg);
}

static inline void inv_park_(fp_t q, fp_t d, fp_t edeg, fp_t *alpha, fp_t *beta)
{
    *alpha = d * cos_(edeg) - q * sin_(edeg);
    *beta = d * sin_(edeg) + q * cos_(edeg);
}

/* Requires vdc > 0; qfoc_svm() guarantees it before calling. */
static inline int svm_minmax_(fp_t inv_vdc, fp_t valpha, fp_t vbeta, fp_t *va, fp_t *vb, fp_t *vc)
{
    fp_t va_ = valpha;
    fp_t vb_ = -0.5f * valpha + QFOC_SQRT3_BY_2_ * vbeta;
    fp_t vc_ = -0.5f * valpha - QFOC_SQRT3_BY_2_ * vbeta;

    fp_t vmax = max_(va_, max_(vb_, vc_));
    fp_t vmin = min_(va_, min_(vb_, vc_));
    fp_t v0 = -0.5f * (vmax + vmin);

    *va = (va_ + v0) * inv_vdc + 0.5f;
    *vb = (vb_ + v0) * inv_vdc + 0.5f;
    *vc = (vc_ + v0) * inv_vdc + 0.5f;

    return 0;
}

void qfoc_clarke(fp_t a, fp_t b, fp_t c, fp_t *alpha, fp_t *beta)
{
    clarke_(a, b, c, alpha, beta);
}

void qfoc_iclarke(fp_t alpha, fp_t beta, fp_t *a, fp_t *b, fp_t *c)
{
    inv_clarke_(alpha, beta, a, b, c);
}

void qfoc_park(fp_t alpha, fp_t beta, fp_t edeg, fp_t *q, fp_t *d)
{
    park_(alpha, beta, edeg, q, d);
}

void qfoc_ipark(fp_t q, fp_t d, fp_t edeg, fp_t *alpha, fp_t *beta)
{
    inv_park_(q, d, edeg, alpha, beta);
}

static inline void vqd_limit_(fp_t vdc, fp_t *vq, fp_t *vd)
{
    /* Compare squared magnitudes so the normal (unsaturated) cycle skips the
       square root entirely. */
    fp_t vlim = vdc * QFOC_ONE_BY_SQRT3_;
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
    if(vdc <= 0) {
        *va_norm = 0.0f;
        *vb_norm = 0.0f;
        *vc_norm = 0.0f;
        return -1;
    }

    vqd_limit_(vdc, &vq, &vd);

    fp_t alpha = -vq * sin_edeg + vd * cos_edeg;
    fp_t beta = vq * cos_edeg + vd * sin_edeg;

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
    core->vdc = vdc;
    core->edeg = edeg;
    core->vq = 0.0f;
    core->vd = vd;

    fp_t sin_edeg, cos_edeg;
    qfoc_sincos(edeg, &sin_edeg, &cos_edeg);

    fp_t va_norm, vb_norm, vc_norm;
    int ret = qfoc_svm_sincos(vdc, vdc > 0.0f ? 1.0f / vdc : 0.0f, 0.0f, vd, sin_edeg, cos_edeg, &va_norm, &vb_norm,
                              &vc_norm);
    core->pwm_set(va_norm, vb_norm, vc_norm);
    return ret;
}
