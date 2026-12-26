/**
 * @file hpf.c
 * @author luoqi
 * @date 2026-12-26
 * @copyright 2026
 */

#include <stddef.h>
#include "hpf.h"

static const fp_t HPF_PI_ = 3.14159265358979323846f;
static const fp_t HPF_SQRT2_ = 1.41421356237309504880f;

// Tangent for x in (0, pi/2): polynomial sin/cos on [0, pi/4] plus reciprocal symmetry
static fp_t hpf_tan_(fp_t x)
{
    int inv = 0;
    if(x > 0.7853981634f) {
        x = 1.5707963268f - x;
        inv = 1;
    }
    fp_t x2 = x * x;
    fp_t s =
            x * (1.0f + x2 * (-1.66666667e-1f + x2 * (8.33333333e-3f + x2 * (-1.98412698e-4f + x2 * 2.75573192e-6f))));
    fp_t c = 1.0f + x2 * (-0.5f + x2 * (4.16666667e-2f +
                                         x2 * (-1.38888889e-3f + x2 * (2.48015873e-5f + x2 * (-2.75573192e-7f)))));
    return inv ? c / s : s / c;
}

static void hpf1_coeff_update_(Hpf1 *hpf)
{
    fp_t k = hpf_tan_(HPF_PI_ * hpf->fc / hpf->fs);

    hpf->b0 = 1.0f / (1.0f + k);
    hpf->b1 = -hpf->b0;
    hpf->a1 = (k - 1.0f) / (1.0f + k);
}

int hpf1_init(Hpf1 *hpf, fp_t fs, fp_t fc)
{
    if((hpf == NULL) || (fs <= 0.0f) || (fc <= 0.0f) || (fc >= 0.5f * fs)) {
        return -1;
    }
    hpf->fs = fs;
    hpf->fc = fc;
    hpf1_coeff_update_(hpf);
    hpf1_reset(hpf);
    return 0;
}

int hpf1_fc_set(Hpf1 *hpf, fp_t fc)
{
    if((hpf == NULL) || (fc <= 0.0f) || (fc >= 0.5f * hpf->fs)) {
        return -1;
    }
    hpf->fc = fc;
    hpf1_coeff_update_(hpf);
    return 0;
}

void hpf1_reset(Hpf1 *hpf)
{
    if(hpf == NULL) {
        return;
    }
    hpf->x_k1 = 0.0f;
    hpf->y_k1 = 0.0f;
}

fp_t hpf1_calc(Hpf1 *hpf, fp_t x)
{
    if(hpf == NULL) {
        return 0.0f;
    }
    fp_t y = hpf->b0 * x + hpf->b1 * hpf->x_k1 - hpf->a1 * hpf->y_k1;
    hpf->x_k1 = x;
    hpf->y_k1 = y;
    return y;
}

static void hpf2_coeff_update_(Hpf2 *hpf)
{
    fp_t k = hpf_tan_(HPF_PI_ * hpf->fc / hpf->fs);
    fp_t k2 = k * k;
    fp_t inv_den = 1.0f / (1.0f + HPF_SQRT2_ * k + k2);

    hpf->b0 = inv_den;
    hpf->b1 = -2.0f * inv_den;
    hpf->b2 = inv_den;
    hpf->a1 = (2.0f * k2 - 2.0f) * inv_den;
    hpf->a2 = (1.0f - HPF_SQRT2_ * k + k2) * inv_den;
}

int hpf2_init(Hpf2 *hpf, fp_t fs, fp_t fc)
{
    if((hpf == NULL) || (fs <= 0.0f) || (fc <= 0.0f) || (fc >= 0.5f * fs)) {
        return -1;
    }
    hpf->fs = fs;
    hpf->fc = fc;
    hpf2_coeff_update_(hpf);
    hpf2_reset(hpf);
    return 0;
}

int hpf2_fc_set(Hpf2 *hpf, fp_t fc)
{
    if((hpf == NULL) || (fc <= 0.0f) || (fc >= 0.5f * hpf->fs)) {
        return -1;
    }
    hpf->fc = fc;
    hpf2_coeff_update_(hpf);
    return 0;
}

void hpf2_reset(Hpf2 *hpf)
{
    if(hpf == NULL) {
        return;
    }
    hpf->x_k1 = 0.0f;
    hpf->x_k2 = 0.0f;
    hpf->y_k1 = 0.0f;
    hpf->y_k2 = 0.0f;
}

fp_t hpf2_calc(Hpf2 *hpf, fp_t x)
{
    if(hpf == NULL) {
        return 0.0f;
    }
    fp_t y = hpf->b0 * x + hpf->b1 * hpf->x_k1 + hpf->b2 * hpf->x_k2 -
              hpf->a1 * hpf->y_k1 - hpf->a2 * hpf->y_k2;
    hpf->x_k2 = hpf->x_k1;
    hpf->x_k1 = x;
    hpf->y_k2 = hpf->y_k1;
    hpf->y_k1 = y;
    return y;
}
