/**
 * Author: luoqi
 * Created Date: 2026-04-25 15:15:39
 * Last Modified: 2026-05-16 02:32:34
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include "tinylpf.h"

static const float PI = 3.14159265358979323846f;
static const float SQRT2 = 1.41421356237309504880f;

// Tangent for x in (0, pi/2): polynomial sin/cos on [0, pi/4] plus reciprocal symmetry
static float lpf_tan_(float x)
{
    int inv = 0;
    if(x > 0.7853981634f) {
        x = 1.5707963268f - x;
        inv = 1;
    }
    float x2 = x * x;
    float s =
            x * (1.0f + x2 * (-1.66666667e-1f + x2 * (8.33333333e-3f + x2 * (-1.98412698e-4f + x2 * 2.75573192e-6f))));
    float c = 1.0f + x2 * (-0.5f + x2 * (4.16666667e-2f +
                                         x2 * (-1.38888889e-3f + x2 * (2.48015873e-5f + x2 * (-2.75573192e-7f)))));
    return inv ? c / s : s / c;
}

int lpf_maf_init(LpfMaf *maf, float *wind, size_t wsz)
{
    if((maf == NULL) || (wind == NULL) || (wsz == 0)) {
        return -1;
    }
    maf->wind = wind;
    maf->wsz = wsz;
    maf->sum = 0.0f;
    maf->index = 0;
    for(size_t i = 0; i < wsz; i++) {
        wind[i] = 0.0f;
    }
    return 0;
}

float lpf_maf_calc(LpfMaf *maf, float x)
{
    if(maf == NULL) {
        return 0.0f;
    }
    maf->sum -= maf->wind[maf->index];
    maf->wind[maf->index] = x;
    maf->sum += x;
    maf->index = (maf->index + 1) % maf->wsz;
    return maf->sum / maf->wsz;
}

void lpf_maf_reset(LpfMaf *maf, float org)
{
    if(maf == NULL) {
        return;
    }
    maf->sum = org * (float)maf->wsz;
    maf->index = 0;
    for(size_t i = 0; i < maf->wsz; i++) {
        maf->wind[i] = org;
    }
}

int lpf_butter1_init(LpfButter1 *butter1, float fs, float fc)
{
    if((butter1 == NULL) || (fs <= 0.0f) || (fc <= 0.0f) || (fc >= 0.5f * fs)) {
        return -1;
    }
    butter1->fs = fs;
    butter1->fc = fc;

    float k = lpf_tan_(PI * fc / fs);
    butter1->alpha = k / (1.0f + k);
    butter1->beta = 1.0f - 2.0f * butter1->alpha;

    lpf_butter1_reset(butter1);
    return 0;
}

int lpf_butter1_fc_set(LpfButter1 *butter1, float fc)
{
    if((butter1 == NULL) || (fc <= 0.0f) || (fc >= 0.5f * butter1->fs)) {
        return -1;
    }
    butter1->fc = fc;

    float k = lpf_tan_(PI * fc / butter1->fs);
    butter1->alpha = k / (1.0f + k);
    butter1->beta = 1.0f - 2.0f * butter1->alpha;
    return 0;
}

void lpf_butter1_reset(LpfButter1 *butter1)
{
    if(butter1 == NULL) {
        return;
    }
    butter1->x_k1 = 0.0f;
    butter1->y_k1 = 0.0f;
}

float lpf_butter1_calc(LpfButter1 *butter1, float x)
{
    if(butter1 == NULL) {
        return 0.0f;
    }
    float y = butter1->alpha * (x + butter1->x_k1) + butter1->beta * butter1->y_k1;
    butter1->x_k1 = x;
    butter1->y_k1 = y;
    return y;
}

static void lpf_butter2_coeff_update_(LpfButter2 *butter2)
{
    float k = lpf_tan_(PI * butter2->fc / butter2->fs);
    float k2 = k * k;
    float inv_den = 1.0f / (1.0f + SQRT2 * k + k2);

    butter2->b0 = k2 * inv_den;
    butter2->b1 = 2.0f * butter2->b0;
    butter2->b2 = butter2->b0;
    butter2->a1 = (2.0f * k2 - 2.0f) * inv_den;
    butter2->a2 = (1.0f - SQRT2 * k + k2) * inv_den;
}

int lpf_butter2_init(LpfButter2 *butter2, float fs, float fc)
{
    if((butter2 == NULL) || (fs <= 0.0f) || (fc <= 0.0f) || (fc >= 0.5f * fs)) {
        return -1;
    }
    butter2->fs = fs;
    butter2->fc = fc;
    lpf_butter2_coeff_update_(butter2);
    lpf_butter2_reset(butter2);
    return 0;
}

int lpf_butter2_fc_set(LpfButter2 *butter2, float fc)
{
    if((butter2 == NULL) || (fc <= 0.0f) || (fc >= 0.5f * butter2->fs)) {
        return -1;
    }
    butter2->fc = fc;
    lpf_butter2_coeff_update_(butter2);
    return 0;
}

void lpf_butter2_reset(LpfButter2 *butter2)
{
    if(butter2 == NULL) {
        return;
    }
    butter2->x_k1 = 0.0f;
    butter2->x_k2 = 0.0f;
    butter2->y_k1 = 0.0f;
    butter2->y_k2 = 0.0f;
}

float lpf_butter2_calc(LpfButter2 *butter2, float x)
{
    if(butter2 == NULL) {
        return 0.0f;
    }
    float y = butter2->b0 * x + butter2->b1 * butter2->x_k1 + butter2->b2 * butter2->x_k2 -
              butter2->a1 * butter2->y_k1 - butter2->a2 * butter2->y_k2;
    butter2->x_k2 = butter2->x_k1;
    butter2->x_k1 = x;
    butter2->y_k2 = butter2->y_k1;
    butter2->y_k1 = y;
    return y;
}
