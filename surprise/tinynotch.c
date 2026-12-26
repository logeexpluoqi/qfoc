/**
 * Author: luoqi
 * Created Date: 2026-06-21 21:49:8
 * Last Modified: 2026-12-26 21:40:2
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include <math.h>
#include "tinynotch.h"

static const fp_t NOTCH_PI_ = 3.14159265358979323846f;

static void notch_biquad_coeff_update_(NotchBiquad *notch)
{
    fp_t wc = 2.0f * NOTCH_PI_ * notch->fc / notch->fs;
    fp_t r = expf(-NOTCH_PI_ * notch->width / notch->fs);
    fp_t rho = 1.0f - (1.0f - r) * sqrtf(notch->depth);
    fp_t cos_wc = cosf(wc);

    notch->c2 = -2.0f * rho * cos_wc;
    notch->c3 = rho * rho;
    notch->c4 = -2.0f * r * cos_wc;
    notch->c5 = r * r;
}

int notch_biquad_init(NotchBiquad *notch, fp_t fs, fp_t fc, fp_t width, fp_t depth)
{
    if(!notch || (fs <= 0) || (fc <= 0) || (fc >= fs * 0.5f) || (width <= 0) || (depth < 0) || (depth > 1)) {
        return -1;
    }
    notch->fs = fs;
    notch->fc = fc;
    notch->width = width;
    notch->depth = depth;

    notch_biquad_coeff_update_(notch);
    notch_biquad_reset(notch);
    return 0;
}

fp_t notch_biquad_calc(NotchBiquad *notch, fp_t x)
{
    if(!notch) {
        return 0;
    }
    fp_t y = x + notch->c2 * notch->x_k1 + notch->c3 * notch->x_k2 - notch->c4 * notch->y_k1 - notch->c5 * notch->y_k2;

    notch->x_k2 = notch->x_k1;
    notch->x_k1 = x;
    notch->y_k2 = notch->y_k1;
    notch->y_k1 = y;
    return y;
}

int notch_biquad_fc_set(NotchBiquad *notch, fp_t fc)
{
    if(!notch || (fc <= 0) || (fc >= notch->fs * 0.5f)) {
        return -1;
    }
    notch->fc = fc;
    notch_biquad_coeff_update_(notch);
    notch_biquad_reset(notch);
    return 0;
}

int notch_biquad_bw_set(NotchBiquad *notch, fp_t width, fp_t depth)
{
    if(!notch || (width <= 0) || (depth < 0) || (depth > 1)) {
        return -1;
    }
    notch->width = width;
    notch->depth = depth;
    notch_biquad_coeff_update_(notch);
    notch_biquad_reset(notch);
    return 0;
}

void notch_biquad_reset(NotchBiquad *notch)
{
    if(!notch) {
        return;
    }
    notch->x_k1 = 0;
    notch->x_k2 = 0;
    notch->y_k1 = 0;
    notch->y_k2 = 0;
}
