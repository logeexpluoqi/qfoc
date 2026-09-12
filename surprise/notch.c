/**
 * Author: luoqi
 * Created Date: 2026-06-21 21:49:8
 * Last Modified: 2026-06-21 23:27:19
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include <math.h>
#include "notch.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/**
 * See notch_biquad_init() in notch.h for full documentation.
 */
int notch_biquad_init(NotchBiquad *notch, fp_t fs, fp_t fc, fp_t width, fp_t depth)
{
    if(!notch || (fs <= 0) || (fc <= 0) || (width <= 0) || (depth < 0) || (depth > 1)) {
        return -1;
    }
    notch->fs = fs;
    notch->fc = fc;
    notch->width = width;
    notch->depth = depth;

    fp_t wc = 2 * M_PI * fc / fs;
    fp_t r = expf(-M_PI * width / fs);
    fp_t b = depth;
    if(b < 0) {
        b = 0;
    }
    if(b > 1) { 
        b = 1;
    }
    fp_t rho = 1 - (1 - r) * sqrtf(b);
    fp_t cos_wc = cosf(wc);

    notch->c2 = -2 * rho * cos_wc;
    notch->c3 = rho * rho;
    notch->c4 = -2 * r * cos_wc;
    notch->c5 = r * r;

    notch->x_k1 = 0;
    notch->x_k2 = 0;
    notch->y_k1 = 0;
    notch->y_k2 = 0;
    return 0;
}

/**
 * See notch_biquad_calc() in notch.h for full documentation.
 */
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

/**
 * See notch_biquad_fc_set() in notch.h for full documentation.
 */
int notch_biquad_fc_set(NotchBiquad *notch, fp_t fc)
{
    if(!notch || (fc <= 0)) {
        return -1;
    }
    notch->fc = fc;
    fp_t wc = 2 * M_PI * fc / notch->fs;
    fp_t r = expf(-M_PI * notch->width / notch->fs);
    fp_t b = notch->depth;
    if(b < 0) {
        b = 0;
    }
    if(b > 1) { 
        b = 1;
    }
    fp_t rho = 1 - (1 - r) * sqrtf(b);
    fp_t cos_wc = cosf(wc);

    notch->c2 = -2 * rho * cos_wc;
    notch->c3 = rho * rho;
    notch->c4 = -2 * r * cos_wc;
    notch->c5 = r * r;

    notch->x_k1 = 0;
    notch->x_k2 = 0;
    notch->y_k1 = 0;
    notch->y_k2 = 0;

    return 0;
}

/**
 * See notch_biquad_bw_set() in notch.h for full documentation.
 */
int notch_biquad_bw_set(NotchBiquad *notch, fp_t width, fp_t depth)
{
    if(!notch || (width <= 0) || (depth < 0) || (depth > 1)) {
        return -1;
    }
    notch->width = width;
    notch->depth = depth;
    fp_t wc = 2 * M_PI * notch->fc / notch->fs;
    fp_t r = expf(-M_PI * width / notch->fs);
    fp_t b = depth;
    if(b < 0) {
        b = 0;
    }
    if(b > 1) { 
        b = 1;
    }
    fp_t rho = 1 - (1 - r) * sqrtf(b);
    fp_t cos_wc = cosf(wc);

    notch->c2 = -2 * rho * cos_wc;
    notch->c3 = rho * rho;
    notch->c4 = -2 * r * cos_wc;
    notch->c5 = r * r;

    notch->x_k1 = 0;
    notch->x_k2 = 0;
    notch->y_k1 = 0;
    notch->y_k2 = 0;
    return 0;
}

/**
 * See notch_biquad_reset() in notch.h for full documentation.
 */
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
