/**
 * Author: luoqi
 * Created Date: 2026-04-25 15:15:39
 * Last Modified: 2026-05-16 02:32:34
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include "lpf.h"

int lpf_maf_init(LpfMaf *maf, float *wind, size_t wsz)
{
    if((wind == NULL) || (wsz == 0)) {
        return -1;
    }
    maf->wind = wind;
    maf->wsz = wsz;
    maf->sum = 0.0f;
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
    maf->sum = 0.0f;
    maf->index = 0;
    for(size_t i = 0; i < maf->wsz; i++) {
        maf->wind[i] = org;
    }
}

static const float PI = 3.1415926358979323846f;

int lpf_iir1_init(LpfIIR1 *iir1, float fs, float fc)
{
    if(iir1 == NULL) {
        return -1;
    }
    iir1->fs = fs;
    iir1->fc = fc;
    iir1->x = 0.0f;
    iir1->y = 0.0f;

    iir1->alpha = PI * fc / (PI * fc + fs);
    iir1->beta = 1.0f - 2 * iir1->alpha;

    return 0;
}

int lpf_iir1_fc_set(LpfIIR1 *iir1, float fc)
{
    if(!iir1) {
        return -1;
    }

    if(fc <= 0.0f) {
        return -1;
    }

    if(fc >= iir1->fs) {
        return -1;
    }

    iir1->fc = fc;
    iir1->alpha = PI * fc / (PI * fc + iir1->fs);
    iir1->beta = 1.0f - 2 * iir1->alpha;
    return 0;
}

void lpf_iir1_reset(LpfIIR1 *iir1)
{
    if(iir1 == NULL) {
        return;
    }
    iir1->x = 0.0f;
    iir1->y = 0.0f;
}

float lpf_iir1_calc(LpfIIR1 *iir1, float x)
{
    if(iir1 == NULL) {
        return 0.0f;
    }
    
    iir1->y = iir1->alpha * (x + iir1->x) + iir1->beta * iir1->y;
    iir1->x = x;
    return iir1->y;
}
