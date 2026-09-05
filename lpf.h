/**
 * Author: luoqi
 * Created Date: 2026-04-25 15:15:48
 * Last Modified: 2026-05-16 02:32:34
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#ifndef _LPF_H_
#define _LPF_H_

#include <stddef.h>

typedef struct {
    float *wind;
    float sum;
    size_t wsz;
    size_t index;
} LpfMaf;

int lpf_maf_init(LpfMaf *maf, float *wind, size_t wsz);

float lpf_maf_calc(LpfMaf *maf, float x);

void lpf_maf_reset(LpfMaf *maf, float org);

typedef struct {
    float fs;
    float fc;
    float alpha;
    float beta;
    
    float x;
    float y;
} LpfIIR1;

int lpf_iir1_init(LpfIIR1 *iir1, float fs, float fc);

int lpf_iir1_fc_set(LpfIIR1 *iir1, float fc);

void lpf_iir1_reset(LpfIIR1 *iir1);

float lpf_iir1_calc(LpfIIR1 *iir1, float x);

#endif
