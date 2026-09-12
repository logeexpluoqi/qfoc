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

typedef float fp_t;

typedef struct {
    fp_t *wind;
    fp_t sum;
    size_t wsz;
    size_t index;
} LpfMaf;

int lpf_maf_init(LpfMaf *maf, fp_t *wind, size_t wsz);

fp_t lpf_maf_calc(LpfMaf *maf, fp_t x);

void lpf_maf_reset(LpfMaf *maf, fp_t org);

typedef struct {
    fp_t fs;
    fp_t fc;
    fp_t alpha;
    fp_t beta;
    
    fp_t x;
    fp_t y;
} LpfIIR1;

int lpf_iir1_init(LpfIIR1 *iir1, fp_t fs, fp_t fc);

int lpf_iir1_fc_set(LpfIIR1 *iir1, fp_t fc);

void lpf_iir1_reset(LpfIIR1 *iir1);

fp_t lpf_iir1_calc(LpfIIR1 *iir1, fp_t x);

#endif
