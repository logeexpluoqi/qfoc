/**
 * Author: luoqi
 * Created Date: 2026-06-21 21:49:18
 * Last Modified: 2026-08-01 00:43:6
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 * Second-order biquad notch filter.
 * See README.md for the transfer function, coefficient placement and usage notes.
 */

#ifndef _TINYNOTCH_H_
#define _TINYNOTCH_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifndef fp_t
typedef float fp_t;
#endif

/** Biquad notch-filter instance */
typedef struct {
    fp_t fs;     // sampling frequency (Hz)
    fp_t fc;     // notch centre frequency (Hz), must be less than fs/2
    fp_t width;  // -3 dB rejection bandwidth (Hz)
    fp_t depth;  // notch depth [0,1]: 0 = full null, 1 = pass-through
    fp_t c2;     // numerator coefficient c2
    fp_t c3;     // numerator coefficient c3
    fp_t c4;     // denominator coefficient c4, subtracted in the difference equation
    fp_t c5;     // denominator coefficient c5, subtracted in the difference equation
    fp_t x_k1;   // previous input x[k-1]
    fp_t x_k2;   // input two samples ago x[k-2]
    fp_t y_k1;   // previous output y[k-1]
    fp_t y_k2;   // output two samples ago y[k-2]
} NotchBiquad;

/**
 * @brief  Initialize the notch filter and clear its delay line
 * @param  notch  Filter instance
 * @param  fs     Sampling frequency (Hz), must be > 0
 * @param  fc     Notch centre frequency (Hz), must satisfy 0 < fc < fs/2
 * @param  width  -3 dB rejection bandwidth (Hz), must be > 0
 * @param  depth  Notch depth in [0,1]: 0 = full null, 1 = pass-through
 * @return 0 on success, -1 on invalid argument
 */
int notch_biquad_init(NotchBiquad *notch, fp_t fs, fp_t fc, fp_t width, fp_t depth);

/**
 * @brief  Run one notch-filter step
 * @param  notch  Filter instance
 * @param  x      Current input sample
 * @return Filtered output, 0 if notch is NULL
 */
fp_t notch_biquad_calc(NotchBiquad *notch, fp_t x);

/**
 * @brief  Change the notch centre frequency and clear the delay line
 * @param  notch  Filter instance
 * @param  fc     New centre frequency (Hz), must satisfy 0 < fc < fs/2
 * @return 0 on success, -1 on invalid argument
 */
int notch_biquad_fc_set(NotchBiquad *notch, fp_t fc);

/**
 * @brief  Change bandwidth and depth together and clear the delay line
 * @param  notch  Filter instance
 * @param  width  New -3 dB bandwidth (Hz), must be > 0
 * @param  depth  New notch depth in [0,1]
 * @return 0 on success, -1 on invalid argument
 */
int notch_biquad_bw_set(NotchBiquad *notch, fp_t width, fp_t depth);

/**
 * @brief  Clear the delay line, keeping coefficients
 * @param  notch  Filter instance
 */
void notch_biquad_reset(NotchBiquad *notch);

#ifdef __cplusplus
}
#endif

#endif
