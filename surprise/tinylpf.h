/**
 * Author: luoqi
 * Created Date: 2026-04-25 15:15:48
 * Last Modified: 2026-05-16 02:32:34
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#ifndef _TINYLPF_H_
#define _TINYLPF_H_

#include <stddef.h>

/** Moving average filter */
typedef struct {
    float *wind;   // sliding window buffer provided by the caller
    float sum;     // sum of all samples in the window
    size_t wsz;    // window length (number of samples)
    size_t index;  // index of the next sample to overwrite
} LpfMaf;

/**
 * @brief  Initialize the moving average filter
 * @param  maf   Filter instance
 * @param  wind  Caller-provided window buffer, cleared during init
 * @param  wsz   Window length, must be greater than 0
 * @return 0 on success, -1 on invalid argument
 */
int lpf_maf_init(LpfMaf *maf, float *wind, size_t wsz);

/**
 * @brief  Run one moving average filter step
 * @param  maf  Filter instance
 * @param  x    Current input sample
 * @return Filtered output, 0 if maf is NULL
 */
float lpf_maf_calc(LpfMaf *maf, float x);

/**
 * @brief  Reset the moving average filter
 * @param  maf  Filter instance
 * @param  org  Initial value filled into the whole window
 */
void lpf_maf_reset(LpfMaf *maf, float org);

/** First-order Butterworth low-pass filter (bilinear transform with cutoff prewarping) */
typedef struct {
    float fs;     // sampling frequency (Hz)
    float fc;     // cutoff frequency (Hz), the -3 dB point, must be less than fs/2
    float alpha;  // feedforward coefficient b0 = b1 = K/(1+K), K = tan(pi*fc/fs)
    float beta;   // feedback coefficient -(a1) = 1 - 2*alpha
    float x_k1;   // previous input x[k-1]
    float y_k1;   // previous output y[k-1]
} LpfButter1;

/**
 * @brief  Initialize the first-order Butterworth low-pass filter
 * @param  butter1  Filter instance
 * @param  fs       Sampling frequency (Hz), must be greater than 0
 * @param  fc       Cutoff frequency (Hz), must satisfy 0 < fc < fs/2; the
 *                  -3 dB point maps exactly to fc after prewarping
 * @return 0 on success, -1 on invalid argument
 */
int lpf_butter1_init(LpfButter1 *butter1, float fs, float fc);

/**
 * @brief  Change the cutoff frequency and recompute coefficients
 * @param  butter1  Filter instance
 * @param  fc       New cutoff frequency (Hz), must satisfy 0 < fc < fs/2
 * @return 0 on success, -1 on invalid argument
 */
int lpf_butter1_fc_set(LpfButter1 *butter1, float fc);

/**
 * @brief  Reset the delay-line state to zero
 * @param  butter1  Filter instance
 */
void lpf_butter1_reset(LpfButter1 *butter1);

/**
 * @brief  Run one first-order Butterworth low-pass filter step
 * @param  butter1  Filter instance
 * @param  x        Current input sample
 * @return Filtered output, 0 if butter1 is NULL
 */
float lpf_butter1_calc(LpfButter1 *butter1, float x);

/** Second-order Butterworth low-pass filter (bilinear transform with cutoff prewarping) */
typedef struct {
    float fs;     // sampling frequency (Hz)
    float fc;     // cutoff frequency (Hz), the -3 dB point, must be less than fs/2
    float b0;     // feedforward coefficient b0
    float b1;     // feedforward coefficient b1 = 2*b0
    float b2;     // feedforward coefficient b2 = b0
    float a1;     // feedback coefficient a1, subtracted in the difference equation
    float a2;     // feedback coefficient a2, subtracted in the difference equation
    float x_k1;   // previous input x[k-1]
    float x_k2;   // input two samples ago x[k-2]
    float y_k1;   // previous output y[k-1]
    float y_k2;   // output two samples ago y[k-2]
} LpfButter2;

/**
 * @brief  Initialize the second-order Butterworth low-pass filter
 * @param  butter2  Filter instance
 * @param  fs       Sampling frequency (Hz), must be greater than 0
 * @param  fc       Cutoff frequency (Hz), must satisfy 0 < fc < fs/2; the
 *                  -3 dB point maps exactly to fc after prewarping
 * @return 0 on success, -1 on invalid argument
 */
int lpf_butter2_init(LpfButter2 *butter2, float fs, float fc);

/**
 * @brief  Change the cutoff frequency and recompute coefficients
 * @param  butter2  Filter instance
 * @param  fc       New cutoff frequency (Hz), must satisfy 0 < fc < fs/2
 * @return 0 on success, -1 on invalid argument
 */
int lpf_butter2_fc_set(LpfButter2 *butter2, float fc);

/**
 * @brief  Reset the delay-line state to zero
 * @param  butter2  Filter instance
 */
void lpf_butter2_reset(LpfButter2 *butter2);

/**
 * @brief  Run one second-order Butterworth low-pass filter step
 * @param  butter2  Filter instance
 * @param  x        Current input sample
 * @return Filtered output, 0 if butter2 is NULL
 */
float lpf_butter2_calc(LpfButter2 *butter2, float x);

#endif
