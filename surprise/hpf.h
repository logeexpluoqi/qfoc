/**
 * @file hpf.h
 * @author luoqi
 * @date 2026-12-26
 * @copyright 2026
 *
 * @brief First-order and second-order Butterworth high-pass filters
 *        (bilinear transform with cutoff prewarping).
 */

#ifndef _HPF_H_
#define _HPF_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifndef fp_t
typedef float fp_t;
#endif

/** First-order Butterworth high-pass filter instance */
typedef struct {
    fp_t fs;    // sampling frequency (Hz)
    fp_t fc;    // cutoff frequency (Hz), the -3 dB point, must be less than fs/2
    fp_t b0;    // feedforward coefficient b0 = 1/(1+K), K = tan(pi*fc/fs)
    fp_t b1;    // feedforward coefficient b1 = -b0
    fp_t a1;    // feedback coefficient a1 = (K-1)/(1+K), subtracted in the difference equation
    fp_t x_k1;  // previous input x[k-1]
    fp_t y_k1;  // previous output y[k-1]
} Hpf1;

/**
 * @brief  Initialize the first-order Butterworth high-pass filter
 * @param  hpf  Filter instance
 * @param  fs   Sampling frequency (Hz), must be greater than 0
 * @param  fc   Cutoff frequency (Hz), must satisfy 0 < fc < fs/2; the
 *              -3 dB point maps exactly to fc after prewarping
 * @return 0 on success, -1 on invalid argument
 */
int hpf1_init(Hpf1 *hpf, fp_t fs, fp_t fc);

/**
 * @brief  Run one first-order Butterworth high-pass filter step
 * @param  hpf  Filter instance
 * @param  x    Current input sample
 * @return Filtered output, 0 if hpf is NULL
 */
fp_t hpf1_calc(Hpf1 *hpf, fp_t x);

/**
 * @brief  Change the cutoff frequency and recompute coefficients
 * @param  hpf  Filter instance
 * @param  fc   New cutoff frequency (Hz), must satisfy 0 < fc < fs/2
 * @return 0 on success, -1 on invalid argument
 */
int hpf1_fc_set(Hpf1 *hpf, fp_t fc);

/**
 * @brief  Reset the delay-line state to zero
 * @param  hpf  Filter instance
 */
void hpf1_reset(Hpf1 *hpf);

/** Second-order Butterworth high-pass filter instance */
typedef struct {
    fp_t fs;     // sampling frequency (Hz)
    fp_t fc;     // cutoff frequency (Hz), the -3 dB point, must be less than fs/2
    fp_t b0;     // feedforward coefficient b0 = 1/D
    fp_t b1;     // feedforward coefficient b1 = -2*b0
    fp_t b2;     // feedforward coefficient b2 = b0
    fp_t a1;     // feedback coefficient a1, subtracted in the difference equation
    fp_t a2;     // feedback coefficient a2, subtracted in the difference equation
    fp_t x_k1;   // previous input x[k-1]
    fp_t x_k2;   // input two samples ago x[k-2]
    fp_t y_k1;   // previous output y[k-1]
    fp_t y_k2;   // output two samples ago y[k-2]
} Hpf2;

/**
 * @brief  Initialize the second-order Butterworth high-pass filter
 * @param  hpf  Filter instance
 * @param  fs   Sampling frequency (Hz), must be greater than 0
 * @param  fc   Cutoff frequency (Hz), must satisfy 0 < fc < fs/2; the
 *              -3 dB point maps exactly to fc after prewarping
 * @return 0 on success, -1 on invalid argument
 */
int hpf2_init(Hpf2 *hpf, fp_t fs, fp_t fc);

/**
 * @brief  Run one second-order Butterworth high-pass filter step
 * @param  hpf  Filter instance
 * @param  x    Current input sample
 * @return Filtered output, 0 if hpf is NULL
 */
fp_t hpf2_calc(Hpf2 *hpf, fp_t x);

/**
 * @brief  Change the cutoff frequency and recompute coefficients
 * @param  hpf  Filter instance
 * @param  fc   New cutoff frequency (Hz), must satisfy 0 < fc < fs/2
 * @return 0 on success, -1 on invalid argument
 */
int hpf2_fc_set(Hpf2 *hpf, fp_t fc);

/**
 * @brief  Reset the delay-line state to zero
 * @param  hpf  Filter instance
 */
void hpf2_reset(Hpf2 *hpf);

#ifdef __cplusplus
}
#endif

#endif
