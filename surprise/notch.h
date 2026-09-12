/**
 * Author: luoqi
 * Created Date: 2026-06-21 21:49:18
 * Last Modified: 2026-08-01 00:43:6
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 * Second-order biquad notch filter (IIR), discretised from a continuous
 * prototype via the bilinear transform.
 *
 * --- Transfer function ---
 * @f[
 * H(z) = \frac{1 + c_2 z^{-1} + c_3 z^{-2}}
 *              {1 + c_4 z^{-1} + c_5 z^{-2}}
 * @f]
 * with normalized numerator coefficient c1 = 1.
 *
 * --- Pole/zero placement ---
 * Normalised centre frequency and pole/zero radii (per sample):
 *   wc    = 2*pi*fc / fs          (notch frequency, rad/sample)
 *   r     = exp(-pi*width / fs)   (pole radius, set by -3 dB bandwidth)
 *   rho   = 1 - (1 - r)*sqrt(depth)  (zero radius, set by depth)
 * Depth b in [0,1]: b = 0 -> rho = 1 -> zeros on the unit circle -> full
 * null at fc; b = 1 -> rho = r -> zeros cancel the poles -> pass-through.
 * Zeros at radius rho create the notch, poles at radius r (r < rho for any
 * depth < 1) guarantee stability.
 *
 * --- Coefficients ---
 *   c2 = -2*rho*cos(wc)   c3 = rho^2
 *   c4 = -2*r*cos(wc)     c5 = r^2
 *
 * --- Difference equation (implemented in notch_biquad_calc) ---
 * @f[
 * y[k] = x[k] + c_2 x[k-1] + c_3 x[k-2]
 *               - c_4 y[k-1] - c_5 y[k-2]
 * @f]
 * where x are input samples and y filtered output samples.
 *
 * --- Usage ---
 *   1. notch_biquad_init(): set fs/fc/width/depth and compute coefficients.
 *   2. notch_biquad_calc(): call once per sample; returns the filtered sample.
 *   3. notch_biquad_fc_set() / notch_biquad_bw_set(): retune at runtime
 *      (both recompute coefficients and clear the delay line).
 *   4. notch_biquad_reset(): clear delay-line history only.
 *
 * --- Notes ---
 * - fc must be well below fs/2 (Nyquist) for accurate placement.
 * - width is the -3 dB rejection bandwidth around fc.
 * - A notch with depth > 0 attenuates the centre frequency by a finite
 *   amount instead of nulling it completely.
 */

#ifndef _NOTCH_H_
#define _NOTCH_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifndef fp_t
#define fp_t float  /**< Floating-point type used by the filter */
#endif

/**
 * @brief Biquad notch-filter state structure.
 *
 * Holds the sampling frequency, centre frequency, bandwidth, depth,
 * pre-computed coefficients, and the delay-line history required to
 * process samples with the second-order IIR filter.
 * See the file header for the transfer function and coefficient math.
 */
typedef struct {
    fp_t fs;    /**< Sampling frequency (Hz) */
    fp_t fc;    /**< Centre (notch) frequency (Hz) */
    fp_t width; /**< -3 dB bandwidth (Hz) */
    fp_t depth; /**< Notch depth [0,1] (0 = full null, 1 = pass-through) */

    // c1 = 1
    fp_t c2;    /**< Numerator coefficient @f$c_2@f$ */
    fp_t c3;    /**< Numerator coefficient @f$c_3@f$ */
    fp_t c4;    /**< Denominator coefficient @f$c_4@f$ (sign-flipped in diff eq) */
    fp_t c5;    /**< Denominator coefficient @f$c_5@f$ (sign-flipped in diff eq) */
    fp_t x_k1;  /**< Input delay element @f$x[k-1]@f$ */
    fp_t x_k2;  /**< Input delay element @f$x[k-2]@f$ */
    fp_t y_k1;  /**< Output delay element @f$y[k-1]@f$ */
    fp_t y_k2;  /**< Output delay element @f$y[k-2]@f$ */
} NotchBiquad;

/**
 * @brief  Initialise the notch filter with full parameter set.
 * @param  notch  Pointer to a @ref NotchBiquad instance.
 * @param  fs     Sampling frequency in Hz (must be > 0).
 * @param  fc     Centre frequency in Hz (must be > 0).
 * @param  width  -3 dB bandwidth in Hz (must be > 0).
 * @param  depth  Notch depth in [0,1] (0 = full null, 1 = pass-through).
 * @return 0 on success, -1 if any parameter is invalid or `notch` is NULL.
 *
 * Computes the filter coefficients from the supplied parameters and
 * resets the delay-line history to zero.
 */
int notch_biquad_init(NotchBiquad *notch, fp_t fs, fp_t fc, fp_t width, fp_t depth);

/**
 * @brief  Process one input sample through the notch filter.
 * @param  notch  Pointer to a previously initialised @ref NotchBiquad.
 * @param  x      Current input sample.
 * @return Filtered output sample (0 if `notch` is NULL).
 *
 * Evaluates the difference equation documented in the file header and
 * updates the delay-line history.
 */
fp_t notch_biquad_calc(NotchBiquad *notch, fp_t x);

/**
 * @brief  Change the centre (notch) frequency on-the-fly.
 * @param  notch  Pointer to a @ref NotchBiquad instance.
 * @param  fc     New centre frequency in Hz (must be > 0).
 * @return 0 on success, -1 if invalid.
 *
 * Re-computes all coefficients that depend on @c fc and resets the
 * delay-line history.
 */
int notch_biquad_fc_set(NotchBiquad *notch, fp_t fc);

/**
 * @brief  Change bandwidth and/or depth on-the-fly.
 * @param  notch  Pointer to a @ref NotchBiquad instance.
 * @param  width  New -3 dB bandwidth in Hz (must be > 0).
 * @param  depth  New notch depth in [0,1] (0 = full null, 1 = pass-through).
 * @return 0 on success, -1 if invalid.
 *
 * Re-computes all coefficients that depend on @c width and @c depth
 * and resets the delay-line history.
 */
int notch_biquad_bw_set(NotchBiquad *notch, fp_t width, fp_t depth);

/**
 * @brief  Reset the filter's delay-line history to zero.
 * @param  notch  Pointer to a @ref NotchBiquad instance.
 */
void notch_biquad_reset(NotchBiquad *notch);

#ifdef __cplusplus
}
#endif

#endif
