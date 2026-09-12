/**
 * Author: luoqi
 * Created Date: 2026-09-06 00:08:56
 * Last Modified: 2026-09-11 23:29:18
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 *
 * @brief Core math primitives for FOC (Field-Oriented Control).
 *
 * This header provides a compact, fixed-point/float friendly toolbox used by the
 * FOC control loop. It contains four groups of functionality:
 *
 * --- 1. Stateful core driver ---
 * QFocCore bundles the DC bus voltage, the electrical angle, the (d,q) voltage
 * command and the user supplied pwm_set() callback. After qfoc_core_init(), a
 * single qfoc_core_update() drives the whole output stage: the inverse Park
 * transform followed by qfoc_svm(). qfoc_core_vqd_set() updates the (d,q) voltage
 * command for the next update, while qfoc_core_axis_align() forces a pure d-axis
 * voltage (vq = 0) so the rotor can be pulled onto the d-axis during encoder
 * alignment. The transform and SVM primitives are also exposed individually, so
 * the user can build a custom control loop without the QFocCore wrapper.
 *
 * --- 2. Coordinate transforms ---
 * The standard three-phase to two-phase (and back) transforms used in FOC:
 *   - Clarke / inverse Clarke: (a,b,c) <-> (alpha,beta) in the stationary frame.
 *   - Park / inverse Park:     (alpha,beta) <-> (d,q) in the rotating frame,
 *                              where the rotation angle is the electrical angle.
 * The Clarke transform is amplitude-invariant (the alpha/beta magnitude equals
 * the phase magnitude, no 3/2 factor needed on the inverse).
 *
 * --- 3. Space-Vector Modulation (SVM) ---
 * qfoc_svm() converts a (d,q) voltage command into normalized three-phase duty
 * values in [0, 1] using a min-max (zero-sequence) injection, which extends the
 * usable linear range up to vbus/sqrt(3) compared with pure sinusoidal PWM. It is
 * the modulation stage of qfoc_core_update() and may also be called directly.
 *
 * --- 4. Small math helpers ---
 * Trigonometric (lookup-table based), angle normalization, clamp/abs/fmod and
 * degree<->radian conversions. These avoid pulling in the full libm and are
 * suitable for cycle-accurate control ISRs.
 *
 * @note All angles are expressed in degrees unless the function name says
 *       otherwise (e.g. qfoc_rad_norm takes radians).
 */

#ifndef _QFOC_CORE_H_
#define _QFOC_CORE_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Floating-point type used throughout the FOC core.
 *        In QFOC architecture, fp_t is float.
 */
typedef float fp_t;

typedef struct {
    fp_t vdc;  ///< DC bus voltage, must be > 0.
    fp_t edeg; ///< Electrical angle in degrees.
    fp_t vq;   ///< q-axis voltage command.
    fp_t vd;   ///< d-axis voltage command.
    /**
     * @brief Function pointer to set the normalized three-phase duty cycles.
     * @note user need to implement this function and map the normalized
             duty cycles to the hardware PWM channels in this function.
     *
     * @param va_norm  Normalized duty for phase A, range [0, 1].
     * @param vb_norm  Normalized duty for phase B, range [0, 1].
     * @param vc_norm  Normalized duty for phase C, range [0, 1].
     */
    void (*pwm_set)(fp_t va_norm, fp_t vb_norm, fp_t vc_norm);
} QFocCore;

/**
 * @brief Initialize the FOC core.
 *
 * @param core  Pointer to the FOC core structure.
 * @param pwm_set Pointer to the function that sets the normalized three-phase duty cycles.
 * @return      0 on success, -1 if core or pwm_set is NULL.
 */
int qfoc_core_init(QFocCore *core, void (*pwm_set)(fp_t, fp_t, fp_t));

/**
 * @brief Update the FOC core with new input values.
 *
 * @param core  Pointer to the FOC core structure.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @param vq    q-axis voltage command.
 * @param vd    d-axis voltage command.
 * @return 0 on success, -1 if core or pwm_set is NULL.
 */
int qfoc_core_update(QFocCore *core, fp_t vdc, fp_t edeg);

/**
 * @brief Set the q-axis and d-axis voltage commands.
 *
 * @param core  Pointer to the FOC core structure.
 * @param vq    q-axis voltage command.
 * @param vd    d-axis voltage command.
 * @return 0 on success, -1 if core is NULL.
 */
int qfoc_core_vqd_set(QFocCore *core, fp_t vq, fp_t vd);

/**
 * @brief Align the rotor to the d-axis with a pure d-axis voltage vector.
 *
 * Forces vq = 0 and modulates only the given vd, so the stator current vector is
 * driven along the d-axis. When the rotor settles, its magnetic axis coincides
 * with the applied vector, which lets the caller zero the encoder/electrical angle.
 * Typically called once at standstill before entering closed-loop operation.
 *
 * @param core  Pointer to the FOC core structure.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @param vd    d-axis voltage command used for alignment.
 * @return 0 on success, -1 if core is NULL.
 */
int qfoc_core_axis_align(QFocCore *core, fp_t vdc, fp_t edeg, fp_t vd);

/* ==================================================================================== */
/* Core math primitives functions for FOC (Field-Oriented Control)                      */
/* User can use these core math primitives functions to implement the FOC control loop. */
/* ==================================================================================== */
/**
 * @brief Generate normalized three-phase duty cycles with space-vector modulation.
 *
 * @param vdc      DC bus voltage, must be > 0.
 * @param vq       q-axis voltage command.
 * @param vd       d-axis voltage command.
 * @param edeg     Electrical angle in degrees.
 * @param va_norm  [out] Normalized duty for phase A, range [0, 1].
 * @param vb_norm  [out] Normalized duty for phase B, range [0, 1].
 * @param vc_norm  [out] Normalized duty for phase C, range [0, 1].
 * @return 0 on success, -1 if any output pointer is NULL.
 */
int qfoc_svm(fp_t vdc, fp_t vq, fp_t vd, fp_t edeg, fp_t *va_norm, fp_t *vb_norm, fp_t *vc_norm);

/**
 * @brief Clarke transform: three-phase (a,b,c) to stationary (alpha,beta).
 *
 * @param a      Phase A value.
 * @param b      Phase B value.
 * @param c      Phase C value.
 * @param alpha  [out] Alpha-axis component.
 * @param beta   [out] Beta-axis component.
 */
void qfoc_clarke(fp_t a, fp_t b, fp_t c, fp_t *alpha, fp_t *beta);

/**
 * @brief Inverse Clarke transform: stationary (alpha,beta) to three-phase (a,b,c).
 *
 * @param alpha  Alpha-axis component.
 * @param beta   Beta-axis component.
 * @param a      [out] Phase A value.
 * @param b      [out] Phase B value.
 * @param c      [out] Phase C value.
 */
void qfoc_iclarke(fp_t alpha, fp_t beta, fp_t *a, fp_t *b, fp_t *c);

/**
 * @brief Park transform: stationary (alpha,beta) to rotating (q,d).
 *
 * @param alpha  Alpha-axis component.
 * @param beta   Beta-axis component.
 * @param edeg   Electrical angle in degrees.
 * @param q      [out] q-axis component.
 * @param d      [out] d-axis component.
 */
void qfoc_park(fp_t alpha, fp_t beta, fp_t edeg, fp_t *q, fp_t *d);

/**
 * @brief Inverse Park transform: rotating (q,d) to stationary (alpha,beta).
 *
 * @param q      q-axis component.
 * @param d      d-axis component.
 * @param edeg   Electrical angle in degrees.
 * @param alpha  [out] Alpha-axis component.
 * @param beta   [out] Beta-axis component.
 */
void qfoc_ipark(fp_t q, fp_t d, fp_t edeg, fp_t *alpha, fp_t *beta);

/**
 * @brief Normalize an angle in degrees into the range [0, 360).
 *
 * @param deg  Input angle in degrees (may be negative or > 360).
 * @return Equivalent angle in [0, 360).
 */
fp_t qfoc_deg_norm(fp_t deg);

/**
 * @brief Normalize an angle in radians into the range [0, 2*pi).
 *
 * @param rad  Input angle in radians (may be negative or > 2*pi).
 * @return Equivalent angle in [0, 2*pi).
 */
fp_t qfoc_rad_norm(fp_t rad);

/**
 * @brief Fast sine using a 1-degree resolution lookup table.
 *
 * @param deg  Angle in degrees.
 * @return sin(deg).
 */
fp_t qfoc_sin(fp_t deg);

/**
 * @brief Fast cosine implemented as sin(deg + 90).
 *
 * @param deg  Angle in degrees.
 * @return cos(deg).
 */
fp_t qfoc_cos(fp_t deg);

/**
 * @brief Absolute value of a floating-point number.
 *
 * @param x  Input value.
 * @return |x|.
 */
fp_t qfoc_abs(fp_t x);

/**
 * @brief Floating-point remainder with the sign of x (C fmod semantics).
 *
 * @param x  Dividend.
 * @param y  Divisor; if zero, x is returned unchanged.
 * @return Remainder of x / y, truncated toward zero, with the sign of x.
 */
fp_t qfoc_fmod(fp_t x, fp_t y);

/**
 * @brief Clamp a value to the closed interval [min, max].
 *
 * @param x    Input value.
 * @param min  Lower bound.
 * @param max  Upper bound.
 * @return min if x < min, max if x > max, otherwise x.
 */
fp_t qfoc_clamp(fp_t x, fp_t min, fp_t max);

/**
 * @brief Convert degrees to radians.
 *
 * @param deg  Angle in degrees.
 * @return Angle in radians.
 */
fp_t qfoc_deg2rad(fp_t deg);

/**
 * @brief Convert radians to degrees.
 *
 * @param rad  Angle in radians.
 * @return Angle in degrees.
 */
fp_t qfoc_rad2deg(fp_t rad);

#ifdef __cplusplus
}
#endif
#endif /* _QFOC_CORE_H_ */
