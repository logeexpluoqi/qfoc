/**
 * Author: luoqi
 * Created Date: 2026-09-06 00:08:56
 * Last Modified: 2026-12-26 23:47:10
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 *
 * @brief Stateless FOC math primitives and the QFocCore output driver.
 *
 * Provides the Clarke/Park transforms, space-vector modulation (SVM) and small
 * math helpers; fp_t is float. QFocCore bundles the stateful part: inverse Park
 * + SVM + the user pwm_set() callback.
 *
 * See QFOC.md for the Clarke convention, the SVM derivation and usage notes.
 * All angles are electrical angles in degrees unless the function name says
 * otherwise (e.g. qfoc_rad_norm takes radians).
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

/**
 * @brief Set the normalized three-phase duty cycles.
 * @note  User supplied. Typically maps the normalized values to the hardware PWM
 *        compare registers. Shared by qfoc_core, qfoc_base and qfoc.
 *
 * @param va_norm  Normalized duty for phase A, range [0, 1].
 * @param vb_norm  Normalized duty for phase B, range [0, 1].
 * @param vc_norm  Normalized duty for phase C, range [0, 1].
 */
typedef void (*QFocPwmSetFn)(fp_t va_norm, fp_t vb_norm, fp_t vc_norm);

typedef struct {
    fp_t vdc;             // DC bus voltage, must be > 0.
    fp_t edeg;            // Electrical angle in degrees.
    fp_t vq;              // q-axis voltage command.
    fp_t vd;              // d-axis voltage command.
    QFocPwmSetFn pwm_set; // Callback that writes the normalized three-phase duty cycles.
} QFocCore;

/**
 * @brief Initialize the FOC core.
 *
 * @param core  Pointer to the FOC core structure.
 * @param pwm_set Callback that sets the normalized three-phase duty cycles.
 * @return      0 on success, -1 if core or pwm_set is NULL.
 */
int qfoc_core_init(QFocCore *core, QFocPwmSetFn pwm_set);

/**
 * @brief Apply the current (vq, vd) command through inverse Park, SVM and pwm_set().
 *
 * @param core  Pointer to the FOC core structure.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @return 0 on success; -1 if core or pwm_set is NULL or vdc <= 0. In the latter
 *         case the PWM output is still driven to zero.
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
 * @brief Align the rotor to the d-axis with a pure d-axis voltage.
 *
 * Forces vq = 0, applies vd and updates the core command. See QFOC.md for the
 * alignment procedure.
 *
 * @param core  Pointer to the FOC core structure.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @param vd    d-axis voltage command used for alignment.
 * @return 0 on success; -1 if core or pwm_set is NULL or vdc <= 0. In the latter
 *         case the PWM output is still driven to zero.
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
 * @return 0 on success; -1 if any output pointer is NULL or vdc <= 0. In the
 *         latter case all three outputs are set to zero.
 */
int qfoc_svm(fp_t vdc, fp_t vq, fp_t vd, fp_t edeg, fp_t *va_norm, fp_t *vb_norm, fp_t *vc_norm);

/**
 * @brief SVM with sin/cos and 1/vdc supplied by the caller.
 *
 * Use this when the same angle is already needed elsewhere in the cycle, so
 * qfoc_sincos() and the reciprocal do not have to be evaluated twice.
 *
 * @param vdc       DC bus voltage, must be > 0.
 * @param inv_vdc   1.0f / vdc, must be > 0.
 * @param vq        q-axis voltage command.
 * @param vd        d-axis voltage command.
 * @param sin_edeg  sin(edeg).
 * @param cos_edeg  cos(edeg).
 * @param va_norm   [out] Normalized duty for phase A, range [0, 1].
 * @param vb_norm   [out] Normalized duty for phase B, range [0, 1].
 * @param vc_norm   [out] Normalized duty for phase C, range [0, 1].
 * @return 0 on success; -1 if any output pointer is NULL or vdc/inv_vdc <= 0.
 *         In the latter case all three outputs are set to zero.
 */
int qfoc_svm_sincos(fp_t vdc,
                    fp_t inv_vdc,
                    fp_t vq,
                    fp_t vd,
                    fp_t sin_edeg,
                    fp_t cos_edeg,
                    fp_t *va_norm,
                    fp_t *vb_norm,
                    fp_t *vc_norm);

/**
 * @brief Compute sin and cos of an angle with one normalization.
 *
 * @param edeg      Angle in degrees.
 * @param sin_edeg  [out] sin(edeg).
 * @param cos_edeg  [out] cos(edeg).
 */
void qfoc_sincos(fp_t edeg, fp_t *sin_edeg, fp_t *cos_edeg);

/* ========================================================================== */
/* Inline transforms shared by qfoc_core.c and qfoc_base.c                    */
/*                                                                            */
/* The coefficients are macros so every translation unit gets compile-time    */
/* literals without duplicating .rodata, and the transforms are static inline */
/* so the ISR path pays no cross-unit call.                                   */
/* ========================================================================== */

#define QFOC_ONE_BY_SQRT3 0.577350269189626f /* 1 / sqrt(3) */
#define QFOC_TWO_BY_3     0.666666666666667f /* 2 / 3       */
#define QFOC_SQRT3_BY_2   0.866025403784439f /* sqrt(3) / 2 */

/**
 * @brief Clarke transform: three-phase (a,b,c) to stationary (alpha,beta).
 *
 * @param a      Phase A value.
 * @param b      Phase B value.
 * @param c      Phase C value.
 * @param alpha  [out] Alpha-axis component.
 * @param beta   [out] Beta-axis component.
 */
static inline void qfoc_clarke(fp_t a, fp_t b, fp_t c, fp_t *alpha, fp_t *beta)
{
    *alpha = (a - 0.5f * (b + c)) * QFOC_TWO_BY_3;
    *beta = QFOC_SQRT3_BY_2 * (b - c) * QFOC_TWO_BY_3;
}

/**
 * @brief Inverse Clarke transform: stationary (alpha,beta) to three-phase (a,b,c).
 *
 * @param alpha  Alpha-axis component.
 * @param beta   Beta-axis component.
 * @param a      [out] Phase A value.
 * @param b      [out] Phase B value.
 * @param c      [out] Phase C value.
 */
static inline void qfoc_iclarke(fp_t alpha, fp_t beta, fp_t *a, fp_t *b, fp_t *c)
{
    *a = alpha;
    *b = -0.5f * alpha + QFOC_SQRT3_BY_2 * beta;
    *c = -0.5f * alpha - QFOC_SQRT3_BY_2 * beta;
}

/**
 * @brief Park transform: stationary (alpha,beta) to rotating (q,d).
 *
 * Takes sin/cos supplied by the caller so a control cycle that already called
 * qfoc_sincos() does not evaluate the angle a second time.
 *
 * @param alpha     Alpha-axis component.
 * @param beta      Beta-axis component.
 * @param sin_edeg  sin(edeg).
 * @param cos_edeg  cos(edeg).
 * @param q         [out] q-axis component.
 * @param d         [out] d-axis component.
 */
static inline void qfoc_park(fp_t alpha, fp_t beta, fp_t sin_edeg, fp_t cos_edeg, fp_t *q, fp_t *d)
{
    *q = beta * cos_edeg - alpha * sin_edeg;
    *d = alpha * cos_edeg + beta * sin_edeg;
}

/**
 * @brief Inverse Park transform: rotating (q,d) to stationary (alpha,beta).
 *
 * Takes sin/cos supplied by the caller so a control cycle that already called
 * qfoc_sincos() does not evaluate the angle a second time.
 *
 * @param q         q-axis component.
 * @param d         d-axis component.
 * @param sin_edeg  sin(edeg).
 * @param cos_edeg  cos(edeg).
 * @param alpha     [out] Alpha-axis component.
 * @param beta      [out] Beta-axis component.
 */
static inline void qfoc_ipark(fp_t q, fp_t d, fp_t sin_edeg, fp_t cos_edeg, fp_t *alpha, fp_t *beta)
{
    *alpha = d * cos_edeg - q * sin_edeg;
    *beta = d * sin_edeg + q * cos_edeg;
}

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
