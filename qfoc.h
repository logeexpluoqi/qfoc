/**
 * Author: luoqi
 * Created Date: 2026-09-11 00:34:40
 * Last Modified: 2026-12-26 20:39:24
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 *
 * @brief Complete FOC motor controller built on qfoc_base.
 *
 * Adds opt-in cascaded position / velocity / current loops, safety limits and
 * latched error handling. The current-loop callbacks reuse the qfoc_base
 * typedefs, so controller code is portable between the two layers, and every
 * callback receives the user context plus a read-only state snapshot.
 *
 * See QFOC.md for the architecture, the safety model, the data flow and usage
 * examples. All angles are electrical angles in degrees.
 *
 * @note qfoc_base_init() is called internally by qfoc_init(); do not call it
 *       again on the embedded QFocBase.
 */

#ifndef _QFOC_H_
#define _QFOC_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include "qfoc_base.h"

/**
 * @brief Motor parameters (not stored by the framework).
 *
 * A convenience table for user callbacks, normally reached through ctx.
 */
typedef struct {
    /* --- mechanical parameters --- */
    uint8_t PP; ///< Number of pole pairs. (required)
    fp_t GR;    ///< Gear ratio between motor and output shaft. (required, 1.0f if none)
    fp_t Jm;    ///< Motor inertia, unit: kg·m². (optional)

    /* --- electrical parameters --- */
    fp_t Kt;  ///< Torque constant, unit: Nm/A. (required)
    fp_t Ke;  ///< Back-EMF constant, unit: V·s/rad. (required)
    fp_t Ls;  ///< Stator phase inductance, unit: H. (optional)
    fp_t Rs;  ///< Stator phase resistance, unit: Ω. (optional)
    fp_t psi; ///< Rotor flux linkage, unit: Wb. (optional)
} QFocMotor;

/**
 * @brief Safety limits, copied by qfoc_init().
 *
 * A field <= 0 disables that check; pos_min >= pos_max disables the position
 * range. Used by the built-in interlock when QFocOps::safety is NULL.
 */
typedef struct {
    fp_t iph_max; ///< Maximum peak phase current, unit: A, <= 0 means no limit.
    fp_t vdc_max; ///< Maximum DC bus voltage, unit: V, <= 0 means no limit.
    fp_t vdc_low; ///< Minimum DC bus voltage, unit: V, <= 0 means no limit.
    fp_t vel_max; ///< Maximum velocity, <= 0 means no limit.
    fp_t pos_min; ///< Lower position bound; the range is disabled when pos_min >= pos_max.
    fp_t pos_max; ///< Upper position bound.

    size_t i2t_window; ///< Thermal accumulation window, unit: control periods.
    fp_t i2t_max;      ///< Maximum average I², unit: A², <= 0 means no limit.

    uint16_t safety_div; ///< Slow-check divider: vdc/iph run every cycle,
                         ///< vel/pos and the I²t evaluation every N. 0 or 1
                         ///< means every cycle. Larger values lower ISR load
                         ///< but delay mechanical/thermal protection.
} QFocLimits;

/**
 * @brief Framework error codes, stored in QFocStates::error.
 */
typedef enum {
    QFOC_ERROR_NONE = 0,        ///< No error.
    QFOC_ERROR_OVER_IPH = -1,   ///< Peak phase current exceeded.
    QFOC_ERROR_OVER_VDC = -2,   ///< Over voltage (DC bus).
    QFOC_ERROR_OVER_THERM = -3, ///< Over thermal I²t.
    QFOC_ERROR_OVER_VEL = -4,   ///< Velocity limit exceeded.
    QFOC_ERROR_OVER_POS = -5,   ///< Position limit exceeded.
    QFOC_ERROR_PHASE = -6,      ///< Phase / commutation fault.
    QFOC_ERROR_PARAM = -7,      ///< Invalid parameter or NULL configuration.
    QFOC_ERROR_SAFETY = -8,     ///< User safety callback reported a fault.
    QFOC_ERROR_VDC_LOW = -9,    ///< Under voltage (DC bus).
} QFocError;

/**
 * @brief Outer-loop state: feedback, references and the latched error.
 *
 * Passed read-only to the velocity and position callbacks; current-loop signals
 * are available through @ref cur_states.
 */
typedef struct {
    fp_t pos; ///< Measured position (see @ref QFocMotor::GR for the reference frame).
    fp_t vel; ///< Measured velocity.

    fp_t pos_set; ///< Position reference, set by qfoc_pos_set().
    fp_t vel_set; ///< Velocity reference, set by qfoc_vel_set() or the position loop.

    const QFocBaseStates *cur_states; ///< Read-only current-loop state from qfoc_base_update().
    QFocError error;                  ///< Latched error, QFOC_ERROR_NONE when healthy.
} QFocStates;

/**
 * @brief Velocity loop controller: velocity error -> q-axis current reference.
 *
 * @param ctx     User context passed to qfoc_init().
 * @param states  Read-only outer-loop state (pos, vel, pos_set, vel_set, error).
 * @param iq_ref [out] q-axis current reference.
 * @return 0 on success, non-zero on fault.
 */
typedef int (*QFocVelocityCtrlFn)(void *ctx, const QFocStates *states, fp_t *iq_ref);

/**
 * @brief Position loop controller: position error -> velocity reference.
 *
 * @param ctx     User context passed to qfoc_init().
 * @param states  Read-only outer-loop state (pos, vel, pos_set, vel_set, error).
 * @param vel_ref [out] Velocity reference fed to the velocity loop.
 * @return 0 on success, non-zero on fault.
 */
typedef int (*QFocPositionCtrlFn)(void *ctx, const QFocStates *states, fp_t *vel_ref);

/**
 * @brief User supplied callbacks, copied by qfoc_init().
 *
 * A non-NULL safety callback replaces the built-in interlock. See QFOC.md for
 * the output gating and error latching rules.
 */
typedef struct {
    QFocPwmSetFn pwm_set;        ///< Writes the normalized duty cycles. Required.
    QFocCurrentCtrlFn cur_ctrl;  ///< Current (torque) loop. Required for qfoc_iloop_update().
    QFocLpfIqdFn lpf_iqd;        ///< Optional iq/id low-pass filter, may be NULL.
    QFocVelocityCtrlFn vel_ctrl; ///< Velocity loop. Required for qfoc_vloop_update().
    QFocPositionCtrlFn pos_ctrl; ///< Position loop. Required for qfoc_ploop_update().
    QFocSafetyFn safety;         ///< Current-loop interlock. Optional, may be NULL.
} QFocOps;

/**
 * @brief Top-level FOC controller.
 *
 * Self-contained: qfoc_init() copies the callbacks and limits. Do not copy a
 * QFoc by value, since QFocStates::cur_states points into the instance.
 */
typedef struct {
    QFocBase cur_loop; ///< Embedded current-loop machinery (qfoc_base).
    QFocStates states; ///< Outer-loop state, references and latched error.
    QFocLimits limits; ///< Safety limits (copied by qfoc_init()).
    QFocOps ops;       ///< User callbacks (copied by qfoc_init()).
    void *ctx;         ///< User context passed to qfoc_init(), forwarded to callbacks.

    fp_t i2t_acc;        ///< Thermal accumulator: sum of I² over the current window.
    size_t i2t_cnt;      ///< Thermal accumulator: samples in the current window.
    uint16_t safety_cnt; ///< Divider counter for the built-in slow checks.
    uint8_t output_off;  ///< Non-zero after the zero vector was written on a latched error.
} QFoc;

/**
 * @brief Initialize a qfoc instance and copy the configuration.
 *
 * Zeroes the state, copies ops and limits, binds ctx and initializes the
 * embedded current loop. See QFOC.md for the startup sequence and safety model.
 *
 * @param foc    Pointer to the QFoc instance.
 * @param ctx    User context forwarded to every callback; may be NULL.
 * @param ops    User callbacks. Required and copied.
 * @param limits Safety limits. May be NULL to disable all built-in limits.
 * @return 0 on success, -1 on invalid arguments or initialization failure.
 */
int qfoc_init(QFoc *foc, void *ctx, const QFocOps *ops, const QFocLimits *limits);

/**
 * @brief Update the position/velocity feedback.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param pos  Measured position.
 * @param vel  Measured velocity.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_feedback_update(QFoc *foc, fp_t pos, fp_t vel);

/**
 * @brief Set the d/q current references.
 *
 * @param foc     Pointer to the QFoc instance.
 * @param iq_ref  q-axis current reference.
 * @param id_ref  d-axis current reference.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_iqd_set(QFoc *foc, fp_t iq_ref, fp_t id_ref);

/**
 * @brief Set the position reference.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param pos  Position reference, stored in QFocStates::pos_set.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_pos_set(QFoc *foc, fp_t pos);

/**
 * @brief Set the velocity reference.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param vel  Velocity reference, stored in QFocStates::vel_set.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_vel_set(QFoc *foc, fp_t vel);

/**
 * @brief Run one current-loop iteration (from the PWM/ADC ISR).
 *
 * @param foc   Pointer to the QFoc instance.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @param ia    Measured phase A current.
 * @param ib    Measured phase B current.
 * @param ic    Measured phase C current.
 * @return 0 on success, -1 if foc is NULL, the current loop fails or an error
 *         is latched (including a trip detected during this call). When an
 *         error is latched the zero vector is written once if it has not been
 *         written yet.
 */
int qfoc_iloop_update(QFoc *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic);

/**
 * @brief Run one velocity-loop iteration.
 *
 * @param foc  Pointer to the QFoc instance.
 * @return 0 on success, -1 if not usable (NULL handle, missing callback or
 *         latched error).
 */
int qfoc_vloop_update(QFoc *foc);

/**
 * @brief Run one position-loop iteration.
 *
 * @param foc  Pointer to the QFoc instance.
 * @return 0 on success, -1 if not usable (NULL handle, missing callback or
 *         latched error).
 */
int qfoc_ploop_update(QFoc *foc);

/**
 * @brief Align the rotor to the d-axis with a pure d-axis voltage.
 *
 * The resulting angle offset is not stored; re-baseline the encoder afterwards.
 * See QFOC.md for the alignment procedure.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param vdc  DC bus voltage, must be > 0.
 * @param edeg Electrical angle in degrees.
 * @param vd   d-axis voltage used for alignment.
 * @return 0 on success, -1 on invalid arguments or latched error. When
 *         vdc <= 0 the PWM outputs are driven to zero and -1 is returned.
 */
int qfoc_axis_align(QFoc *foc, fp_t vdc, fp_t edeg, fp_t vd);

/**
 * @brief Clear the latched error and re-enable the output stage.
 *
 * Also resets the I²t window, the slow-check divider and the output-off flag,
 * so the next qfoc_iloop_update() writes normal PWM again.
 *
 * @param foc  Pointer to the QFoc instance.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_error_clear(QFoc *foc);

#ifdef __cplusplus
}
#endif

#endif /* _QFOC_H_ */
