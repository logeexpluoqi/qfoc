/**
 * Author: luoqi
 * Created Date: 2026-09-11 00:34:40
 * Last Modified: 2026-09-13 01:05:34
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 *
 * @brief Complete FOC (Field-Oriented Control) framework built on qfoc_base.
 *
 * qfoc is the highest level of the QFOC stack. It turns the minimal current loop
 * of qfoc_base into a full motor controller by adding a cascaded control
 * structure, a motor parameter model, safety limits and error reporting:
 *
 *   qfoc_core - stateless FOC math (Clarke/Park, SVM). No motor parameters.
 *   qfoc_base - minimal current loop around qfoc_core. No motor parameters.
 *   qfoc      - this header. Current + velocity + position cascade, motor
 *               parameters, limits and errors.
 *
 * --- Cascaded control loops ---
 * The three loops run at increasing rates, from slowest to fastest, and each one
 * generates the reference of the loop inside it:
 *
 *   qfoc_ploop_update()  position error -> velocity reference   (slowest)
 *   qfoc_vloop_update()  velocity error -> q-axis current ref.
 *   qfoc_iloop_update()  current loop   -> PWM output           (fastest, ISR)
 *
 * Each loop delegates to a user supplied callback in QFocOps and can be used on
 * its own: a torque application calls qfoc_iloop_update() alone, a speed
 * application adds qfoc_vloop_update(), a positioning application adds
 * qfoc_ploop_update(). The loops are therefore opt-in, not mandatory.
 *
 * --- User callbacks ---
 * Every callback in QFocOps receives the same user context that was passed to
 * qfoc_init() and a read-only view of the relevant state:
 *   - cur_ctrl and safety observe QFocBaseStates (current-loop signals).
 *   - vel_ctrl and pos_ctrl observe QFocStates (position/velocity).
 * The callbacks never see, and cannot modify, the framework's internal state.
 *
 * --- Safety and output gating ---
 * qfoc latches an error and only permits output while QFoc::error is
 * QFOC_ERROR_NONE. Once tripped, the voltage commands are held at zero until
 * qfoc_error_clear() is called, so a fault cannot chatter the output stage.
 *
 * When ops->safety is NULL the built-in interlock is used: it compares the state
 * against QFocLimits (bus voltage, phase current, velocity, position and the I²t
 * thermal integral) and latches the matching QFOC_ERROR_* code. A limit field
 * <= 0 (or an empty position range) disables that particular check.
 *
 * A user supplied safety callback replaces the built-in one. Returning non-zero
 * both trips the current cycle and latches QFOC_ERROR_SAFETY, so the trip is
 * not cleared implicitly on the next cycle; a more specific code assigned to
 * QFoc::error through the user context is preserved instead.
 *
 * --- Motor parameters and limits ---
 * QFocMotor and QFocLimits are immutable configuration tables owned by the
 * caller; qfoc only keeps const pointers to them. The motor parameters are
 * consumed by the callbacks (for example for feed-forward decoupling), while the
 * limits are enforced by the safety interlock described above.
 *
 * --- Electrical angle ---
 * qfoc_iloop_update() takes the electrical angle as an argument instead of
 * deriving it internally: the mechanical position may refer to either the rotor
 * or the output shaft (see QFocMotor::GR), so the position-to-angle conversion
 * is application specific and is left to the caller.
 *
 * Example:
 * @code
 *   static void my_pwm_set(fp_t va, fp_t vb, fp_t vc) { ... }
 *   static int my_safety(void *ctx, const QFocBaseStates *s) { ... }
 *   static int my_cur_ctrl(void *ctx, const QFocBaseStates *s, fp_t *vq, fp_t *vd) { ... }
 *   static int my_vel_ctrl(void *ctx, const QFocStates *s, fp_t *iq) { ... }
 *   static int my_pos_ctrl(void *ctx, const QFocStates *s, fp_t *vref) { ... }
 *
 *   static const QFocMotor  motor  = { .PP = 11, .GR = 1.0f, .Kt = 0.05f, ... };
 *   static const QFocLimits limits = { .vdc_max = 24.0f, ... };
 *   static const QFocOps    ops    = {
 *       .pwm_set  = my_pwm_set,
 *       .safety   = my_safety,
 *       .cur_ctrl = my_cur_ctrl,
 *       .vel_ctrl = my_vel_ctrl,
 *       .pos_ctrl = my_pos_ctrl,
 *   };
 *
 *   QFoc foc;
 *   qfoc_init(&foc, &axis, &motor, &ops, &limits);
 *
 *   // slow task:
 *   qfoc_kinematics_update(&foc, pos, vel);
 *   qfoc_pos_set(&foc, target);
 *   qfoc_ploop_update(&foc);
 *   qfoc_vloop_update(&foc);
 *   // fast task (current-loop ISR):
 *   qfoc_iloop_update(&foc, vdc, edeg, ia, ib, ic);
 * @endcode
 *
 * @note All angles are electrical angles in degrees, consistent with qfoc_core.
 * @note qfoc_base_init() is called internally by qfoc_init(); do not call it
 *       again on the embedded QFocBase.
 */

#ifndef _QFOC_H_
#define _QFOC_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include "qfoc_base.h"

/**
 * @brief Motor parameters.
 * @note  Immutable configuration table owned by the caller; qfoc stores only a
 *        const pointer to it. Fields marked (required) must always be valid,
 *        (optional) fields may be left zero when the feature that needs them is
 *        not used (e.g. feed-forward decoupling needs Rs/Ls/psi).
 */
typedef struct {
    /* --- mechanical parameters --- */
    size_t PP; ///< Number of pole pairs. (required)
    fp_t GR;   ///< Gear ratio between motor and output shaft. (required, 1.0f if none)
    fp_t Jm;   ///< Motor inertia, unit: kg·m². (optional)

    /* --- electrical parameters --- */
    fp_t Kt;  ///< Torque constant, unit: Nm/A. (required)
    fp_t Ke;  ///< Back-EMF constant, unit: V·s/rad. (required)
    fp_t Ls;  ///< Stator phase inductance, unit: H. (optional)
    fp_t Rs;  ///< Stator phase resistance, unit: Ω. (optional)
    fp_t psi; ///< Rotor flux linkage, unit: Wb. (optional)
} QFocMotor;

/**
 * @brief Safety limits.
 * @note  Immutable configuration table owned by the caller. Every field uses
 *        <= 0 (or [0, 0] for the position range) to mean "no limit". These
 *        limits are enforced by the built-in safety interlock, which is
 *        installed when QFocOps::safety is NULL; a user supplied safety callback
 *        replaces it and may either reuse QFoc::limits or apply its own rules.
 */
typedef struct {
    fp_t idc_max;    ///< Maximum phase current, unit: A, <= 0 means no limit. (required)
    fp_t vdc_max;    ///< Maximum DC bus voltage, unit: V, <= 0 means no limit. (required)
    fp_t vel_max;    ///< Maximum velocity, <= 0 means no limit. (required)
    fp_t pos_max[2]; ///< Position range [lower, upper], [0, 0] means no limit. (required)

    size_t i2t_period; ///< Thermal accumulation window, unit: control periods. (required)
    fp_t i2t_max;      ///< Maximum thermal integral I²t, <= 0 means no limit. (required)
} QFocLimits;

/**
 * @brief Outer-loop state: position/velocity feedback and references.
 * @note  Passed by const pointer to the velocity and position callbacks. The
 *        current-loop signals are not duplicated here; they are reachable
 *        through @ref base, which is const so the outer-loop callbacks cannot
 *        modify the inner-loop state either.
 */
typedef struct {
    fp_t pos; ///< Measured position (see @ref QFocMotor::GR for the reference frame).
    fp_t vel; ///< Measured velocity.

    fp_t pref; ///< Position reference, set by qfoc_pos_set().
    fp_t vref; ///< Velocity reference, set by qfoc_vel_set() or the position loop.

    const QFocBaseStates *base; ///< Read-only current-loop state from qfoc_base_update().
} QFocStates;

/**
 * @brief Velocity loop controller.
 * @note  Required to use qfoc_vloop_update(). Maps the velocity error onto the
 *        q-axis current reference.
 *
 * @param ctx     User context passed to qfoc_init().
 * @param states  Read-only outer-loop state (pos, vel, pref, vref).
 * @param iq      [out] q-axis current reference.
 * @return 0 on success, non-zero on fault.
 */
typedef int (*QFocVelCtrl)(void *ctx, const QFocStates *states, fp_t *iq);

/**
 * @brief Position loop controller.
 * @note  Required to use qfoc_ploop_update(). Maps the position error onto the
 *        velocity reference of the loop inside it.
 *
 * @param ctx     User context passed to qfoc_init().
 * @param states  Read-only outer-loop state (pos, vel, pref, vref).
 * @param vref    [out] Velocity reference fed to the velocity loop.
 * @return 0 on success, non-zero on fault.
 */
typedef int (*QFocPosCtrl)(void *ctx, const QFocStates *states, fp_t *vref);

/**
 * @brief User supplied callbacks.
 * @note  Immutable table owned by the caller. The current-loop callbacks reuse
 *        the typedefs of qfoc_base, so their signatures stay in sync with the
 *        inner loop. All callbacks that declare a @c ctx parameter receive the
 *        context passed to qfoc_init() unchanged; a callback observing the
 *        current loop gets a read-only QFocBaseStates and one observing an outer
 *        loop gets a read-only QFocStates.
 * @note  A non-zero return of @ref safety forces this cycle's voltage commands
 *        to zero and latches QFOC_ERROR_SAFETY, so output stays blocked until
 *        qfoc_error_clear() is called. A more specific code already assigned to
 *        QFoc::error through the user context is kept. When @ref safety is NULL
 *        the built-in interlock derived from QFocLimits is used instead.
 */
typedef struct {
    QFocPwmSet pwm_set;    ///< Writes the normalized duty cycles. Required.
    QFocBaseSafe safety;   ///< Current-loop interlock. Optional, may be NULL.
    QFocBaseCtrl cur_ctrl; ///< Current (torque) loop. Required for qfoc_iloop_update().
    QFocVelCtrl vel_ctrl;  ///< Velocity loop. Required for qfoc_vloop_update().
    QFocPosCtrl pos_ctrl;  ///< Position loop. Required for qfoc_ploop_update().
} QFocOps;

/**
 * @brief Framework error codes.
 * @note  Stored in QFoc::error. QFOC_ERROR_NONE is 0 (success); all other
 *        values are negative so they can be returned directly by the update
 *        functions.
 */
typedef enum {
    QFOC_ERROR_NONE = 0,          ///< No error.
    QFOC_ERROR_OVER_IDC = -1,     ///< Over current (DC bus / phase).
    QFOC_ERROR_OVER_VDC = -2,     ///< Over voltage (DC bus).
    QFOC_ERROR_OVER_THERMAL = -3, ///< Over thermal I²t.
    QFOC_ERROR_OVER_VEL = -4,     ///< Velocity limit exceeded.
    QFOC_ERROR_OVER_POS = -5,     ///< Position limit exceeded.
    QFOC_ERROR_PHASE = -6,        ///< Phase / commutation fault.
    QFOC_ERROR_PARAM = -7,        ///< Invalid parameter or NULL configuration.
    QFOC_ERROR_SAFETY = -8,       ///< User safety callback reported a fault.
} QFocError;

/**
 * @brief Top-level FOC controller.
 * @note  Aggregates the embedded current-loop machinery (@ref base), the
 *        outer-loop state (@ref states) and const pointers to the caller owned
 *        motor, limit and callback tables.
 * @note  The user context is stored once, in QFocBase::ctx, and is delivered
 *        unchanged to every callback of every layer. Read it back through
 *        `foc.base.ctx`.
 */
typedef struct {
    QFocBase base;            ///< Embedded current-loop machinery (qfoc_base).
    QFocStates states;        ///< Outer-loop position/velocity state.
    const QFocLimits *limits; ///< Safety limits (caller owned).
    const QFocMotor *motor;   ///< Motor parameters (caller owned).
    const QFocOps *ops;       ///< User callbacks (caller owned).
    QFocError error;          ///< Latched error, QFOC_ERROR_NONE when healthy.

    fp_t i2t_i2;    ///< Thermal accumulator: sum of I² over the current window.
    size_t i2t_cnt; ///< Thermal accumulator: samples in the current window.
} QFoc;

/**
 * @brief Initialize a qfoc instance.
 *
 * Zeroes the state (including the latched error and the thermal accumulator),
 * binds the configuration tables and the user context, and initializes the
 * embedded QFocBase so that the current-loop callbacks (cur_ctrl and safety)
 * from @p ops are driven through it. The built-in safety interlock is installed
 * when ops->safety is NULL.
 *
 * @param foc     Pointer to the QFoc instance.
 * @param ctx     User context, stored in the embedded QFocBase and forwarded to
 *                every callback of every layer; may be NULL.
 * @param motor   Motor parameters; must stay valid for the lifetime of @p foc.
 * @param ops     User callbacks; must stay valid for the lifetime of @p foc.
 * @param limits  Safety limits; must stay valid for the lifetime of @p foc.
 * @return 0 on success, -1 if foc, motor, ops, ops->pwm_set or ops->cur_ctrl is
 *         NULL, or if the embedded qfoc_base fails to initialize.
 */
int qfoc_init(QFoc *foc, void *ctx, const QFocMotor *motor, const QFocOps *ops, const QFocLimits *limits);

/**
 * @brief Update the outer-loop feedback (position and velocity).
 *
 * Typically called at the start of the slow control task, before the position
 * and velocity loops, with the latest encoder/observer estimates.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param pos  Measured position.
 * @param vel  Measured velocity.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_kinematics_update(QFoc *foc, fp_t pos, fp_t vel);

/**
 * @brief Set the d/q current references.
 *
 * Used for direct torque control, or by an external velocity/position loop that
 * replaces the built-in cascade.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param iq   q-axis current reference.
 * @param id   d-axis current reference.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_iqd_set(QFoc *foc, fp_t iq, fp_t id);

/**
 * @brief Set the velocity reference.
 *
 * Used when the velocity loop drives the current loop directly (position loop
 * disabled).
 *
 * @param foc  Pointer to the QFoc instance.
 * @param vel  Velocity reference.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_vel_set(QFoc *foc, fp_t vel);

/**
 * @brief Set the position reference.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param pos  Position reference.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_pos_set(QFoc *foc, fp_t pos);

/**
 * @brief Run one current-loop iteration.
 *
 * Forwards the measurements to the embedded QFocBase, which transforms the
 * currents, runs the cur_ctrl callback, reconstructs the DC-bus current, runs
 * the safety callback and modulates the PWM output. Equivalent to
 * qfoc_base_update() on QFoc::base. Intended to be called from the current-loop
 * / PWM ISR at the fastest rate.
 *
 * @param foc   Pointer to the QFoc instance.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @param ia    Measured phase A current.
 * @param ib    Measured phase B current.
 * @param ic    Measured phase C current.
 * @return 0 on success, -1 if foc is NULL or the current loop fails.
 */
int qfoc_iloop_update(QFoc *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic);

/**
 * @brief Run one velocity-loop iteration.
 *
 * Calls the vel_ctrl callback to turn the velocity error into a q-axis current
 * reference and passes it to the current loop. Call at a rate between the
 * position and current loops.
 *
 * @param foc  Pointer to the QFoc instance.
 * @return 0 on success, -1 if foc, ops or ops->vel_ctrl is NULL.
 */
int qfoc_vloop_update(QFoc *foc);

/**
 * @brief Run one position-loop iteration.
 *
 * Calls the pos_ctrl callback to turn the position error into a velocity
 * reference. Call at the slowest control rate.
 *
 * @param foc  Pointer to the QFoc instance.
 * @return 0 on success, -1 if foc, ops or ops->pos_ctrl is NULL.
 */
int qfoc_ploop_update(QFoc *foc);

/**
 * @brief Align the rotor to the d-axis.
 *
 * Applies a pure d-axis voltage through the embedded QFocBase so the rotor is
 * pulled onto the d-axis. Typically called once at standstill before closed-loop
 * operation. The alignment voltage is applied at the given electrical angle, so
 * calling it at a known angle (conventionally 0) makes the resulting offset
 * well defined.
 *
 * @note The resulting electrical angle offset is NOT stored by qfoc: after the
 *       rotor has settled, the caller is responsible for re-baselining, for
 *       example by zeroing the encoder or resetting its electrical angle
 *       reference.
 *
 * @param foc  Pointer to the QFoc instance.
 * @param vdc  DC bus voltage, must be > 0.
 * @param edeg Electrical angle in degrees.
 * @param vd   d-axis voltage used for alignment.
 * @return 0 on success, -1 if foc is NULL or the DC bus voltage is not positive.
 */
int qfoc_align(QFoc *foc, fp_t vdc, fp_t edeg, fp_t vd);

/**
 * @brief Clear the latched error and re-enable the output stage.
 *
 * Resets QFoc::error to QFOC_ERROR_NONE and restarts the I²t thermal window so a
 * cleared thermal fault does not re-trip immediately.
 *
 * @param foc  Pointer to the QFoc instance.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_error_clear(QFoc *foc);

#ifdef __cplusplus
}
#endif

#endif /* _QFOC_H_ */
