/**
 * Author: luoqi
 * Created Date: 2026-09-09 23:34:50
 * Last Modified: 2026-09-12 23:07:13
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 *
 * @brief Base FOC (Field-Oriented Control) current-loop framework built on qfoc_core.
 *
 * qfoc_base turns the stateless math primitives of qfoc_core into a reusable,
 * hardware-agnostic current control loop. Each call to qfoc_base_update() performs
 * one full FOC iteration and is meant to run from the current-loop / PWM ISR:
 *
 *   1. Current acquisition - the measured phase currents (ia, ib, ic) and the DC
 *      bus voltage are stored in QFocBaseStates and the currents are transformed
 *      into the rotating frame (iq, id) with the Clarke and Park transforms of
 *      qfoc_core, using the supplied electrical angle.
 *   2. Current control     - the user supplied QFocBaseCtrl callback receives
 *      a read-only snapshot of QFocBaseStates (current references, feedback
 *      currents and DC-bus data) and returns the d/q voltage commands (vq, vd).
 *   3. DC-bus current      - the DC-bus current (idc) is reconstructed from the
 *      power balance idc = 3/2 * (vd*id + vq*iq) / vdc, using the commanded
 *      voltages of the current cycle before the safety interlock, so a trip stays
 *      latched instead of toggling.
 *   4. Safety interlock    - the optional QFocBaseSafe callback inspects the same
 *      read-only snapshot; when it reports a fault the voltage commands of the
 *      current cycle are forced to zero.
 *   5. Modulation          - qfoc_core performs the inverse Park transform and
 *      space-vector modulation on (vq, vd) and drives the three-phase PWM through
 *      the user supplied pwm_set() callback.
 *
 * Both callbacks observe the framework solely through the const QFocBaseStates
 * pointer and therefore cannot modify any other state of the loop. Because idc is
 * reconstructed after the controller has run, the controller sees the previous
 * cycle's value (one cycle of latency), while the safety callback sees the value
 * of the current cycle.
 *
 * The framework owns no timers or ISRs and does no scheduling: it is driven purely
 * by qfoc_base_update(). Current scaling, current-sense polarity and the electrical
 * angle are the caller's responsibility.
 *
 * Example:
 * @code
 *   static int my_controller(const QFocBaseStates *s, fp_t *vq, fp_t *vd)
 *   {
 *       *vq = pid_calc(&iq_pid, s->iq_ref - s->iq);
 *       *vd = pid_calc(&id_pid, s->id_ref - s->id);
 *       return 0;
 *   }
 *   static int my_safety(const QFocBaseStates *s) { return over_current(s->idc); }
 *
 *   QFocBase foc;
 *   qfoc_base_init(&foc, my_pwm_set, my_controller, my_safety);
 *   qfoc_base_iqd_set(&foc, iq_ref, id_ref);
 *   // from the current-loop ISR:
 *   qfoc_base_update(&foc, vdc, edeg, ia, ib, ic);
 * @endcode
 *
 * @note All angles are electrical angles in degrees, consistent with qfoc_core.
 */

#ifndef _QFOC_BASE_H_
#define _QFOC_BASE_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "qfoc_core.h"

/**
 * @brief Read-only snapshot of the current-loop state.
 * @note  Passed by const pointer to the user callbacks (controller and safety).
 *        It is therefore the only view the callbacks have of the framework: they
 *        can read the loop signals but cannot reach or modify any other state.
 */
typedef struct {
    fp_t vdc; ///< DC bus voltage of the current cycle.
    fp_t ia;  ///< Measured phase A current.
    fp_t ib;  ///< Measured phase B current.
    fp_t ic;  ///< Measured phase C current.
    fp_t iq;  ///< Measured q-axis current (Clarke + Park of ia/ib/ic).
    fp_t id;  ///< Measured d-axis current (Clarke + Park of ia/ib/ic).
    fp_t idc; ///< Reconstructed DC-bus current (power balance).

    fp_t qref; ///< q-axis current reference.
    fp_t dref; ///< d-axis current reference.
} QFocBaseStates;

/**
 * @brief Set the normalized three-phase duty cycles.
 * @note  User supplied. Typically maps the normalized values to the hardware PWM
 *        compare registers.
 *
 * @param va_norm  Normalized duty for phase A, range [0, 1].
 * @param vb_norm  Normalized duty for phase B, range [0, 1].
 * @param vc_norm  Normalized duty for phase C, range [0, 1].
 */
typedef void (*QFocPwmSet)(fp_t va_norm, fp_t vb_norm, fp_t vc_norm);

/**
 * @brief Current controller callback.
 * @note  User supplied. It maps the d/q current references onto the d/q voltage
 *        commands, using a read-only snapshot of the loop state. The callback
 *        cannot modify the framework state.
 *
 * @param ctx     User-supplied context pointer.
 * @param states  Read-only snapshot of the current-loop state.
 * @param vq      [out] q-axis voltage command.
 * @param vd      [out] d-axis voltage command.
 * @return 0 on success; a non-zero value forces (vq, vd) to zero for this cycle.
 */
typedef int (*QFocBaseCtrl)(void *ctx, const QFocBaseStates *states, fp_t *vq, fp_t *vd);

/**
 * @brief Safety interlock callback (optional).
 * @note  Invoked once per qfoc_base_update() before modulation. Return non-zero
 *        to trip: the voltage commands of the current cycle are forced to zero.
 *
 * @param ctx     User-supplied context pointer.
 * @param states  Read-only snapshot of the current-loop state (phase currents,
 *                d/q currents and the reconstructed DC-bus current).
 * @return 0 if healthy; non-zero to force the voltage commands to zero.
 */
typedef int (*QFocBaseSafe)(void *ctx, const QFocBaseStates *states);

typedef struct {
    QFocCore core;             ///< Underlying FOC core: inverse Park, SVM and PWM output.
    QFocBaseStates states;     ///< Current states of the FOC current loop.
    QFocBaseCtrl controller; ///< Current controller callback (required).
    QFocBaseSafe safety;     ///< Safety interlock callback (optional, may be NULL).
    void *ctx;                 ///< User-supplied context pointer.
} QFocBase;

/**
 * @brief Initialize a qfoc_base instance.
 *
 * Zeroes the runtime state and binds the user callbacks. The underlying qfoc_core
 * is initialized with the same pwm_set callback.
 *
 * @param foc         Pointer to the QFocBase instance.
 * @param ctx         User-supplied context pointer. May be NULL.
 * @param pwm_set     Callback that writes the normalized three-phase duty cycles. Required.
 * @param controller  Current controller callback. Required.
 * @param safety      Safety interlock callback. May be NULL to disable protection.
 * @return 0 on success, -1 if foc, pwm_set or controller is NULL, or if the core fails to initialize.
 */
int qfoc_base_init(QFocBase *foc, void *ctx, QFocPwmSet pwm_set, QFocBaseCtrl controller, QFocBaseSafe safety);

/**
 * @brief Run one FOC current-loop iteration.
 *
 * Stores the measurements, transforms the phase currents into the d/q frame
 * (qfoc_clarke + qfoc_park), runs the controller, reconstructs the DC-bus current
 * from the power balance and runs the optional safety interlock, then delegates
 * the inverse Park transform, space-vector modulation and PWM update to qfoc_core.
 * Intended to be called from the current-loop / PWM ISR.
 *
 * @param foc   Pointer to the QFocBase instance.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @param ia    Measured phase A current.
 * @param ib    Measured phase B current.
 * @param ic    Measured phase C current.
 * @return 0 on success, -1 if foc or its controller is NULL, or if the core update fails.
 */
int qfoc_base_update(QFocBase *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic);

/**
 * @brief Set the d/q current references.
 *
 * @param foc  Pointer to the QFocBase instance.
 * @param iq   q-axis current reference.
 * @param id   d-axis current reference.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_base_iqd_set(QFocBase *foc, fp_t iq, fp_t id);

#ifdef __cplusplus
}
#endif
#endif /* _QFOC_BASE_H_ */
