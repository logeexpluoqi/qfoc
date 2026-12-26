/**
 * Author: luoqi
 * Created Date: 2026-09-09 23:34:50
 * Last Modified: 2026-12-26 20:39:7
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 *
 * @brief Minimal, hardware-agnostic FOC current loop built on qfoc_core.
 *
 * qfoc_base_update() runs one current-loop iteration, meant to be called from
 * the current-loop / PWM ISR: Clarke/Park, current controller callback, DC-bus
 * current reconstruction, optional safety callback, then inverse Park + SVM +
 * pwm_set(). The framework owns no timers, ISRs or motor parameters.
 *
 * See QFOC.md for the update sequence, the idc timing and usage examples.
 * All angles are electrical angles in degrees.
 */

#ifndef _QFOC_BASE_H_
#define _QFOC_BASE_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "qfoc_core.h"

/**
 * @brief Read-only snapshot of the current-loop state.
 */
typedef struct {
    fp_t vdc; ///< DC bus voltage of the current cycle.
    fp_t ia;  ///< Measured phase A current.
    fp_t ib;  ///< Measured phase B current.
    fp_t ic;  ///< Measured phase C current.
    fp_t iq;  ///< q-axis current (Clarke + Park); filtered when lpf_iqd is set.
    fp_t id;  ///< d-axis current (Clarke + Park); filtered when lpf_iqd is set.
    fp_t iq_raw; ///< Unfiltered q-axis current, used by protection.
    fp_t id_raw; ///< Unfiltered d-axis current, used by protection.
    fp_t idc; ///< Reconstructed DC-bus current (from the applied duties).

    fp_t iq_set; ///< q-axis current reference.
    fp_t id_set; ///< d-axis current reference.
} QFocBaseStates;

/**
 * @brief Current controller callback: d/q references -> d/q voltages.
 *
 * @param ctx     User-supplied context pointer.
 * @param states  Read-only snapshot of the current-loop state.
 * @param vq      [out] q-axis voltage command.
 * @param vd      [out] d-axis voltage command.
 * @return 0 on success; a non-zero value forces (vq, vd) to zero for this cycle.
 */
typedef int (*QFocCurrentCtrlFn)(void *ctx, const QFocBaseStates *states, fp_t *vq, fp_t *vd);

/**
 * @brief Optional low-pass filter for the measured d/q currents.
 *
 * Called once per current-loop cycle, after Clarke/Park and before the current
 * controller. NULL disables filtering. Return 0 to use the filtered values;
 * a non-zero return keeps the unfiltered values. Only the values exposed as
 * QFocBaseStates::iq/id are filtered; iq_raw/id_raw stay unfiltered for
 * protection.
 *
 * @param ctx         User-supplied context pointer.
 * @param iq_in       Measured q-axis current.
 * @param id_in       Measured d-axis current.
 * @param iq_out      [out] Filtered q-axis current.
 * @param id_out      [out] Filtered d-axis current.
 * @return 0 on success; non-zero to keep the unfiltered values.
 */
typedef int (*QFocLpfIqdFn)(void *ctx, fp_t iq_in, fp_t id_in, fp_t *iq_out, fp_t *id_out);

/**
 * @brief Optional safety interlock callback (non-zero trips).
 *
 * @param ctx     User-supplied context pointer.
 * @param states  Read-only snapshot of the current-loop state.
 * @return 0 if healthy; non-zero to force the voltage commands to zero.
 */
typedef int (*QFocSafetyFn)(void *ctx, const QFocBaseStates *states);

typedef struct {
    QFocPwmSetFn pwm_set;       ///< Callback that writes the normalized three-phase duty cycles.
    QFocCurrentCtrlFn cur_ctrl; ///< Current controller callback (required).
    QFocLpfIqdFn lpf_iqd;       ///< Optional iq/id low-pass filter (may be NULL).
    QFocSafetyFn safety;        ///< Safety interlock callback (optional, may be NULL).
} QFocBaseOps;

typedef struct {
    QFocBaseOps ops;       ///< User callbacks (copied by qfoc_base_init()).
    QFocCore core;         ///< Underlying FOC core: inverse Park, SVM and PWM output.
    QFocBaseStates states; ///< Current-loop state.
    void *ctx;             ///< User-supplied context pointer.
} QFocBase;

/**
 * @brief Initialize a qfoc_base instance.
 *
 * Zeroes the state and copies ops. See QFOC.md for the current-loop sequence.
 *
 * @param foc  Pointer to the QFocBase instance.
 * @param ctx  User-supplied context pointer. May be NULL.
 * @param ops  Callback table. Required and copied.
 * @return 0 on success; -1 if foc, ops, ops->pwm_set or ops->cur_ctrl is NULL.
 */
int qfoc_base_init(QFocBase *foc, void *ctx, const QFocBaseOps *ops);

/**
 * @brief Run one FOC current-loop iteration (from the PWM/ADC ISR).
 *
 * @param foc   Pointer to the QFocBase instance.
 * @param vdc   DC bus voltage, must be > 0.
 * @param edeg  Electrical angle in degrees.
 * @param ia    Measured phase A current.
 * @param ib    Measured phase B current.
 * @param ic    Measured phase C current.
 * @return 0 on success, -1 if foc or its controller is NULL or the core update
 *         fails.
 */
int qfoc_base_update(QFocBase *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic);

/**
 * @brief Set the d/q current references.
 *
 * @param foc     Pointer to the QFocBase instance.
 * @param iq_ref  q-axis current reference.
 * @param id_ref  d-axis current reference.
 * @return 0 on success, -1 if foc is NULL.
 */
int qfoc_base_iqd_set(QFocBase *foc, fp_t iq_ref, fp_t id_ref);

#ifdef __cplusplus
}
#endif
#endif /* _QFOC_BASE_H_ */
