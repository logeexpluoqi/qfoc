/**
 * @file tinypid.h
 * @author luoqi
 * @date 2026-06-07
 * @copyright 2026
 *
 * @brief A lightweight, efficient PID controller implementation for embedded systems.
 *
 * This header provides a minimal yet complete PID (Proportional-Integral-Derivative)
 * controller implementation designed for resource-constrained embedded environments.
 * The algorithm uses a discrete-time approximation suitable for digital control systems.
 *
 * --- Controller form (incremental / velocity form) ---
 * Instead of computing the absolute output from the full error history, the
 * controller computes the output increment and accumulates it:
 * @f[
 * \Delta u[k] = k_p (e[k] - e[k-1]) + k_i e[k] + k_d (e[k] - 2e[k-1] + e[k-2])
 * u[k] = u[k-1] + \Delta u[k]
 * @f]
 * where e[k] = setpoint - process variable. Terms:
 *   - Proportional: kp * (e[k] - e[k-1]) — reacts to the error step, i.e. the
 *     rate of change of the error.
 *   - Integral: ki * e[k] — accumulates the error; the discrete integral
 *     implicit in the accumulation of delta_k gives zero steady-state error.
 *   - Derivative: kd * (e[k] - 2*e[k-1] + e[k-2]) — the second difference
 *     approximates the second derivative of the error; using the error signal
 *     avoids the "derivative kick" caused by step changes in the setpoint.
 *
 * Because the integral action lives in the accumulation (u[k] = u[k-1] + ...),
 * this is an incremental (velocity-form) PID: the integral state is the
 * previous output itself, so no separate anti-windup integrator is needed —
 * the output clamp [-olim, olim] directly bounds the accumulated state and
 * therefore inherently provides anti-windup.
 *
 * --- Output limiting ---
 * The output is clamped to [-olim, olim] after every step, which also
 * bounds the internal integral state and prevents integral windup.
 *
 * --- Usage ---
 *   1. pid_init(): set gains and output limit, zero all state.
 *   2. pid_calc(): call once per control cycle with the current error;
 *      returns the clamped output.
 *   3. pid_gain_set(): retune gains at runtime (resets state).
 *   4. pid_reset(): zero the internal state, keep gains.
 *
 * --- Notes ---
 * - All gains must be >= 0.
 * - olim = 0 disables the limit (no clamping).
 * - This is an incremental form: the returned value is an absolute output
 *   accumulated from previous steps, not a delta.
 */

#ifndef _TINYPID_H_
#define _TINYPID_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Floating-point type definition for PID calculations.
 *
 * This type can be overridden by defining fp_t before including this header
 * to use double precision or other floating-point types as needed.
 */
#ifndef fp_t
typedef float fp_t;
#endif

/**
 * @struct TinyPid
 * @brief PID controller instance structure.
 *
 * Contains all parameters and state variables required for PID computation.
 * The controller uses a backward difference approximation for derivative calculation
 * and includes output limiting to prevent windup.
 */
typedef struct {
    /** @brief Proportional gain. Determines the reaction to the current error. */
    fp_t kp;
    /** @brief Integral gain. Determines the reaction based on accumulated error. */
    fp_t ki;
    /** @brief Derivative gain. Determines the reaction based on error rate of change. */
    fp_t kd;

    /** @brief Previous output value (y[k-1]). Used for derivative calculation. */
    fp_t y_k1;
    /** @brief Previous error value (e[k-1]). Used for integral and derivative terms. */
    fp_t e_k1;
    /** @brief Error value before previous (e[k-2]). Used for derivative calculation. */
    fp_t e_k2;

    /** @brief Output limit. Maximum absolute value of the controller output. */
    fp_t olim;
} TinyPid;

/**
 * @brief Initialize a PID controller instance.
 *
 * Sets up the PID controller with specified gains and output limit,
 * and initializes all state variables to zero.
 *
 * @param[in,out] pid Pointer to the TinyPid instance to initialize.
 * @param[in] kp Proportional gain value.
 * @param[in] ki Integral gain value.
 * @param[in] kd Derivative gain value.
 * @param[in] olim Output limit (maximum absolute output value).
 *
 * @return 0 on success, -1 if pid pointer is NULL.
 */
int pid_init(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd, fp_t olim);

/**
 * @brief Update PID controller gains.
 *
 * Sets new proportional, integral, and derivative gains without affecting
 * the controller's internal state variables.
 *
 * @param[in,out] pid Pointer to the TinyPid instance.
 * @param[in] kp New proportional gain value.
 * @param[in] ki New integral gain value.
 * @param[in] kd New derivative gain value.
 *
 * @return 0 on success, -1 if pid pointer is NULL.
 */
int pid_gain_set(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd);

/**
 * @brief Calculate PID controller output.
 *
 * Computes the incremental PID output described in the file header
 * (velocity form, clamped to [-olim, olim]).
 *
 * @param[in,out] pid Pointer to the TinyPid instance.
 * @param[in] err Current error value (setpoint - process variable).
 *
 * @return The computed PID output value, or 0.0 if pid pointer is NULL.
 */
fp_t pid_calc(TinyPid *pid, fp_t err);

/**
 * @brief Reset PID controller state.
 *
 * Resets all internal state variables (y_k1, e_k1, e_k2) to zero,
 * effectively restarting the controller while preserving gain settings.
 *
 * @param[in,out] pid Pointer to the TinyPid instance.
 *
 * @return 0 on success, -1 if pid pointer is NULL.
 */
int pid_reset(TinyPid *pid);

#ifdef __cplusplus
}
#endif

#endif
