/**
 * @file tinypid.h
 * @author luoqi
 * @date 2026-06-07
 * @copyright 2026
 *
 * @brief Incremental (velocity-form) PID controller with trapezoidal integral
 *        and first-order low-pass filtered derivative.
 *        See README.md for the algorithm and anti-windup notes.
 */

#ifndef _TINYPID_H_
#define _TINYPID_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifndef fp_t
typedef float fp_t;
#endif

/** Incremental PID controller instance */
typedef struct {
    fp_t kp;     // proportional gain
    fp_t ki;     // integral gain, includes the sample period scaling
    fp_t kd;     // derivative gain, includes the sample period scaling
    fp_t alpha;  // derivative low-pass coefficient, (0, 1]; 1 disables filtering
    fp_t y_k1;   // previous output y[k-1]
    fp_t e_k1;   // previous error e[k-1]
    fp_t d_k1;   // previous filtered derivative term
    fp_t olim;   // output limit, 0 disables clamping
} TinyPid;

/**
 * @brief  Initialize the PID controller and clear its state
 * @param  pid    Controller instance
 * @param  kp     Proportional gain, >= 0
 * @param  ki     Integral gain, >= 0
 * @param  kd     Derivative gain, >= 0
 * @param  alpha  Derivative low-pass coefficient, 0 < alpha <= 1;
 *                smaller values smooth more, 1 disables filtering
 * @param  olim   Output limit, >= 0; 0 disables clamping
 * @return 0 on success, -1 on invalid argument
 */
int pid_init(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd, fp_t alpha, fp_t olim);

/**
 * @brief  Update gains, keeping the internal state
 * @param  pid  Controller instance
 * @param  kp   Proportional gain, >= 0
 * @param  ki   Integral gain, >= 0
 * @param  kd   Derivative gain, >= 0
 * @return 0 on success, -1 on invalid argument
 */
int pid_gain_set(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd);

/**
 * @brief  Update the derivative low-pass coefficient, keeping the state
 * @param  pid    Controller instance
 * @param  alpha  New coefficient, 0 < alpha <= 1
 * @return 0 on success, -1 on invalid argument
 */
int pid_alpha_set(TinyPid *pid, fp_t alpha);

/**
 * @brief  Run one PID step
 * @param  pid  Controller instance
 * @param  err  Current error, setpoint - feedback
 * @return Clamped output (absolute value, not a delta), 0 if pid is NULL
 */
fp_t pid_calc(TinyPid *pid, fp_t err);

/**
 * @brief  Clear the internal state, keeping gains
 * @param  pid  Controller instance
 * @return 0 on success, -1 on invalid argument
 */
int pid_reset(TinyPid *pid);

#ifdef __cplusplus
}
#endif

#endif
