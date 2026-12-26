/**
 * @author luoqi
 * @date 2026-08-13
 * @brief First-order filtered model-inversion disturbance observer (DOB).
 *        See README.md for the derivation and tuning notes.
 */

#ifndef _TINYDOB_H_
#define _TINYDOB_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifndef fp_t
typedef float fp_t;
#endif

/** Disturbance observer instance */
typedef struct {
    fp_t Jn;        // nominal inertia
    fp_t Kt;        // torque constant (torque per unit current)
    fp_t Ts;        // sample period (s)
    fp_t tau;       // low-pass time constant (s), tau = 1/(2*pi*fo)
    fp_t b0;        // discrete gain, b0 = 1/(tau + Ts)
    fp_t v_k1;      // previous measured velocity v[n-1]
    fp_t d_hat_k1;  // previous disturbance estimate d_hat[n-1]
} TinyDob;

/**
 * @brief  Initialize the DOB and clear its state
 * @param  dob  Observer instance
 * @param  fo   Low-pass cutoff frequency (Hz), must be > 0
 * @param  Jn   Nominal inertia, must be > 0
 * @param  Kt   Torque constant, must be > 0
 * @param  Ts   Sample period (s), must be > 0
 * @return 0 on success, -1 on invalid argument (instance untouched)
 */
int tinydob_init(TinyDob *dob, fp_t fo, fp_t Jn, fp_t Kt, fp_t Ts);

/**
 * @brief  Run one DOB step
 * @param  dob  Observer instance
 * @param  i    Applied current
 * @param  v    Measured velocity
 * @return Estimated disturbance torque, 0 if dob is NULL
 */
fp_t tinydob_update(TinyDob *dob, fp_t i, fp_t v);

/**
 * @brief  Run one DOB step and gate the output near velocity reference
 * @param  dob   Observer instance
 * @param  i     Applied current
 * @param  v     Measured velocity
 * @param  vref  Velocity reference
 * @return Gated disturbance estimate, 0 if dob is NULL (state still updated)
 */
fp_t tinydob_update_transient_suppression(TinyDob *dob, fp_t i, fp_t v, fp_t vref);

/**
 * @brief  Retune the low-pass cutoff frequency, keeping the state
 * @param  dob  Observer instance (must be initialized)
 * @param  fo   New cutoff frequency (Hz), must be > 0
 * @return 0 on success, -1 on invalid argument (instance untouched)
 */
int tinydob_fo_set(TinyDob *dob, fp_t fo);

/**
 * @brief  Clear the one-sample states, keeping gains
 * @param  dob  Observer instance
 * @return 0 on success, -1 on invalid argument
 */
int tinydob_reset(TinyDob *dob);

#ifdef __cplusplus
}
#endif
#endif /* _TINYDOB_H_ */
