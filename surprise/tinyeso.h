/**
 * @author luoqi
 * @date 2026-07-31
 * @brief Normalized extended state observer (ESO) for ADRC.
 *        See README.md for the normalization and stability derivation.
 */

#ifndef _TINYESO_H_
#define _TINYESO_H_

#ifdef __cplusplus
extern "C" {
#endif

#ifndef fp_t
typedef float fp_t;
#endif

/** Extended state observer instance */
typedef struct {
    fp_t Ts;      // sample period (s)
    fp_t wo;      // observer bandwidth (rad/s), wo = 2*pi*fo
    fp_t tau;     // normalized step, tau = Ts*wo
    fp_t l1;      // normalized gain, 3*tau
    fp_t l2;      // normalized gain, 3*tau
    fp_t l3;      // normalized gain, tau
    fp_t bu;      // normalized input gain, b0/wo^2
    fp_t z1;      // estimated position p_hat
    fp_t z2;      // normalized velocity v_hat/wo
    fp_t z3;      // normalized disturbance d_hat/wo^2
    fp_t sat_z3;  // normalized saturation limit, sat_d/wo^2
} TinyEso;

/**
 * @brief  Initialize the ESO and clear its state
 * @param  eso    Observer instance
 * @param  ts     Sample period (s), must be > 0
 * @param  b0     Plant input gain (e.g. Kt/J), must be > 0
 * @param  fo     Observer bandwidth frequency (Hz), must be > 0 and
 *                Ts*2*pi*fo < TINYESO_TAU_MAX_ (4 - 2*sqrt(3) ~ 0.5359)
 * @param  sat_d  Saturation limit of d_hat in physical units, must be > 0
 * @return 0 on success, -1 on invalid argument (instance untouched)
 */
int tinyeso_init(TinyEso *eso, fp_t ts, fp_t b0, fp_t fo, fp_t sat_d);

/**
 * @brief  Retune the observer bandwidth, preserving physical state estimates
 * @param  eso  Observer instance (must be initialized)
 * @param  fo   New bandwidth frequency (Hz), same limit as tinyeso_init()
 * @return 0 on success, -1 on invalid argument (instance untouched)
 */
int tinyeso_fo_set(TinyEso *eso, fp_t fo);

/**
 * @brief  Run one ESO step (predict + correct)
 * @param  eso    Observer instance
 * @param  p      Measured position
 * @param  i      Applied current (plant input)
 * @param  p_hat  Output: estimated position
 * @param  v_hat  Output: estimated velocity
 * @param  d_hat  Output: estimated total disturbance (acceleration unit)
 * @return 0 on success, -1 on NULL argument
 */
int tinyeso_update(TinyEso *eso, fp_t p, fp_t i, fp_t *p_hat, fp_t *v_hat, fp_t *d_hat);

/**
 * @brief  Clear all state estimates, keeping gains
 * @param  eso  Observer instance
 * @return 0 on success, -1 on invalid argument
 */
int tinyeso_reset(TinyEso *eso);

#ifdef __cplusplus
}
#endif

#endif
