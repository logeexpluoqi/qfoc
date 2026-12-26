/**
 * Author: luoqi
 * Created Date: 2026-07-31 22:52:9
 * Last Modified: 2026-08-21 00:21:43
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 * Normalized extended state observer (ESO) for ADRC.
 * See README.md for the normalization and stability derivation.
 */

#include "tinyeso.h"

static const fp_t TINYESO_PI_ = 3.14159265358979323846f;

// Stability limit tau < 4 - 2*sqrt(3) ~ 0.5359, see README.md
#ifndef TINYESO_TAU_MAX_
#define TINYESO_TAU_MAX_ 0.5358984f
#else
#error "TINYESO_TAU_MAX_ is already defined"
#endif

int tinyeso_init(TinyEso *eso, fp_t ts, fp_t b0, fp_t fo, fp_t sat_d)
{
    if(!eso || ts <= 0.0f || b0 <= 0.0f || fo <= 0.0f || sat_d <= 0.0f) {
        return -1;
    }
    fp_t wo = 2.0f * TINYESO_PI_ * fo;
    fp_t tau = ts * wo;
    if(tau >= TINYESO_TAU_MAX_) {
        return -1;
    }
    eso->Ts = ts;
    eso->wo = wo;
    eso->sat_z3 = sat_d / (wo * wo); // store the saturation limit in normalized coordinates
    eso->tau = tau;
    eso->bu = b0 / (wo * wo);
    eso->l1 = 3.0f * tau;
    eso->l2 = 3.0f * tau;
    eso->l3 = tau;
    eso->z1 = 0.0f;
    eso->z2 = 0.0f;
    eso->z3 = 0.0f;
    return 0;
}

int tinyeso_fo_set(TinyEso *eso, fp_t fo)
{
    if(!eso || fo <= 0.0f || eso->Ts <= 0.0f) {
        return -1;
    }
    fp_t tau = eso->Ts * 2.0f * TINYESO_PI_ * fo;
    if(tau >= TINYESO_TAU_MAX_) {
        return -1;
    }
    // Convert normalized states and saturation limit to physical units with
    // the old wo, then re-normalize with the new wo.
    fp_t old_wo = eso->wo;
    fp_t b0 = eso->bu * old_wo * old_wo;
    fp_t v_hat = eso->z2 * old_wo;
    fp_t d_hat = eso->z3 * old_wo * old_wo;
    fp_t sat_d = eso->sat_z3 * old_wo * old_wo;

    fp_t wo = 2.0f * TINYESO_PI_ * fo;
    fp_t inv_wo = 1.0f / wo;
    eso->wo = wo;
    eso->tau = eso->Ts * wo;
    eso->bu = b0 * inv_wo * inv_wo;
    eso->sat_z3 = sat_d * inv_wo * inv_wo;
    eso->z2 = v_hat * inv_wo;
    eso->z3 = d_hat * inv_wo * inv_wo;
    eso->l1 = 3.0f * eso->tau;
    eso->l2 = 3.0f * eso->tau;
    eso->l3 = eso->tau;
    return 0;
}

int tinyeso_update(TinyEso *eso, fp_t p, fp_t i, fp_t *p_hat, fp_t *v_hat, fp_t *d_hat)
{
    if(!eso || !p_hat || !v_hat || !d_hat) {
        return -1;
    }

    // Prediction in normalized coordinates
    fp_t z1_pred = eso->z1 + eso->z2 * eso->tau;
    fp_t z2_pred = eso->z2 + (eso->bu * i + eso->z3) * eso->tau;
    fp_t z3_pred = eso->z3;

    // Position-error correction
    fp_t err = p - z1_pred;
    eso->z1 = z1_pred + eso->l1 * err;
    eso->z2 = z2_pred + eso->l2 * err;
    eso->z3 = z3_pred + eso->l3 * err;

    // Saturate disturbance state
    if(eso->z3 > eso->sat_z3) {
        eso->z3 = eso->sat_z3;
    } else if(eso->z3 < -eso->sat_z3) {
        eso->z3 = -eso->sat_z3;
    }

    // Output in physical units
    *p_hat = eso->z1;
    *v_hat = eso->z2 * eso->wo;
    *d_hat = eso->z3 * eso->wo * eso->wo;
    return 0;
}

int tinyeso_reset(TinyEso *eso)
{
    if(!eso) {
        return -1;
    }
    eso->z1 = 0.0f;
    eso->z2 = 0.0f;
    eso->z3 = 0.0f;
    return 0;
}
