/**
 * Author: luoqi
 * Created Date: 2026-08-13 00:51:38
 * Last Modified: 2026-08-21 00:14:27
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include "tinydob.h"

static const fp_t TINYDOB_PI_ = 3.14159265358979323846f;

static inline fp_t abs_(fp_t x)
{
    return (x >= 0.0f) ? x : -x;
}

int tinydob_init(TinyDob *dob, fp_t fo, fp_t Jn, fp_t Kt, fp_t Ts)
{
    if(!dob || fo <= 0.0f || Jn <= 0.0f || Kt <= 0.0f || Ts <= 0.0f) {
        return -1;
    }

    dob->Jn = Jn;
    dob->Kt = Kt;
    dob->Ts = Ts;

    dob->tau = 1.0f / (2.0f * TINYDOB_PI_ * fo);
    dob->b0 = 1.0f / (dob->tau + dob->Ts);
    dob->v_k1 = 0.0f;
    dob->d_hat_k1 = 0.0f;

    return 0;
}

fp_t tinydob_update(TinyDob *dob, fp_t i, fp_t v)
{
    if(!dob) {
        return 0.0f;
    }
    // clang-format off
    fp_t d_hat = dob->d_hat_k1 * dob->tau * dob->b0 
                + (v - dob->v_k1) * dob->Jn * dob->b0 
                - i * dob->Kt * dob->Ts * dob->b0;
    // clang-format on
    dob->v_k1 = v;
    dob->d_hat_k1 = d_hat;

    return d_hat;
}

fp_t tinydob_update_transient_suppression(TinyDob *dob, fp_t i, fp_t v, fp_t vref)
{
    if(!dob) {
        return 0.0f;
    }

    fp_t d_hat = tinydob_update(dob, i, v);

    fp_t r = abs_(vref - v) / (abs_(vref) + 1e-6f);

    if(r > 1.0f) {
        return 0.0f;
    }
    if(r > 0.5f) {
        return (1.0f - r) * d_hat;
    }
    return d_hat;

}

int tinydob_fo_set(TinyDob *dob, fp_t fo)
{
    if(!dob || fo <= 0.0f) {
        return -1;
    }
    dob->tau = 1.0f / (2.0f * TINYDOB_PI_ * fo);
    dob->b0 = 1.0f / (dob->tau + dob->Ts);
    return 0;
}

int tinydob_reset(TinyDob *dob)
{
    if(!dob) {
        return -1;
    }
    dob->v_k1 = 0.0f;
    dob->d_hat_k1 = 0.0f;
    return 0;
}
