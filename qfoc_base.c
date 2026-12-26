/**
 * Author: luoqi
 * Created Date: 2026-09-09 23:34:41
 * Last Modified: 2026-12-26 20:39:17
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include "qfoc_base.h"

int qfoc_base_init(QFocBase *foc, void *ctx, const QFocBaseOps *ops)
{
    if(!foc || !ops || !ops->pwm_set || !ops->cur_ctrl) {
        return -1;
    }
    if(qfoc_core_init(&foc->core, ops->pwm_set) != 0) {
        return -1;
    }
    foc->ops = *ops;
    foc->ctx = ctx;
    foc->states = (QFocBaseStates){ 0 };
    return 0;
}

int qfoc_base_update(QFocBase *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic)
{
    if(!foc || !foc->ops.cur_ctrl) {
        return -1;
    }
    fp_t vq = 0.0f, vd = 0.0f;
    fp_t ialpha, ibeta;
    fp_t iq, id;
    fp_t sin_edeg, cos_edeg;

    foc->states.ia = ia;
    foc->states.ib = ib;
    foc->states.ic = ic;

    /* One sin/cos evaluation serves both Park here and the SVM below. */
    qfoc_sincos(edeg, &sin_edeg, &cos_edeg);

    qfoc_clarke(ia, ib, ic, &ialpha, &ibeta);
    qfoc_park(ialpha, ibeta, sin_edeg, cos_edeg, &iq, &id);

    /* Keep the unfiltered readings for protection, then optionally low-pass
       filter the values handed to the current controller. If the filter
       reports a failure, keep the unfiltered values instead of stalling the
       current loop. */
    foc->states.iq_raw = iq;
    foc->states.id_raw = id;
    if(foc->ops.lpf_iqd) {
        fp_t iq_out = iq, id_out = id;
        if(foc->ops.lpf_iqd(foc->ctx, iq, id, &iq_out, &id_out) == 0) {
            iq = iq_out;
            id = id_out;
        }
    }
    foc->states.iq = iq;
    foc->states.id = id;

    foc->states.vdc = vdc;
    if(foc->ops.cur_ctrl(foc->ctx, &foc->states, &vq, &vd) != 0) {
        vq = 0.0f;
        vd = 0.0f;
    }

    /* Reconstruct the DC-bus current from the applied duties and phase
       currents. The leg voltage is duty * vdc and the motor neutral sits at
       half the bus, so the power drawn from the bus is

           P = sum((duty_i - 0.5) * vdc * i_i) = vdc * idc
        => idc = sum((duty_i - 0.5) * i_i)

       with sum(i_i) = 0. Using the duties that are actually applied keeps the
       estimate correct when the voltage command saturates, and needs neither a
       division nor a square root. It is evaluated before the safety interlock
       so a trip does not feed back into its own input and the interlock stays
       latched instead of toggling. Assumes a lossless inverter. */
    fp_t inv_vdc = 0.0f;
    if(vdc > 0.0f) {
        inv_vdc = 1.0f / vdc;
    }

    fp_t va_norm, vb_norm, vc_norm;
    int ret = qfoc_svm_sincos(vdc, inv_vdc, vq, vd, sin_edeg, cos_edeg, &va_norm, &vb_norm, &vc_norm);

    if(vdc > 0.0f) {
        foc->states.idc = (va_norm - 0.5f) * ia + (vb_norm - 0.5f) * ib + (vc_norm - 0.5f) * ic;
    } else {
        foc->states.idc = 0.0f;
    }

    if(foc->ops.safety && foc->ops.safety(foc->ctx, &foc->states) != 0) {
        vq = 0.0f;
        vd = 0.0f;
        if(vdc > 0.0f) {
            va_norm = 0.5f;
            vb_norm = 0.5f;
            vc_norm = 0.5f;
        } else {
            va_norm = 0.0f;
            vb_norm = 0.0f;
            vc_norm = 0.0f;
        }
    }
    foc->core.vdc = vdc;
    foc->core.edeg = edeg;
    foc->core.vq = vq;
    foc->core.vd = vd;
    foc->core.pwm_set(va_norm, vb_norm, vc_norm);
    return ret;
}

int qfoc_base_iqd_set(QFocBase *foc, fp_t iq_ref, fp_t id_ref)
{
    if(!foc) {
        return -1;
    }
    foc->states.iq_set = iq_ref;
    foc->states.id_set = id_ref;
    return 0;
}
