/**
 * Author: luoqi
 * Created Date: 2026-09-09 23:34:41
 * Last Modified: 2026-09-12 23:07:23
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include "qfoc_base.h"
#include "qfoc_core.h"

int qfoc_base_init(QFocBase *foc, void *ctx, QFocPwmSet pwm_set, QFocBaseCtrl controller, QFocBaseSafe safety)
{
    if(!foc || !pwm_set || !controller) {
        return -1;
    }
    if(qfoc_core_init(&foc->core, pwm_set) != 0) {
        return -1;
    }
    foc->ctx = ctx;
    foc->controller = controller;
    foc->safety = safety;
    foc->states.qref = 0.0f;
    foc->states.dref = 0.0f;
    foc->states.ia = 0.0f;
    foc->states.ib = 0.0f;
    foc->states.ic = 0.0f;
    foc->states.iq = 0.0f;
    foc->states.id = 0.0f;
    foc->states.idc = 0.0f;
    foc->states.vdc = 0.0f;
    return 0;
}

int qfoc_base_update(QFocBase *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic)
{
    if(!foc || !foc->controller) {
        return -1;
    }
    fp_t vq = 0.0f, vd = 0.0f;
    fp_t ialpha, ibeta;

    foc->states.ia = ia;
    foc->states.ib = ib;
    foc->states.ic = ic;

    qfoc_clarke(ia, ib, ic, &ialpha, &ibeta);
    qfoc_park(ialpha, ibeta, edeg, &foc->states.iq, &foc->states.id);

    foc->states.vdc = vdc;
    if(foc->controller(foc->ctx, &foc->states, &vq, &vd) != 0) {
        vq = 0.0f;
        vd = 0.0f;
    }

    /* Reconstruct the average DC-bus current from the power balance between the
       commanded d/q voltages and the measured d/q currents. For a three-phase
       inverter with ia + ib + ic = 0 the duty-weighted sum of the phase currents
       equals this power balance, so the current drawn from the DC bus is:

           P = 3/2 * (vd * id + vq * iq) = vdc * idc
        => idc = 3/2 * (vd * id + vq * iq) / vdc

       The sign follows the power flow: positive when the inverter draws power
       from the bus (motoring), negative when it regenerates. It is evaluated
       from the commanded voltages before the safety interlock, so a trip does
       not feed back into its own input and the interlock stays latched instead
       of toggling. Assumes a lossless inverter and that the modulator stays
       within its linear range (unsaturated). */
    if(vdc > 0.0f) {
        foc->states.idc = 1.5f * (vq * foc->states.iq + vd * foc->states.id) / vdc;
    } else {
        foc->states.idc = 0.0f;
    }

    if(foc->safety) {
        if(foc->safety(foc->ctx, &foc->states) != 0) {
            vq = 0.0f;
            vd = 0.0f;
        }
    }
    qfoc_core_vqd_set(&foc->core, vq, vd);
    return qfoc_core_update(&foc->core, vdc, edeg);
}

int qfoc_base_iqd_set(QFocBase *foc, fp_t iq, fp_t id)
{
    if(!foc) {
        return -1;
    }
    foc->states.qref = iq;
    foc->states.dref = id;
    return 0;
}
