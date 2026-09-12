/**
 * Author: luoqi
 * Created Date: 2026-09-11 00:34:33
 * Last Modified: 2026-09-13 02:04:26
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include <stdint.h>

#include "qfoc.h"

/* ========================================================================== */
/* Safety interlock                                                           */
/* ========================================================================== */

/**
 * @brief Built-in safety interlock, used when QFocOps::safety is NULL.
 *
 * Compares the current-loop state and the outer-loop state against QFocLimits
 * and latches the matching QFOC_ERROR_* code. A limit field <= 0 (or an empty
 * position range) disables that particular check, so a configuration that only
 * cares about, say, over current stays valid.
 *
 * The trip is latched in QFoc::error: output stays blocked until
 * qfoc_error_clear() is called, which prevents a fault from chattering the
 * output stage.
 *
 * @param foc  Owning controller.
 * @param s    Current-loop state of this cycle.
 * @return 0 if healthy, -1 if any limit was violated.
 */
static int qfoc_safety_default_(QFoc *foc, const QFocBaseStates *s)
{
    const QFocLimits *lim = foc->limits;
    if(!lim) {
        return 0;
    }

    if(lim->vdc_max > 0.0f && s->vdc > lim->vdc_max) {
        foc->error = QFOC_ERROR_OVER_VDC;
    }

    if(lim->idc_max > 0.0f) {
        /* For the amplitude-invariant Clarke transform the d/q current vector
           magnitude equals the peak phase current. Compare squares to avoid a
           square root in the ISR. */
        fp_t i2 = s->iq * s->iq + s->id * s->id;
        if(i2 > lim->idc_max * lim->idc_max) {
            foc->error = QFOC_ERROR_OVER_IDC;
        }
    }

    if(lim->vel_max > 0.0f && qfoc_abs(foc->states.vel) > lim->vel_max) {
        foc->error = QFOC_ERROR_OVER_VEL;
    }

    if(lim->pos_max[1] > lim->pos_max[0] && (foc->states.pos < lim->pos_max[0] || foc->states.pos > lim->pos_max[1])) {
        foc->error = QFOC_ERROR_OVER_POS;
    }

    if(lim->i2t_max > 0.0f && lim->i2t_period > 0) {
        /* Accumulate I² over the configured window and check the average, so the
           thermal limit reacts to sustained overload rather than to a single
           sample. */
        foc->i2t_i2 += s->iq * s->iq + s->id * s->id;
        foc->i2t_cnt++;
        if(foc->i2t_cnt >= lim->i2t_period) {
            if(foc->i2t_i2 / (fp_t)foc->i2t_cnt > lim->i2t_max) {
                foc->error = QFOC_ERROR_OVER_THERMAL;
            }
            foc->i2t_i2 = 0.0f;
            foc->i2t_cnt = 0;
        }
    }

    return (foc->error != QFOC_ERROR_NONE) ? -1 : 0;
}

/* ============================================================================ */
/* Current-loop dispatch                                                        */
/*                                                                              */
/* qfoc_base is driven with dispatcher callbacks instead of the user callbacks  */
/* directly, so that the framework can gate the output on the latched error and */
/* substitute the built-in safety interlock.                                    */
/*                                                                              */
/* The context is unified: the user context is stored once in QFocBase::ctx and */
/* is delivered unchanged to every callback, at every layer. The dispatchers    */
/* only need the enclosing QFoc, which they recover from the state snapshot     */
/* instead of from the context.                                                 */
/* ============================================================================ */

/**
 * @brief Recover the enclosing QFoc from a current-loop state snapshot.
 *
 * QFocBase is embedded by value in QFoc, so QFoc::base.states sits at a fixed
 * offset from the start of the QFoc object and the address of the snapshot is
 * enough to locate its owner.
 */
static inline QFoc *qfoc_from_states_(const QFocBaseStates *states)
{
    return (QFoc *)((uintptr_t)states - offsetof(QFoc, base.states));
}

static int iloop_ctrl_dispatch_(void *ctx, const QFocBaseStates *states, fp_t *vq, fp_t *vd)
{
    QFoc *foc = qfoc_from_states_(states);

    /* Output is only produced while no error is latched. Returning non-zero
       makes qfoc_base hold (vq, vd) at zero. */
    if(foc->error != QFOC_ERROR_NONE) {
        return -1;
    }
    return foc->ops->cur_ctrl(ctx, states, vq, vd);
}

static int iloop_safety_dispatch_(void *ctx, const QFocBaseStates *states)
{
    QFoc *foc = qfoc_from_states_(states);

    /* A latched trip stays latched, even if the condition has cleared. */
    if(foc->error != QFOC_ERROR_NONE) {
        return -1;
    }
    if(foc->ops->safety) {
        if(foc->ops->safety(ctx, states) != 0) {
            /* Latch the trip so it is not cleared implicitly on the next cycle.
               A specific code set by the callback is preserved. */
            if(foc->error == QFOC_ERROR_NONE) {
                foc->error = QFOC_ERROR_SAFETY;
            }
            return -1;
        }
        return 0;
    }
    return qfoc_safety_default_(foc, states);
}

int qfoc_init(QFoc *foc, void *ctx, const QFocMotor *motor, const QFocOps *ops, const QFocLimits *limits)
{
    if(!foc || !motor || !ops || !ops->pwm_set || !ops->cur_ctrl) {
        return -1;
    }
    foc->motor = motor;
    foc->ops = ops;
    foc->limits = limits;
    foc->error = QFOC_ERROR_NONE;
    foc->i2t_i2 = 0.0f;
    foc->i2t_cnt = 0;

    /* The user context is stored once, in QFocBase::ctx, and reaches every
       callback of every layer through it. */
    if(qfoc_base_init(&foc->base, ctx, ops->pwm_set, iloop_ctrl_dispatch_, iloop_safety_dispatch_) != 0) {
        return -1;
    }

    foc->states.pos = 0.0f;
    foc->states.vel = 0.0f;
    foc->states.pref = 0.0f;
    foc->states.vref = 0.0f;
    foc->states.base = &foc->base.states;
    return 0;
}

int qfoc_kinematics_update(QFoc *foc, fp_t pos, fp_t vel)
{
    if(!foc) {
        return -1;
    }
    foc->states.pos = pos;
    foc->states.vel = vel;
    return 0;
}

int qfoc_iqd_set(QFoc *foc, fp_t iq, fp_t id)
{
    if(!foc) {
        return -1;
    }
    return qfoc_base_iqd_set(&foc->base, iq, id);
}

int qfoc_vel_set(QFoc *foc, fp_t vel)
{
    if(!foc) {
        return -1;
    }
    foc->states.vref = vel;
    return 0;
}

int qfoc_pos_set(QFoc *foc, fp_t pos)
{
    if(!foc) {
        return -1;
    }
    foc->states.pref = pos;
    return 0;
}

int qfoc_iloop_update(QFoc *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic)
{
    if(!foc) {
        return -1;
    }
    return qfoc_base_update(&foc->base, vdc, edeg, ia, ib, ic);
}

int qfoc_vloop_update(QFoc *foc)
{
    if(!foc || !foc->ops || !foc->ops->vel_ctrl) {
        return -1;
    }
    /* While an error is latched the cascade is frozen so user integrators do
       not wind up against a disabled output stage. */
    if(foc->error != QFOC_ERROR_NONE) {
        return -1;
    }
    fp_t iq = 0.0f;
    if(foc->ops->vel_ctrl(foc->base.ctx, &foc->states, &iq) != 0) {
        return -1;
    }
    /* Cascade: the velocity loop drives the q axis, the d-axis reference is
       left untouched (normally zero for a surface PMSM). */
    return qfoc_base_iqd_set(&foc->base, iq, foc->base.states.dref);
}

int qfoc_ploop_update(QFoc *foc)
{
    if(!foc || !foc->ops || !foc->ops->pos_ctrl) {
        return -1;
    }
    if(foc->error != QFOC_ERROR_NONE) {
        return -1;
    }
    fp_t vref = 0.0f;
    if(foc->ops->pos_ctrl(foc->base.ctx, &foc->states, &vref) != 0) {
        return -1;
    }
    foc->states.vref = vref;
    return 0;
}

int qfoc_align(QFoc *foc, fp_t vdc, fp_t edeg, fp_t vd)
{
    if(!foc) {
        return -1;
    }
    if(vdc <= 0.0f) {
        return -1;
    }
    return qfoc_core_axis_align(&foc->base.core, vdc, edeg, vd);
}

int qfoc_error_clear(QFoc *foc)
{
    if(!foc) {
        return -1;
    }
    foc->error = QFOC_ERROR_NONE;
    /* Restart the thermal window so a cleared thermal fault does not retrip on
       the next comparison. */
    foc->i2t_i2 = 0.0f;
    foc->i2t_cnt = 0;
    return 0;
}
