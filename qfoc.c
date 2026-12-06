/**
 * Author: luoqi
 * Created Date: 2026-09-11 00:34:33
 * Last Modified: 2026-12-06 19:02:59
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
 * The trip is latched in QFocStates::error: output stays blocked until
 * qfoc_error_clear() is called, which prevents a fault from chattering the
 * output stage.
 *
 * @param foc  Owning controller.
 * @param s    Current-loop state of this cycle.
 * @return 0 if healthy, -1 if any limit was violated.
 */
static int qfoc_safety_default_(QFoc *foc, const QFocBaseStates *s)
{
    const QFocLimits *lim = &foc->limits;

    fp_t i2 = s->iq * s->iq + s->id * s->id;

    /* Fast electrical checks every cycle: a bus over-voltage or a phase
       over-current must trip as fast as the current loop runs. First match
       wins, so the reported error has the highest priority. */
    if(lim->vdc_max > 0.0f && s->vdc > lim->vdc_max) {
        foc->states.error = QFOC_ERROR_OVER_VDC;
    } else if(lim->iph_max > 0.0f && i2 > lim->iph_max * lim->iph_max) {
        /* For the amplitude-invariant Clarke transform the d/q current vector
           magnitude equals the peak phase current. Compare squares to avoid a
           square root in the ISR. */
        foc->states.error = QFOC_ERROR_OVER_IPH;
    }

    /* Keep the thermal window in real time: accumulate every cycle, only
       evaluate the average at the slow-check rate below. */
    if(lim->i2t_max > 0.0f && lim->i2t_window > 0) {
        foc->i2t_acc += i2;
        foc->i2t_cnt++;
    }

    /* Mechanical and thermal evaluation every safety_div cycles. A zero
       divider means every cycle, preserving the old behavior. */
    uint16_t div = lim->safety_div > 0 ? lim->safety_div : 1;
    if(++foc->safety_cnt >= div) {
        foc->safety_cnt = 0;

        if(foc->states.error == QFOC_ERROR_NONE) {
            /* |vel| > vel_max, written out so the ISR does not call into
               qfoc_core for a single absolute value. */
            fp_t vel = foc->states.vel;
            if(lim->vel_max > 0.0f && (vel > lim->vel_max || vel < -lim->vel_max)) {
                foc->states.error = QFOC_ERROR_OVER_VEL;
            } else if(lim->pos_max > lim->pos_min &&
                      (foc->states.pos < lim->pos_min || foc->states.pos > lim->pos_max)) {
                foc->states.error = QFOC_ERROR_OVER_POS;
            }
        }

        if(lim->i2t_max > 0.0f && lim->i2t_window > 0 && foc->i2t_cnt >= lim->i2t_window) {
            if(foc->states.error == QFOC_ERROR_NONE && foc->i2t_acc / (fp_t)foc->i2t_cnt > lim->i2t_max) {
                foc->states.error = QFOC_ERROR_OVER_THERMAL;
            }
            foc->i2t_acc = 0.0f;
            foc->i2t_cnt = 0;
        }
    }

    return (foc->states.error != QFOC_ERROR_NONE) ? -1 : 0;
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
 * QFocBase is embedded by value in QFoc, so QFoc::cur_loop.states sits at a fixed
 * offset from the start of the QFoc object and the address of the snapshot is
 * enough to locate its owner.
 */
static inline QFoc *qfoc_from_states_(const QFocBaseStates *states)
{
    return (QFoc *)((uintptr_t)states - offsetof(QFoc, cur_loop.states));
}

static int iloop_ctrl_dispatch_(void *ctx, const QFocBaseStates *states, fp_t *vq, fp_t *vd)
{
    QFoc *foc = qfoc_from_states_(states);

    /* Output is only produced while no error is latched. Returning non-zero
       makes qfoc_base hold (vq, vd) at zero. */
    if(foc->states.error != QFOC_ERROR_NONE) {
        return -1;
    }
    return foc->ops.cur_ctrl(ctx, states, vq, vd);
}

static int iloop_safety_dispatch_(void *ctx, const QFocBaseStates *states)
{
    QFoc *foc = qfoc_from_states_(states);

    /* A latched trip stays latched, even if the condition has cleared. */
    if(foc->states.error != QFOC_ERROR_NONE) {
        return -1;
    }
    if(foc->ops.safety) {
        if(foc->ops.safety(ctx, states) != 0) {
            /* Latch the trip so it is not cleared implicitly on the next cycle.
               A specific code set by the callback is preserved. */
            if(foc->states.error == QFOC_ERROR_NONE) {
                foc->states.error = QFOC_ERROR_SAFETY;
            }
            return -1;
        }
        return 0;
    }
    return qfoc_safety_default_(foc, states);
}

int qfoc_init(QFoc *foc, void *ctx, const QFocOps *ops, const QFocLimits *limits)
{
    if(!foc || !ops || !ops->pwm_set || !ops->cur_ctrl) {
        return -1;
    }
    foc->ops = *ops;
    foc->limits = limits ? *limits : (QFocLimits){ 0 };
    foc->states = (QFocStates){ 0 };
    foc->states.cur_states = &foc->cur_loop.states;
    foc->i2t_acc = 0.0f;
    foc->i2t_cnt = 0;
    foc->safety_cnt = 0;

    /* The dispatcher table replaces the user callbacks in the embedded
       QFocBase so the framework can gate the output on the latched error and
       fall back to the built-in interlock. QFocBase copies it, so a local table
       is enough. */
    const QFocBaseOps base_ops = {
        .pwm_set = ops->pwm_set,
        .cur_ctrl = iloop_ctrl_dispatch_,
        .lpf_iqd = ops->lpf_iqd,
        .safety = iloop_safety_dispatch_,
    };

    /* The user context is stored once, in QFocBase::ctx, and reaches every
       callback of every layer through it. */
    if(qfoc_base_init(&foc->cur_loop, ctx, &base_ops) != 0) {
        return -1;
    }

    return 0;
}

int qfoc_feedback_update(QFoc *foc, fp_t pos, fp_t vel)
{
    if(!foc) {
        return -1;
    }
    foc->states.pos = pos;
    foc->states.vel = vel;
    return 0;
}

int qfoc_iqd_set(QFoc *foc, fp_t iq_ref, fp_t id_ref)
{
    if(!foc) {
        return -1;
    }
    return qfoc_base_iqd_set(&foc->cur_loop, iq_ref, id_ref);
}

int qfoc_vel_set(QFoc *foc, fp_t vel)
{
    if(!foc) {
        return -1;
    }
    foc->states.vel_set = vel;
    return 0;
}

int qfoc_pos_set(QFoc *foc, fp_t pos)
{
    if(!foc) {
        return -1;
    }
    foc->states.pos_set = pos;
    return 0;
}

int qfoc_iloop_update(QFoc *foc, fp_t vdc, fp_t edeg, fp_t ia, fp_t ib, fp_t ic)
{
    if(!foc) {
        return -1;
    }
    /* Report a gated loop the same way the outer loops do, so callers can
       detect that no output was produced. */
    if(foc->states.error != QFOC_ERROR_NONE) {
        return -1;
    }
    return qfoc_base_update(&foc->cur_loop, vdc, edeg, ia, ib, ic);
}

int qfoc_vloop_update(QFoc *foc)
{
    if(!foc || !foc->ops.vel_ctrl) {
        return -1;
    }
    /* While an error is latched the cascade is frozen so user integrators do
       not wind up against a disabled output stage. */
    if(foc->states.error != QFOC_ERROR_NONE) {
        return -1;
    }
    fp_t iq = 0.0f;
    if(foc->ops.vel_ctrl(foc->cur_loop.ctx, &foc->states, &iq) != 0) {
        /* Fail safe: drop the torque reference instead of holding the last one
           produced by the failed controller. */
        (void)qfoc_base_iqd_set(&foc->cur_loop, 0.0f, foc->cur_loop.states.id_set);
        return -1;
    }
    /* Cascade: the velocity loop drives the q axis, the d-axis reference is
       left untouched (normally zero for a surface PMSM). */
    return qfoc_base_iqd_set(&foc->cur_loop, iq, foc->cur_loop.states.id_set);
}

int qfoc_ploop_update(QFoc *foc)
{
    if(!foc || !foc->ops.pos_ctrl) {
        return -1;
    }
    if(foc->states.error != QFOC_ERROR_NONE) {
        return -1;
    }
    fp_t vel_ref = 0.0f;
    if(foc->ops.pos_ctrl(foc->cur_loop.ctx, &foc->states, &vel_ref) != 0) {
        /* Fail safe: command zero velocity instead of holding the stale
           reference from the previously successful cycle. */
        foc->states.vel_set = 0.0f;
        return -1;
    }
    foc->states.vel_set = vel_ref;
    return 0;
}

int qfoc_axis_align(QFoc *foc, fp_t vdc, fp_t edeg, fp_t vd)
{
    if(!foc) {
        return -1;
    }
    /* Alignment drives the output stage directly, so it obeys the same gating
       as the current loop: a latched fault must be cleared first. */
    if(foc->states.error != QFOC_ERROR_NONE) {
        return -1;
    }
    if(vdc <= 0.0f) {
        return -1;
    }
    return qfoc_core_axis_align(&foc->cur_loop.core, vdc, edeg, vd);
}

int qfoc_error_clear(QFoc *foc)
{
    if(!foc) {
        return -1;
    }
    foc->states.error = QFOC_ERROR_NONE;
    /* Restart the thermal window so a cleared thermal fault does not retrip on
       the next comparison. */
    foc->i2t_acc = 0.0f;
    foc->i2t_cnt = 0;
    foc->safety_cnt = 0;
    return 0;
}
