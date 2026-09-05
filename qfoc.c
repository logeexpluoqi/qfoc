/**
 * Author: luoqi
 * Created Date: 2025-11-11 19:00:21
 * Last Modified: 2026-09-06 00:31:50
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#include "qfoc.h"

static inline fp_t clamp_(fp_t val, fp_t min, fp_t max)
{
    return (val > max) ? max : ((val < min) ? min : val);
}

static inline fp_t abs_(fp_t x)
{
    return (x >= 0) ? x : -x;
}

/* memset replacement, avoids linking against libc */
static void *memset_(void *dest, int c, uint32_t n)
{
    uint8_t *p = (uint8_t *)dest;

    while(n--) {
        *p++ = (uint8_t)c;
    }
    return dest;
}

/* fmod replacement, result keeps the sign of x */
static inline fp_t fmodf_(fp_t x, fp_t y)
{
    if(y == 0) {
        return NAN;
    }
    return x - (fp_t)(int)(x / y) * y;
}

/* Normalize an angle into the range [0, 360) degrees */
static inline fp_t deg_norm_(fp_t deg)
{
    deg = fmodf_(deg, 360.0f);
    return (deg < 0) ? deg + 360.0f : deg;
}

static const fp_t QFOC_ONE_BY_SQRT3_ = 0.577350269189626f; /* 1 / sqrt(3) */
static const fp_t QFOC_TWO_BY_SQRT3_ = 1.154700538379252f; /* 2 / sqrt(3) */
static const fp_t QFOC_SQRT3_BY_2_ = 0.866025403784439f;   /* sqrt(3) / 2 */
static const fp_t QFOC_2_BY_3_ = 0.666666666666667f;       /* 2 / 3       */

// clang-format off
static const fp_t fast_sin_table_[91] = {
    0.0,           0.017452406,   0.034899497,   0.052335956,   0.069756474,
    0.087155743,   0.104528463,   0.121869343,   0.139173101,   0.156434465,
    0.173648178,   0.190809,      0.207911,      0.224951,      0.241922,
    0.258819,      0.275637,      0.292372,      0.309017,      0.325568,
    0.342020,      0.358368,      0.374607,      0.390731,      0.406737,
    0.422618,      0.438371,      0.453990,      0.469472,      0.48481,
    0.5,           0.515038,      0.529919,      0.544639,      0.559193,
    0.573576,      0.587785,      0.601815,      0.615661,      0.62932,
    0.642788,      0.656059,      0.669131,      0.681998,      0.694658,
    0.707107,      0.71934,       0.731354,      0.743145,      0.75471,
    0.766044,      0.777146,      0.788011,      0.798636,      0.809017,
    0.819152,      0.829038,      0.838671,      0.848048,      0.857167,
    0.866025,      0.87462,       0.882948,      0.891007,      0.898794,
    0.906308,      0.913545,      0.920505,      0.927184,      0.93358,
    0.939693,      0.945519,      0.951057,      0.956305,      0.961262,
    0.965926,      0.970296,      0.97437,       0.978148,      0.981627,
    0.984808,      0.987688,      0.990268,      0.992546,      0.994522,
    0.996195,      0.997564,      0.99863,       0.999391,      0.999848,
    1.0
};
// clang-format on

static fp_t sin_(fp_t deg)
{
    /* First map deg into [0, 360) so negative angles are handled too */
    deg = deg_norm_(deg);

    fp_t sign = 1.0f;
    /* Fold into [0, 180] with sin(x) = -sin(x - 180) */
    if(deg > 180.0f) {
        deg -= 180.0f;
        sign = -1.0f;
    }
    /* Fold into [0, 90] with sin(x) = sin(180 - x) */
    if(deg > 90.0f) {
        deg = 180.0f - deg;
    }

    /* Lookup-table interpolation, 1 deg resolution */
    int index = (int)deg;
    if(index >= 90) { /* deg == 90 exactly, table index would be 91 */
        return sign * fast_sin_table_[90];
    }
    fp_t fraction = deg - index;
    fp_t sin_val = fast_sin_table_[index] * (1.0f - fraction) + fast_sin_table_[index + 1] * fraction;
    return sign * sin_val;
}

static inline fp_t cos_(fp_t deg)
{
    return sin_(deg + 90);
}

static inline fp_t sqrt_(fp_t x)
{
    /* Fast inverse-square-root trick; guard degenerate inputs */
    if(x <= 0) {
        return 0;
    }
    union {
        fp_t f;
        int i;
    } conv;
    fp_t x2 = x * 0.5f;
    conv.f = x;
    conv.i = 0x5f3504f3 - (conv.i >> 1);
    x = conv.f;
    x = x * (1.5f - (x2 * x * x)); // 1st Newton iteration
    x = x * (1.5f - (x2 * x * x)); // 2nd Newton iteration
    return 1 / x;
}

static int svm_(fp_t alpha, fp_t beta, fp_t *ta, fp_t *tb, fp_t *tc)
{
    uint8_t sector = 0;
    if(beta >= 0) {
        if(alpha >= 0) {
            if(alpha < beta * QFOC_ONE_BY_SQRT3_) {
                sector = 2;
            } else {
                sector = 1;
            }
        } else {
            if(alpha < -beta * QFOC_ONE_BY_SQRT3_) {
                sector = 3;
            } else {
                sector = 2;
            }
        }
    } else {
        if(alpha >= 0) {
            if(alpha < -beta * QFOC_ONE_BY_SQRT3_) {
                sector = 5;
            } else {
                sector = 6;
            }
        } else {
            if(alpha < beta * QFOC_ONE_BY_SQRT3_) {
                sector = 4;
            } else {
                sector = 5;
            }
        }
    }
    fp_t t1 = 0, t2 = 0;
    switch(sector) {
    case 1:
        t1 = alpha - QFOC_ONE_BY_SQRT3_ * beta;
        t2 = QFOC_TWO_BY_SQRT3_ * beta;
        *ta = (1 - t1 - t2) * 0.5f;
        *tb = *ta + t1;
        *tc = *tb + t2;
        break;
    case 2:
        t1 = alpha + QFOC_ONE_BY_SQRT3_ * beta;
        t2 = -alpha + QFOC_ONE_BY_SQRT3_ * beta;
        *tb = (1 - t1 - t2) * 0.5f;
        *ta = *tb + t2;
        *tc = *ta + t1;
        break;
    case 3:
        t1 = QFOC_TWO_BY_SQRT3_ * beta;
        t2 = -alpha - QFOC_ONE_BY_SQRT3_ * beta;
        *tb = (1 - t1 - t2) * 0.5f;
        *tc = *tb + t1;
        *ta = *tc + t2;
        break;
    case 4:
        t1 = -alpha + QFOC_ONE_BY_SQRT3_ * beta;
        t2 = -QFOC_TWO_BY_SQRT3_ * beta;
        *tc = (1 - t1 - t2) * 0.5f;
        *tb = *tc + t2;
        *ta = *tb + t1;
        break;
    case 5:
        t1 = -alpha - QFOC_ONE_BY_SQRT3_ * beta;
        t2 = alpha - QFOC_ONE_BY_SQRT3_ * beta;
        *tc = (1 - t1 - t2) * 0.5f;
        *ta = *tc + t1;
        *tb = *ta + t2;
        break;
    case 6:
        t1 = -QFOC_TWO_BY_SQRT3_ * beta;
        t2 = alpha + QFOC_ONE_BY_SQRT3_ * beta;
        *ta = (1 - t1 - t2) * 0.5f;
        *tc = *ta + t2;
        *tb = *tc + t1;
        break;
    default:
        *ta = 0;
        *tb = 0;
        *tc = 0;
        return -1;
    }
    return sector;
}

/* Clarke/Park transforms, amplitude invariant (alpha-beta gain is 2/3) */
static inline void clarke_transform_(fp_t a, fp_t b, fp_t c, fp_t *alpha, fp_t *beta)
{
    *alpha = (a - 0.5f * (b + c)) * QFOC_2_BY_3_;
    *beta = QFOC_SQRT3_BY_2_ * (b - c) * QFOC_2_BY_3_;
}

static inline void park_transform_(fp_t alpha, fp_t beta, fp_t edegree, fp_t *q, fp_t *d)
{
    *q = beta * cos_(edegree) - alpha * sin_(edegree);
    *d = alpha * cos_(edegree) + beta * sin_(edegree);
}

static inline void ipark_transform_(fp_t q, fp_t d, fp_t edegree, fp_t *alpha, fp_t *beta)
{
    *alpha = d * cos_(edegree) - q * sin_(edegree);
    *beta = d * sin_(edegree) + q * cos_(edegree);
}

/*
 * dq voltage -> duty cycle SVM.
 * The voltage is clamped into the vbus hexagon and scaled by sqrt(3)/2 so a
 * full-scale (vbus) command maps to the linear modulation range.
 * Returns the SVM sector (1..6), or -1 when the output cannot be driven.
 */
static int svm_calc_(fp_t vbus, fp_t vq, fp_t vd, fp_t edegree, fp_t *ta, fp_t *tb, fp_t *tc)
{
    if(vbus <= 0) {
        *ta = *tb = *tc = 0;
        return -1;
    }
    fp_t alpha, beta;
    vq = clamp_(vq, -vbus, vbus);
    vd = clamp_(vd, -vbus, vbus);
    ipark_transform_(QFOC_SQRT3_BY_2_ * (vq / vbus), QFOC_SQRT3_BY_2_ * (vd / vbus), edegree, &alpha, &beta);
    return svm_(alpha, beta, ta, tb, tc);
}

/* Clamp a duty cycle into [0, 1] and scale it into a PWM compare value */
static inline uint16_t duty2pwm_(fp_t duty, uint16_t pwm_max)
{
    return (uint16_t)(clamp_(duty, 0.0f, 1.0f) * pwm_max);
}

/* Write a zero PWM result both into the foc object and the output pointers */
static void pwm_zero_(QFoc *foc, uint16_t *pwma, uint16_t *pwmb, uint16_t *pwmc)
{
    foc->pwma = foc->pwmb = foc->pwmc = 0;
    *pwma = *pwmb = *pwmc = 0;
}

/* Run the SVM output stage of an already checked, enabled foc object */
static int foc_svm_(QFoc *foc, uint16_t *pwma, uint16_t *pwmb, uint16_t *pwmc)
{
    fp_t ta, tb, tc;
    int sector = svm_calc_(foc->vbus, foc->vq, foc->vd, foc->edegree, &ta, &tb, &tc);

    if(sector < 0) {
        pwm_zero_(foc, pwma, pwmb, pwmc);
        return -1;
    }
    foc->sector = (uint8_t)sector;
    foc->pwma = duty2pwm_(ta, foc->pwm_max);
    foc->pwmb = duty2pwm_(tb, foc->pwm_max);
    foc->pwmc = duty2pwm_(tc, foc->pwm_max);
    *pwma = foc->pwma;
    *pwmb = foc->pwmb;
    *pwmc = foc->pwmc;
    return 0;
}

/* All motor parameters must be valid before FOC can run */
static int motor_param_check_(const QFocMotor *motor)
{
    if(motor->gear_ratio <= 0 || motor->poles_pairs < 1 || motor->rated_current <= 0 || motor->rated_voltage <= 0 ||
       motor->kt <= 0) {
        return -1;
    }
    return 0;
}

int qfoc_init(QFoc *foc,
              QFocMotor *motor,
              uint32_t samptime,
              uint16_t pwm_max,
              fp_t vbus_max,
              fp_t cc_max,
              fp_t power_max,
              fp_t phase_cur_max,
              fp_t vel_max,
              fp_t pos_max,
              fp_t pos_min)
{
    if(!foc || !motor) {
        return -1;
    }
    memset_(foc, 0, sizeof(QFoc));
    foc->motor = motor;
    foc->samp_time = (samptime > 0) ? samptime : 1;
    foc->pwm_max = pwm_max;
    foc->vbus_max = vbus_max;
    foc->cc_max = cc_max;
    foc->power_max = power_max;
    foc->vel_max = vel_max;
    foc->pos_max = pos_max;
    foc->pos_min = pos_min;

    if(motor_param_check_(motor) != 0) {
        foc->status = QFOC_STATUS_ERROR;
        foc->err = QFOC_ERR_MOTOR_PARAM;
        return -1;
    }
    if(phase_cur_max <= 0) {
        foc->phase_cur_max = 0;
        foc->status = QFOC_STATUS_ERROR;
        foc->err = QFOC_ERR_IMAX_NOT_SET;
        return -1;
    }
    foc->phase_cur_max = phase_cur_max;
    return 0;
}

int qfoc_controller_set(QFoc *foc, QFocController iloop, QFocController vloop, QFocController ploop)
{
    if(!foc) {
        return -1;
    }
    foc->iloopc = iloop;
    foc->vloopc = vloop;
    foc->ploopc = ploop;
    return 0;
}

int qfoc_ena(QFoc *foc, QFocEnable ena)
{
    if(!foc) {
        return -1;
    }
    if(ena == QFOC_ENABLE) {
        foc->iqref = 0;
        foc->idref = 0;
        foc->vref = 0;
        foc->pref = foc->pos;
        foc->status = QFOC_STATUS_RUNNING;
        foc->err = QFOC_ERR_NONE;
    } else {
        foc->status = QFOC_STATUS_IDLE;
    }

    return 0;
}

int qfoc_vbus_update(QFoc *foc, fp_t vbus)
{
    if(!foc) {
        return -1;
    }
    if(vbus > foc->vbus_max) {
        foc->vbus = foc->vbus_max;
        foc->err = QFOC_ERR_OVBUS;
    } else {
        foc->vbus = vbus;
    }
    return 0;
}

int qfoc_iabc_update(QFoc *foc, fp_t ia, fp_t ib, fp_t ic)
{
    if(!foc) {
        return -1;
    }
    foc->ia = ia;
    foc->ib = ib;
    foc->ic = ic;

    if((abs_(ia) > foc->phase_cur_max) || (abs_(ib) > foc->phase_cur_max) || (abs_(ic) > foc->phase_cur_max)) {
        foc->err = QFOC_ERR_OIMAX;
        return -1;
    }

    /* abc -> alpha-beta -> dq, using the electrical angle of this sample */
    fp_t alpha, beta;
    clarke_transform_(ia, ib, ic, &alpha, &beta);
    park_transform_(alpha, beta, foc->edegree, &foc->iq, &foc->id);
    foc->ibus = sqrt_(foc->iq * foc->iq + foc->id * foc->id); /* phase current magnitude */

    /* Average the continuous current and the electrical power over samp_time samples */
    if(foc->samp_cnt++ >= foc->samp_time) {
        foc->cc = foc->cc_accum / foc->samp_time;
        foc->power = foc->power_accum / foc->samp_time;
        if((foc->cc_max != QFOC_NOLIMIT) && (foc->cc > foc->cc_max)) {
            foc->err = QFOC_ERR_OIMAX;
        }
        if((foc->power_max != QFOC_NOLIMIT) && (foc->power > foc->power_max)) {
            foc->err = QFOC_ERR_OPWR;
        }
        foc->samp_cnt = 0;
        foc->cc_accum = 0;
        foc->power_accum = 0;
    } else {
        foc->cc_accum += foc->ibus;
        foc->power_accum += 1.5f * (foc->vq * foc->iq + foc->vd * foc->id);
    }
    return 0;
}

int qfoc_vel_update(QFoc *foc, fp_t vel)
{
    if(!foc) {
        return -1;
    }
    foc->vel = vel;
    if((foc->vel_max != QFOC_NOLIMIT) && (abs_(vel) > foc->vel_max)) {
        foc->err = QFOC_ERR_OVMAX;
        return -1;
    }
    return 0;
}

int qfoc_epos_update(QFoc *foc, fp_t epos)
{
    if(!foc) {
        return -1;
    }
    if(!foc->motor || (foc->motor->gear_ratio <= 0)) {
        foc->status = QFOC_STATUS_ERROR;
        foc->err = QFOC_ERR_MOTOR_PARAM;
        return -1;
    }
    foc->epos = epos;
    foc->pos = epos / foc->motor->gear_ratio;
    foc->edegree = deg_norm_(epos * foc->motor->poles_pairs);

    if((foc->pos_max != QFOC_NOLIMIT) && (foc->pos > foc->pos_max)) {
        foc->err = QFOC_ERR_OPMAX;
        return -1;
    }
    if((foc->pos_min != QFOC_NOLIMIT) && (foc->pos < foc->pos_min)) {
        foc->err = QFOC_ERR_OPMIN;
        return -1;
    }
    return 0;
}

/* FOC controller reference input set */
int qfoc_vqd_set(QFoc *foc, fp_t vq, fp_t vd)
{
    if(!foc) {
        return -1;
    }
    foc->vq = clamp_(vq, -foc->vbus, foc->vbus);
    foc->vd = clamp_(vd, -foc->vbus, foc->vbus);
    return 0;
}

int qfoc_iref_set(QFoc *foc, fp_t iqref, fp_t idref)
{
    if(!foc) {
        return -1;
    }
    foc->iqref = clamp_(iqref, -foc->phase_cur_max, foc->phase_cur_max);
    foc->idref = clamp_(idref, -foc->phase_cur_max, foc->phase_cur_max);
    return 0;
}

int qfoc_vref_set(QFoc *foc, fp_t vref)
{
    if(!foc) {
        return -1;
    }
    if(foc->vel_max != QFOC_NOLIMIT) {
        foc->vref = clamp_(vref, -foc->vel_max, foc->vel_max);
    } else {
        foc->vref = vref;
    }
    return 0;
}

int qfoc_pref_set(QFoc *foc, fp_t pref)
{
    if(!foc) {
        return -1;
    }
    if((foc->pos_max != QFOC_NOLIMIT) && (pref > foc->pos_max)) {
        pref = foc->pos_max;
    }
    if((foc->pos_min != QFOC_NOLIMIT) && (pref < foc->pos_min)) {
        pref = foc->pos_min;
    }
    foc->pref = pref;
    return 0;
}

int qfoc_compel_exec(fp_t vbus,
                     fp_t vq,
                     fp_t vd,
                     fp_t edegree,
                     uint16_t pwm_max,
                     uint16_t *pwma,
                     uint16_t *pwmb,
                     uint16_t *pwmc)
{
    if(!pwma || !pwmb || !pwmc) {
        return -1;
    }
    fp_t ta, tb, tc;
    int sector = svm_calc_(vbus, vq, vd, edegree, &ta, &tb, &tc);

    if(sector < 0) {
        *pwma = *pwmb = *pwmc = 0;
        return -1;
    }
    *pwma = duty2pwm_(ta, pwm_max);
    *pwmb = duty2pwm_(tb, pwm_max);
    *pwmc = duty2pwm_(tc, pwm_max);
    return sector;
}

int qfoc_oloop_exec(QFoc *foc, uint16_t *pwma, uint16_t *pwmb, uint16_t *pwmc)
{
    if(!foc || !pwma || !pwmb || !pwmc) {
        return -1;
    }
    if(foc->status != QFOC_STATUS_RUNNING) {
        pwm_zero_(foc, pwma, pwmb, pwmc);
        return -1;
    }
    if(foc->err != QFOC_ERR_NONE) {
        foc->status = QFOC_STATUS_ERROR;
        pwm_zero_(foc, pwma, pwmb, pwmc);
        return -1;
    }
    return foc_svm_(foc, pwma, pwmb, pwmc);
}

/* FOC current loop control */
int qfoc_iloop_exec(QFoc *foc, uint16_t *pwma, uint16_t *pwmb, uint16_t *pwmc)
{
    if(!foc || !pwma || !pwmb || !pwmc || !foc->iloopc) {
        return -1;
    }
    if(foc->status != QFOC_STATUS_RUNNING) {
        pwm_zero_(foc, pwma, pwmb, pwmc);
        return -1;
    }
    if(foc->err != QFOC_ERR_NONE) {
        foc->status = QFOC_STATUS_ERROR;
        pwm_zero_(foc, pwma, pwmb, pwmc);
        return -1;
    }
    QFocOutput output = { 0 };
    QFocErrCode err = foc->iloopc(foc, &output);

    if(err != QFOC_ERR_NONE) {
        foc->status = QFOC_STATUS_ERROR;
        foc->err = err;
        pwm_zero_(foc, pwma, pwmb, pwmc);
        return -1;
    }
    /* Keep the dq voltage actually commanded (clamped), used for power monitor */
    foc->vq = clamp_(output.vq, -foc->vbus, foc->vbus);
    foc->vd = clamp_(output.vd, -foc->vbus, foc->vbus);
    return foc_svm_(foc, pwma, pwmb, pwmc);
}

/* FOC velocity loop: controller outputs either a current reference
 * (QFOC_OUT_TO_ILOOP) or a voltage reference (QFOC_OUT_TO_OLOOP) */
int qfoc_vloop_exec(QFoc *foc)
{
    if(!foc || !foc->vloopc) {
        return -1;
    }
    if(foc->status != QFOC_STATUS_RUNNING) {
        return -1;
    }
    QFocOutput output = { 0 };
    QFocErrCode err = foc->vloopc(foc, &output);

    if(err != QFOC_ERR_NONE) {
        foc->status = QFOC_STATUS_ERROR;
        foc->err = err;
        return -1;
    }
    if(output.to == QFOC_OUT_TO_ILOOP) {
        foc->iqref = output.iqref;
        foc->idref = output.idref;
    } else if(output.to == QFOC_OUT_TO_OLOOP) {
        foc->vq = clamp_(output.vq, -foc->vbus, foc->vbus);
        foc->vd = clamp_(output.vd, -foc->vbus, foc->vbus);
    } else {
        foc->status = QFOC_STATUS_ERROR;
        foc->err = QFOC_ERR_LOOP_OUTPUT;
        return -1;
    }
    return 0;
}

/* FOC position loop: controller can target the velocity loop, the current
 * loop or feed a voltage reference straight to the open-loop stage */
int qfoc_ploop_exec(QFoc *foc)
{
    if(!foc || !foc->ploopc) {
        return -1;
    }
    if(foc->status != QFOC_STATUS_RUNNING) {
        return -1;
    }
    QFocOutput output = { 0 };
    QFocErrCode err = foc->ploopc(foc, &output);

    if(err != QFOC_ERR_NONE) {
        foc->status = QFOC_STATUS_ERROR;
        foc->err = err;
        return -1;
    }
    if(output.to == QFOC_OUT_TO_VLOOP) {
        foc->vref = output.vref;
    } else if(output.to == QFOC_OUT_TO_ILOOP) {
        foc->iqref = output.iqref;
        foc->idref = output.idref;
    } else if(output.to == QFOC_OUT_TO_OLOOP) {
        foc->vq = clamp_(output.vq, -foc->vbus, foc->vbus);
        foc->vd = clamp_(output.vd, -foc->vbus, foc->vbus);
    } else {
        foc->status = QFOC_STATUS_ERROR;
        foc->err = QFOC_ERR_LOOP_OUTPUT;
        return -1;
    }
    return 0;
}

int qfoc_axis_align(QFoc *foc, fp_t vdmax, fp_t pref, uint16_t *pwma, uint16_t *pwmb, uint16_t *pwmc)
{
    if(!foc || !foc->motor || !pwma || !pwmb || !pwmc) {
        return -1;
    }
    fp_t ta, tb, tc;
    fp_t edegree = deg_norm_(pref * foc->motor->poles_pairs);
    int sector = svm_calc_(foc->vbus, 0, vdmax, edegree, &ta, &tb, &tc);

    if(sector < 0) {
        *pwma = *pwmb = *pwmc = 0;
        return -1;
    }
    foc->sector = (uint8_t)sector;
    *pwma = duty2pwm_(ta, foc->pwm_max);
    *pwmb = duty2pwm_(tb, foc->pwm_max);
    *pwmc = duty2pwm_(tc, foc->pwm_max);
    return 0;
}
