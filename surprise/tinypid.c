/**
 * Author: luoqi
 * Created Date: 2026-06-02 21:25:27
 * Last Modified: 2026-09-04 23:28:16
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include "tinypid.h"

int pid_init(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd, fp_t alpha, fp_t olim)
{
    if(!pid || (kp < 0) || (ki < 0) || (kd < 0) || (olim < 0) || (alpha <= 0) || (alpha > 1)) {
        return -1;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->alpha = alpha;
    pid->olim = olim;
    pid->y_k1 = 0;
    pid->e_k1 = 0;
    pid->d_k1 = 0;
    return 0;
}

int pid_gain_set(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd)
{
    if(!pid || (kp < 0) || (ki < 0) || (kd < 0)) {
        return -1;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    return 0;
}

int pid_alpha_set(TinyPid *pid, fp_t alpha)
{
    if(!pid || (alpha <= 0) || (alpha > 1)) {
        return -1;
    }
    pid->alpha = alpha;
    return 0;
}

fp_t pid_calc(TinyPid *pid, fp_t err)
{
    if(!pid) {
        return 0.0f;
    }
    fp_t raw_d = pid->kd * (err - pid->e_k1);
    fp_t d_k = pid->d_k1 + pid->alpha * (raw_d - pid->d_k1);
    fp_t delta_k = pid->kp * (err - pid->e_k1) + pid->ki * 0.5f * (err + pid->e_k1) + (d_k - pid->d_k1);

    fp_t y = pid->y_k1 + delta_k;
    pid->e_k1 = err;
    pid->d_k1 = d_k;

    if(pid->olim > 0.0f) {
        y = y > pid->olim ? pid->olim : y < -pid->olim ? -pid->olim : y;
    }

    pid->y_k1 = y;

    return y;
}

int pid_reset(TinyPid *pid)
{
    if(!pid) {
        return -1;
    }
    pid->y_k1 = 0;
    pid->e_k1 = 0;
    pid->d_k1 = 0;
    return 0;
}
