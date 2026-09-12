/**
 * Author: luoqi
 * Created Date: 2025-12-23 16:08:59
 * Last Modified: 2026-09-06 00:14:51
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2026 <*****>
 * Description:
 */

#include "qwave.h"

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

static inline fp_t fmodf_(fp_t x, fp_t y)
{
    if(y == 0) {
        return NAN;
    }

    fp_t abs_y = y < 0 ? -y : y;
    fp_t sign_x = x < 0 ? -1 : 1;
    fp_t abs_x = x < 0 ? -x : x;

    fp_t div = abs_x / abs_y;
    fp_t int_part = div >= 0 ? (fp_t)((int)div) : -(fp_t)((int)-div);

    fp_t result = abs_x - (int_part * abs_y);

    return sign_x * result;
}

static fp_t sin_(fp_t deg)
{
    deg = fmodf_(deg, 360);

    int sign = 1;
    // Use the periodic symmetry of sin
    if(deg > 180) {
        deg -= 180;
        sign = -1;
    }
    if(deg > 90) {
        deg = 180 - deg;
    }

    // Calculate the lookup table index and interpolation factor
    int index = (int)deg; // 1° resolution
    if(index >= 90) {
        return sign * fast_sin_table_[90];
    }
    fp_t fraction = deg - index;

    fp_t sin_val = fast_sin_table_[index] * (1 - fraction) + fast_sin_table_[index + 1] * fraction;
    return sign * sin_val;
}

static inline fp_t gen_sin_(QWaveGen *gen)
{
    fp_t x = (gen->t * 360) * gen->frq;
    gen->output = sin_(x) + gen->bias;
    return gen->output;
}

static inline fp_t _gen_tri(QWaveGen *gen)
{
    fp_t norm = gen->t * gen->frq;

    if(norm < 0.25) {
        gen->output = 4 * norm;
    } else if(norm < 0.75) {
        gen->output = 2 - 4 * norm;
    } else {
        gen->output = 4 * norm - 4;
    }
    gen->output += gen->bias;
    return gen->output;
}

static inline fp_t gen_saw_(QWaveGen *gen)
{
    gen->output = gen->t * gen->frq;
    gen->output += gen->bias;
    return gen->output;
}

static inline fp_t gen_antsaw_(QWaveGen *gen)
{
    gen->output = -(gen->t * gen->frq);
    gen->output += gen->bias;
    return gen->output;
}

static inline fp_t gen_sqr_(QWaveGen *gen)
{
    // Square wave: first half period: +1; second half: -1.
    if(gen->t < gen->half_period) {
        gen->output = 1;
    } else {
        gen->output = -1;
    }
    gen->output += gen->bias;
    return gen->output;
}

static inline fp_t gen_noise_(QWaveGen *gen)
{
    uint32_t x = gen->prng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    gen->prng_state = x;
    // Map x (0 ~ 0xffffffffu) to [-1, 1]
    gen->output = ((fp_t)x / (fp_t)0xffffffffu) * 2 - 1 + gen->bias;
    return gen->output;
}

int qwave_init(QWaveGen *gen, QWaveType type, fp_t fs, fp_t frq, fp_t bias, uint32_t seed)
{
    if(!gen || fs <= 0 || frq <= 0) {
        return -1;
    }

    gen->type = type;
    gen->bias = bias;
    gen->fs = fs;
    gen->frq = frq;
    gen->period = 1.0 / frq;
    gen->half_period = gen->period * 0.5;
    gen->ts = 1.0 / fs;
    gen->output = 0;
    gen->amp = 0.0;
    gen->t = 0;
    gen->seed = seed;
    gen->prng_state = (seed == 0) ? 2463534242UL : seed;

    return 0;
}

int qwave_signal_set(QWaveGen *gen, QWaveType type)
{
    if(!gen) {
        return -1;
    }
    gen->type = type;
    gen->t = 0;
    gen->output = 0;
    return 0;
}

static inline fp_t _qwave_out(QWaveGen *gen)
{
    if(!gen) {
        return 0;
    }
    switch(gen->type) {
    case QWAVE_TYPE_SINE:
        return gen_sin_(gen);
    case QWAVE_TYPE_TRIANGLE:
        return _gen_tri(gen);
    case QWAVE_TYPE_SAWTOOTH:
        return gen_saw_(gen);
    case QWAVE_TYPE_ANTSAWTOOTH:
        return gen_antsaw_(gen);
    case QWAVE_TYPE_SQUARE:
        return gen_sqr_(gen);
    case QWAVE_TYPE_NOISE:
        return gen_noise_(gen);
    default:
        return 0;
    }
}

fp_t qwave_output(QWaveGen *gen)
{
    if(!gen) {
        return 0;
    }

    fp_t out = _qwave_out(gen) * gen->amp;

    gen->t += gen->ts;
    gen->t = fmodf_(gen->t, gen->period);
    return out;
}

int qwave_bias_set(QWaveGen *gen, fp_t bias)
{
    if(!gen) {
        return -1;
    }
    gen->bias = bias;
    return 0;
}

int qwave_fs_set(QWaveGen *gen, fp_t fs)
{
    if(!gen || fs <= 0) {
        return -1;
    }
    gen->fs = fs;
    gen->ts = 1.0 / fs;
    return 0;
}

int qwave_frq_set(QWaveGen *gen, fp_t frq)
{
    if(!gen || frq <= 0) {
        return -1;
    }
    gen->frq = frq;
    gen->period = 1.0 / frq;
    gen->half_period = gen->period * 0.5;
    return 0;
}

int qwave_amp_set(QWaveGen *gen, fp_t amp)
{
    if(!gen || amp < 0) {
        return -1;
    }
    gen->amp = amp;
    return 0;
}

int qwave_reset(QWaveGen *gen)
{
    if(!gen) {
        return -1;
    }
    gen->t = 0;
    gen->output = 0;
    return 0;
}
