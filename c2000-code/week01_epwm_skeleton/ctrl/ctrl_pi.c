/**
 * @file    ctrl_pi.c
 * @brief   纯 ANSI C99 数字 PI 控制器与斜坡发生器实现
 */

#include "ctrl_pi.h"
#include <stddef.h>

static float clamp_f(float val, float min_val, float max_val)
{
    if (val > max_val) {
        return max_val;
    }
    if (val < min_val) {
        return min_val;
    }
    return val;
}

void Ctrl_PI_Init(Ctrl_PI_t *pi, float kp, float ki, float ts,
                  float out_min, float out_max)
{
    if (pi == NULL) {
        return;
    }
    pi->kp       = kp;
    pi->ki_ts    = ki * ts;
    pi->out_min  = out_min;
    pi->out_max  = out_max;
    Ctrl_PI_Reset(pi);
}

void Ctrl_PI_Reset(Ctrl_PI_t *pi)
{
    if (pi == NULL) {
        return;
    }
    pi->integ    = 0.0f;
    pi->prev_err = 0.0f;
    pi->out      = 0.0f;
}

float Ctrl_PI_RunTustin(Ctrl_PI_t *pi, float err)
{
    float delta_i;
    float integ_cand;
    float raw_out;
    float clamped;

    if (pi == NULL) {
        return 0.0f;
    }

    /* Tustin 双线性变换对应梯形积分：I[k] = I[k-1] + 0.5*Ki*Ts*(e[k] + e[k-1]) */
    delta_i    = 0.5f * pi->ki_ts * (err + pi->prev_err);
    integ_cand = pi->integ + delta_i;
    raw_out    = pi->kp * err + integ_cand;
    clamped    = clamp_f(raw_out, pi->out_min, pi->out_max);

    /* 条件积分抗饱和 (Conditional Integration Anti-Windup):
     * 仅在未饱和，或积分增量有利于退出饱和时才更新积分器状态 */
    if ((raw_out >= pi->out_min && raw_out <= pi->out_max) ||
        (raw_out > pi->out_max && delta_i < 0.0f) ||
        (raw_out < pi->out_min && delta_i > 0.0f)) {
        pi->integ = integ_cand;
    }

    pi->prev_err = err;
    pi->out      = clamped;
    return clamped;
}

float Ctrl_PI_RunBackwardEuler(Ctrl_PI_t *pi, float err)
{
    float delta_i;
    float integ_cand;
    float raw_out;
    float clamped;

    if (pi == NULL) {
        return 0.0f;
    }

    /* 后向欧拉矩形积分：I[k] = I[k-1] + Ki*Ts*e[k] */
    delta_i    = pi->ki_ts * err;
    integ_cand = pi->integ + delta_i;
    raw_out    = pi->kp * err + integ_cand;
    clamped    = clamp_f(raw_out, pi->out_min, pi->out_max);

    if ((raw_out >= pi->out_min && raw_out <= pi->out_max) ||
        (raw_out > pi->out_max && delta_i < 0.0f) ||
        (raw_out < pi->out_min && delta_i > 0.0f)) {
        pi->integ = integ_cand;
    }

    pi->prev_err = err;
    pi->out      = clamped;
    return clamped;
}

void Ctrl_Ramp_Init(Ctrl_Ramp_t *ramp, float initial_val,
                    float slew_rate_per_s, float ts)
{
    if (ramp == NULL) {
        return;
    }
    ramp->current = initial_val;
    ramp->target  = initial_val;
    ramp->step    = (slew_rate_per_s > 0.0f && ts > 0.0f) ? (slew_rate_per_s * ts) : 0.0f;
}

void Ctrl_Ramp_SetTarget(Ctrl_Ramp_t *ramp, float target)
{
    if (ramp == NULL) {
        return;
    }
    ramp->target = target;
}

void Ctrl_Ramp_Reset(Ctrl_Ramp_t *ramp, float val)
{
    if (ramp == NULL) {
        return;
    }
    ramp->current = val;
    ramp->target  = val;
}

float Ctrl_Ramp_Step(Ctrl_Ramp_t *ramp)
{
    float diff;

    if (ramp == NULL) {
        return 0.0f;
    }

    diff = ramp->target - ramp->current;
    if (ramp->step <= 0.0f) {
        ramp->current = ramp->target;
    } else if (diff > ramp->step) {
        ramp->current += ramp->step;
    } else if (diff < -ramp->step) {
        ramp->current -= ramp->step;
    } else {
        ramp->current = ramp->target;
    }

    return ramp->current;
}
