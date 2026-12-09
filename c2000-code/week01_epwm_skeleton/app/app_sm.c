/**
 * @file    app_sm.c
 * @brief   数字电源应用状态机与保护逻辑实现
 */

#include "app_sm.h"
#include <math.h>
#include <stddef.h>

static uint32_t detect_faults(const App_Converter_t *ctx, float v_meas,
                              float i_meas, bool hw_tz_active)
{
    uint32_t faults = APP_FAULT_NONE;

    if (v_meas >= ctx->v_ovp_limit) {
        faults |= APP_FAULT_OVP;
    }
    if (fabsf(i_meas) >= ctx->i_ocp_limit) {
        faults |= APP_FAULT_OCP;
    }
    if (hw_tz_active) {
        faults |= APP_FAULT_HW_TZ;
    }

    return faults;
}

static void enter_fault_state(App_Converter_t *ctx, uint32_t faults)
{
    ctx->fault_flags |= faults;
    ctx->state        = APP_STATE_FAULT;
    ctx->pwm_enable   = false;
    ctx->duty_cmd     = 0.0f;
    ctx->i_ref_cmd    = 0.0f;
    ctx->v_ref_active = 0.0f;
    Ctrl_PI_Reset(&ctx->pi_volt);
    Ctrl_PI_Reset(&ctx->pi_curr);
}

void App_Init(App_Converter_t *ctx, float v_ref_target)
{
    float slew_rate;

    if (ctx == NULL) {
        return;
    }

    ctx->state        = APP_STATE_INIT;
    ctx->fault_flags  = APP_FAULT_NONE;
    ctx->v_ref_target = (v_ref_target > 0.0f) ? v_ref_target : APP_DEFAULT_VREF_TARGET;
    ctx->v_ref_active = 0.0f;
    ctx->i_ref_cmd    = 0.0f;
    ctx->duty_cmd     = 0.0f;
    ctx->v_meas       = 0.0f;
    ctx->i_meas       = 0.0f;
    ctx->v_ovp_limit  = APP_DEFAULT_V_OVP;
    ctx->i_ocp_limit  = APP_DEFAULT_I_OCP;
    ctx->pwm_enable   = false;

    slew_rate = ctx->v_ref_target / APP_DEFAULT_SOFT_START_S;
    Ctrl_Ramp_Init(&ctx->v_ramp, 0.0f, slew_rate, CTRL_TS);

    Ctrl_PI_Init(&ctx->pi_volt, CTRL_V_KP, CTRL_V_KI, CTRL_TS,
                 CTRL_I_MIN, CTRL_I_MAX);
    Ctrl_PI_Init(&ctx->pi_curr, CTRL_I_KP, CTRL_I_KI, CTRL_TS,
                 CTRL_DUTY_MIN, CTRL_DUTY_MAX);

    /* 自检完成，进入待机态（默认仍保持封波，等待显式 Start） */
    ctx->state = APP_STATE_IDLE;
}

bool App_StartCmd(App_Converter_t *ctx)
{
    if (ctx == NULL) {
        return false;
    }
    if (ctx->state != APP_STATE_IDLE || ctx->fault_flags != APP_FAULT_NONE) {
        return false;
    }

    Ctrl_PI_Reset(&ctx->pi_volt);
    Ctrl_PI_Reset(&ctx->pi_curr);

    /* 从当前采样电压起步斜坡上升，避免软启动瞬间冲击电流 */
    Ctrl_Ramp_Reset(&ctx->v_ramp, (ctx->v_meas > 0.0f) ? ctx->v_meas : 0.0f);
    Ctrl_Ramp_SetTarget(&ctx->v_ramp, ctx->v_ref_target);

    ctx->v_ref_active = ctx->v_ramp.current;
    ctx->pwm_enable   = true;
    ctx->state        = APP_STATE_SOFT_START;
    return true;
}

void App_StopCmd(App_Converter_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    if (ctx->state == APP_STATE_FAULT) {
        return;
    }

    ctx->pwm_enable   = false;
    ctx->duty_cmd     = 0.0f;
    ctx->i_ref_cmd    = 0.0f;
    ctx->v_ref_active = 0.0f;
    Ctrl_PI_Reset(&ctx->pi_volt);
    Ctrl_PI_Reset(&ctx->pi_curr);
    Ctrl_Ramp_Reset(&ctx->v_ramp, 0.0f);
    ctx->state = APP_STATE_IDLE;
}

bool App_ClearFault(App_Converter_t *ctx, float v_meas, float i_meas, bool hw_tz_active)
{
    uint32_t active_faults;

    if (ctx == NULL) {
        return false;
    }

    active_faults = detect_faults(ctx, v_meas, i_meas, hw_tz_active);
    if (active_faults != APP_FAULT_NONE) {
        return false;
    }

    ctx->fault_flags  = APP_FAULT_NONE;
    ctx->pwm_enable   = false;
    ctx->duty_cmd     = 0.0f;
    ctx->i_ref_cmd    = 0.0f;
    ctx->v_ref_active = 0.0f;
    Ctrl_PI_Reset(&ctx->pi_volt);
    Ctrl_PI_Reset(&ctx->pi_curr);
    Ctrl_Ramp_Reset(&ctx->v_ramp, 0.0f);
    ctx->state = APP_STATE_IDLE;
    return true;
}

void App_StepIsr(App_Converter_t *ctx, float v_meas, float i_meas, bool hw_tz_active)
{
    uint32_t faults;
    float    err_v;
    float    err_i;

    if (ctx == NULL) {
        return;
    }

    ctx->v_meas = v_meas;
    ctx->i_meas = i_meas;

    /* 1. 最高优先级：安全与故障检测（运行与待机态均监测硬件 TZ 和 OVP/OCP） */
    faults = detect_faults(ctx, v_meas, i_meas, hw_tz_active);
    if (faults != APP_FAULT_NONE) {
        enter_fault_state(ctx, faults);
        return;
    }

    /* 2. 状态机推进 */
    switch (ctx->state) {
    case APP_STATE_INIT:
    case APP_STATE_IDLE:
    case APP_STATE_FAULT:
        ctx->pwm_enable   = false;
        ctx->duty_cmd     = 0.0f;
        ctx->i_ref_cmd    = 0.0f;
        ctx->v_ref_active = 0.0f;
        break;

    case APP_STATE_SOFT_START:
        ctx->v_ref_active = Ctrl_Ramp_Step(&ctx->v_ramp);
        if (fabsf(ctx->v_ramp.target - ctx->v_ramp.current) <= 1.0e-4f) {
            ctx->v_ref_active = ctx->v_ref_target;
            ctx->state        = APP_STATE_RUN;
        }
        /* fall through 执行双闭环计算 */
        /* FALLTHROUGH */

    case APP_STATE_RUN:
        if (ctx->state == APP_STATE_RUN) {
            ctx->v_ref_active = ctx->v_ref_target;
        }
        ctx->pwm_enable = true;

        /* 电压外环 PI -> 输出电感电流指令 i_ref_cmd */
        err_v          = ctx->v_ref_active - v_meas;
        ctx->i_ref_cmd = Ctrl_PI_RunTustin(&ctx->pi_volt, err_v);

        /* 电流内环 PI -> 输出占空比指令 duty_cmd */
        err_i         = ctx->i_ref_cmd - i_meas;
        ctx->duty_cmd = Ctrl_PI_RunTustin(&ctx->pi_curr, err_i);
        break;

    default:
        enter_fault_state(ctx, APP_FAULT_HW_TZ);
        break;
    }
}
