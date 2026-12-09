/**
 * @file    test_host_sim.c
 * @brief   PC 端单元测试与 20 kHz 离散闭环仿真（直接验证 C2000 算法层与状态机层）
 *
 * 编译运行方式：
 *   gcc -Wall -Wextra -Werror -std=c99 -I c2000-code/week01_epwm_skeleton \
 *     c2000-code/week01_epwm_skeleton/ctrl/ctrl_pi.c \
 *     c2000-code/week01_epwm_skeleton/app/app_sm.c \
 *     c2000-code/week01_epwm_skeleton/tests/test_host_sim.c \
 *     -lm -o /tmp/test_host_sim && /tmp/test_host_sim
 */

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "ctrl/ctrl_pi.h"
#include "app/app_sm.h"

#define TEST_ASSERT(cond, msg)                                                \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, (msg)); \
            return 1;                                                         \
        }                                                                     \
    } while (0)

/**
 * @brief 测试 1：48V->24V Buck 闭环仿真（15ms 软启动 + 30ms 突加满载 + 50ms 突卸半载）
 *        完全对齐 simulink/01_bidirectional_buck_boost/params_buck_boost.m 物理参数与 1 拍延迟模型
 */
static int test_closed_loop_simulation(void)
{
    const float Vin = 48.0f;
    const float L   = 470.0e-6f;
    const float rL  = 0.05f;
    const float C   = 680.0e-6f;
    const float rC  = 0.025f;
    const float Ts  = CTRL_TS;
    const int   sub_steps = 20;
    const float dt_sub    = Ts / (float)sub_steps;
    const int   total_steps = (int)(0.065f / Ts + 0.5f); /* 65 ms = 1300 steps */

    App_Converter_t conv;
    float iL = 0.0f;
    float vC = 0.0f;
    float d_applied = 0.0f;
    float d_next    = 0.0f;

    float softstart_peak = 0.0f;
    float step_load_dip  = 999.0f;
    float unload_peak    = 0.0f;
    float v_after_step_recovery = 0.0f;
    float v_out_final    = 0.0f;
    float iL_final       = 0.0f;

    App_Init(&conv, 24.0f);
    TEST_ASSERT(conv.state == APP_STATE_IDLE, "Init should enter IDLE state");
    TEST_ASSERT(conv.pwm_enable == false, "Init must disable PWM");

    TEST_ASSERT(App_StartCmd(&conv) == true, "StartCmd should succeed from IDLE");
    TEST_ASSERT(conv.state == APP_STATE_SOFT_START, "StartCmd should enter SOFT_START");

    for (int k = 0; k < total_steps; k++) {
        float t = (float)k * Ts;
        float Rload = (t >= 0.030f && t < 0.050f) ? 4.8f : 9.6f;

        /* 周期起点采样 */
        float v_meas = (vC * Rload + iL * Rload * rC) / (Rload + rC);
        float i_meas = iL;

        /* 本周期实际施加的占空比来自上一周期 ISR 计算（1 拍计算延时） */
        d_applied = d_next;

        /* 调用真实的 C2000 状态机与双闭环控制器 */
        App_StepIsr(&conv, v_meas, i_meas, false);
        TEST_ASSERT(conv.pwm_enable == true, "PWM should remain enabled in normal run");
        d_next = conv.duty_cmd;

        /* 用平均模型子步长推演物理电路 */
        for (int m = 0; m < sub_steps; m++) {
            float v_out = (vC * Rload + iL * Rload * rC) / (Rload + rC);
            float di    = (d_applied * Vin - v_out - rL * iL) / L;
            float dv    = (iL - v_out / Rload) / C;
            iL += di * dt_sub;
            vC += dv * dt_sub;
        }

        float v_out = (vC * Rload + iL * Rload * rC) / (Rload + rC);
        if (t >= 0.015f && t < 0.030f && v_out > softstart_peak) {
            softstart_peak = v_out;
        }
        if (t >= 0.030f && t < 0.050f && v_out < step_load_dip) {
            step_load_dip = v_out;
        }
        if (fabsf(t - 0.040f) < 0.5f * Ts) {
            v_after_step_recovery = v_out; /* 突加负载 10ms 后恢复情况 */
        }
        if (t >= 0.050f && t < 0.065f && v_out > unload_peak) {
            unload_peak = v_out;
        }
        v_out_final = v_out;
        iL_final    = iL;
    }

    printf("[INFO] Closed-loop Sim: final Vout=%.4f V, iL=%.4f A, duty=%.4f\n",
           v_out_final, iL_final, d_applied);
    printf("[INFO]   Soft-start peak = %.3f V, Load-step dip = %.3f V (10ms rec = %.3f V), Unload peak = %.3f V\n",
           softstart_peak, step_load_dip, v_after_step_recovery, unload_peak);

    TEST_ASSERT(conv.state == APP_STATE_RUN, "State must transition to RUN after soft-start");
    TEST_ASSERT(fabsf(v_out_final - 24.0f) < 0.05f, "Steady-state Vout must converge to 24.0 +/- 0.05 V");
    TEST_ASSERT(fabsf(iL_final - 2.5f) < 0.05f, "Steady-state iL must converge to 2.5 +/- 0.05 A");
    TEST_ASSERT((softstart_peak - 24.0f) < 1.0f, "Soft-start overshoot must be < 1.0 V");
    TEST_ASSERT((24.0f - step_load_dip) < 2.0f, "50%->100% load step dip must be < 2.0 V");
    TEST_ASSERT(fabsf(v_after_step_recovery - 24.0f) < 0.1f, "Output must recover within 24.0 +/- 0.1 V in 10 ms");

    printf("[PASS] test_closed_loop_simulation\n");
    return 0;
}

/**
 * @brief 测试 2：OVP / OCP / 硬件 TZ1 故障保护锁存与安全复位逻辑
 */
static int test_fault_protection_and_recovery(void)
{
    App_Converter_t conv;

    /* 2.1 测试过压保护 OVP */
    App_Init(&conv, 24.0f);
    TEST_ASSERT(App_StartCmd(&conv), "StartCmd failed");
    App_StepIsr(&conv, 24.0f, 2.0f, false);
    TEST_ASSERT(conv.pwm_enable == true, "Should run normally before fault");

    App_StepIsr(&conv, 32.0f, 2.0f, false); /* 注入 OVP = 32V (> 30V) */
    TEST_ASSERT(conv.state == APP_STATE_FAULT, "OVP must trigger FAULT state");
    TEST_ASSERT((conv.fault_flags & APP_FAULT_OVP) != 0U, "OVP flag must be latched");
    TEST_ASSERT(conv.pwm_enable == false && conv.duty_cmd == 0.0f, "OVP must disable PWM immediately");

    /* 故障未消失前不允许清故障，也不能再次启动 */
    TEST_ASSERT(App_StartCmd(&conv) == false, "Must not start while in FAULT");
    TEST_ASSERT(App_ClearFault(&conv, 31.0f, 1.0f, false) == false, "ClearFault must reject while V still high");
    TEST_ASSERT(App_ClearFault(&conv, 20.0f, 1.0f, false) == true, "ClearFault should succeed after recovery");
    TEST_ASSERT(conv.state == APP_STATE_IDLE && conv.fault_flags == APP_FAULT_NONE, "State should return to IDLE");

    /* 2.2 测试过流保护 OCP */
    TEST_ASSERT(App_StartCmd(&conv), "Restart after OVP clear failed");
    App_StepIsr(&conv, 24.0f, 12.0f, false); /* 注入 OCP = 12A (> 10A) */
    TEST_ASSERT(conv.state == APP_STATE_FAULT, "OCP must trigger FAULT state");
    TEST_ASSERT((conv.fault_flags & APP_FAULT_OCP) != 0U, "OCP flag must be latched");
    TEST_ASSERT(conv.pwm_enable == false && conv.duty_cmd == 0.0f, "OCP must disable PWM immediately");
    TEST_ASSERT(App_ClearFault(&conv, 10.0f, 0.0f, false) == true, "ClearFault should succeed after OCP clears");

    /* 2.3 测试硬件 TZ1 封波联动 */
    TEST_ASSERT(App_StartCmd(&conv), "Restart after OCP clear failed");
    App_StepIsr(&conv, 24.0f, 2.0f, true); /* 硬件 TZ 拉低 */
    TEST_ASSERT(conv.state == APP_STATE_FAULT, "HW TZ must trigger FAULT state");
    TEST_ASSERT((conv.fault_flags & APP_FAULT_HW_TZ) != 0U, "HW TZ flag must be latched");
    TEST_ASSERT(conv.pwm_enable == false && conv.duty_cmd == 0.0f, "HW TZ must clear duty_cmd and pwm_enable");
    TEST_ASSERT(App_ClearFault(&conv, 0.0f, 0.0f, true) == false, "ClearFault must reject while TZ pin still low");
    TEST_ASSERT(App_ClearFault(&conv, 0.0f, 0.0f, false) == true, "ClearFault should succeed once TZ pin released");

    printf("[PASS] test_fault_protection_and_recovery\n");
    return 0;
}

int main(void)
{
    if (test_closed_loop_simulation() != 0) {
        return 1;
    }
    if (test_fault_protection_and_recovery() != 0) {
        return 1;
    }
    printf("ALL HOST TESTS PASSED!\n");
    return 0;
}
