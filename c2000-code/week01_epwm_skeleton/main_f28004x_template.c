/**
 * @file    main_f28004x_template.c
 * @brief   第 1 周 · 第 1 步 TI CCS 工程主文件模板（LAUNCHXL-F280049C）
 *
 * 使用说明：
 *   1. 在 CCS 中导入 C2000Ware 的 empty_driverlib_project (F28004x)；
 *   2. 将 ctrl/、app/、hal/ 与本文件加入工程（tests/ 文件夹不要加入 CCS 编译）；
 *   3. 第 1 步无功率板调试时保持 WEEK1_OPEN_LOOP_EPWM_TEST = 1，直接插 USB 用示波器
 *      探头测 GPIO0 (EPWM1A) 与 GPIO1 (EPWM1B)，确认 20 kHz 波形、500 ns 死区，
 *      然后用杜邦线把 GPIO12 短接到 GND，观察示波器立即硬件封波（拉低）。
 */

#include "driverlib.h"
#include "device.h"

#include "hal/hal_epwm_f28004x.h"
#include "app/app_sm.h"

/* =========================================================================
 * 调试模式开关：
 *   1 -> 第 1 周开环验证模式（固定 D=0.50 发波 + 验证死区与 GPIO12 TZ1 封波）
 *   0 -> 第 2 周以后接通 ADC 中断闭环模式（需配合 ePWM->ADC SOCA ISR）
 * ========================================================================= */
#define WEEK1_OPEN_LOOP_EPWM_TEST    (1)

/* 全局变换器状态机实例（CCS Watch Window 中可直接观测 g_converter） */
static App_Converter_t g_converter;

void main(void)
{
    /* 1. 初始化系统时钟、PLL 与外设时钟（C2000Ware 标准流程） */
    Device_init();
    Device_initGPIO();

    /* 2. 初始化 PIE 中断向量表 */
    Interrupt_initModule();
    Interrupt_initVectorTable();

    /* 3. 初始化应用状态机（默认目标 24.0V，处于 IDLE 态） */
    App_Init(&g_converter, APP_DEFAULT_VREF_TARGET);

    /* 4. 初始化 EPWM1（20 kHz 互补 + 500 ns 死区 + GPIO12/TZ1 保护，默认封波） */
    HAL_EPWM_Init();

#if WEEK1_OPEN_LOOP_EPWM_TEST
    /* 第 1 周纯发波测试：设定 50% 占空比，先确认无硬件 TZ 触发再解锁发波 */
    HAL_EPWM_SetDuty(0.50f);

    /* 若 GPIO12 未被外部拉低（未处于故障状态），清除上电默认 OST 允许发波 */
    if (GPIO_readPin(12U) != 0U) {
        HAL_EPWM_EnableOutput();
    }
#endif

    /* 5. 使能全局中断（第 2 周开启 ADC EOC 中断后将由 ISR 驱动 App_StepIsr） */
    EINT;
    ERTM;

    while (1) {
#if WEEK1_OPEN_LOOP_EPWM_TEST
        /* 后台轮询观察 TZ 封波锁存状态：
         * 用杜邦线短接 GPIO12 到 GND，EPWM1A/B 会在数十纳秒内纯硬件拉低锁存；
         * 拔掉短接线后，在 CCS Watch Window 手动观察 HAL_EPWM_IsTripped() 仍为 true（锁存保护），
         * 只有人工清除或复位后才会恢复输出，绝对防止打嗝炸管！ */
        volatile bool tripped = HAL_EPWM_IsTripped();
        (void)tripped;
        DEVICE_DELAY_US(10000U);
#else
        /* 第 2 周以后：后台主循环仅处理慢速通信（VOFA+ 串口上报、按键/指令启停），
         * 高频闭环控制 App_StepIsr() 在 20 kHz ADC 中断中运行。 */
        if (HAL_EPWM_IsTripped()) {
            App_StepIsr(&g_converter, g_converter.v_meas, g_converter.i_meas, true);
        }
#endif
    }
}

#if !WEEK1_OPEN_LOOP_EPWM_TEST
/**
 * @brief 【第 2 周预留】20 kHz ADC EOC 中断服务函数示例骨架
 * @note  下周打通 ADC 后，将此函数注册到 INT_ADCA1 中断向量
 */
__interrupt void adcA1ISR(void)
{
    float v_meas = 0.0f; /* TODO(Week2): 读取 ADC 结果寄存器并做零偏/标定换算 */
    float i_meas = 0.0f;
    bool  hw_tz  = HAL_EPWM_IsTripped();

    App_StepIsr(&g_converter, v_meas, i_meas, hw_tz);

    if (g_converter.pwm_enable && !hw_tz) {
        HAL_EPWM_SetDuty(g_converter.duty_cmd);
    } else {
        HAL_EPWM_ForceTrip();
    }

    ADC_clearInterruptStatus(ADCA_BASE, ADC_INT_NUMBER1);
    Interrupt_clearACKGroup(INTERRUPT_ACK_GROUP1);
}
#endif
