/**
 * @file    hal_epwm_f28004x.c
 * @brief   TI C2000 F28004x ePWM + Dead-Band + Trip Zone (TZ1) DriverLib 实现
 * @note    本文件仅在 TI CCS 工程中编译（需链接 C2000Ware driverlib.lib 与 device.h）
 */

#include "hal_epwm_f28004x.h"
#include "driverlib.h"
#include "device.h"

static void hal_epwm_init_gpio(void)
{
    /* 1. 配置 GPIO0 -> EPWM1A, GPIO1 -> EPWM1B */
    GPIO_setPadConfig(0U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_0_EPWM1_A);

    GPIO_setPadConfig(1U, GPIO_PIN_TYPE_STD);
    GPIO_setPinConfig(GPIO_1_EPWM1_B);

    /* 2. 配置 GPIO12 作为外部硬件故障封波输入 (低电平有效，启用内部上拉) */
    GPIO_setPadConfig(12U, GPIO_PIN_TYPE_PULLUP);
    GPIO_setPinConfig(GPIO_12_GPIO12);
    GPIO_setDirectionMode(12U, GPIO_DIR_MODE_IN);
    GPIO_setQualificationMode(12U, GPIO_QUAL_3SAMPLE);

    /* 通过 Input X-BAR 将 GPIO12 映射到 INPUT1（即 EPWM 的 TZ1 信号源）
     * 【版本提示】：
     *   - 新版 C2000Ware (>=4.x) API 原型为：XBAR_setInputPin(INPUTXBAR_BASE, XBAR_INPUT1, 12U);
     *   - 旧版 C2000Ware (<=3.x) API 原型为：XBAR_setInputPin(XBAR_INPUT1, 12U);
     *   推荐在 CCS 中同时配合 SysConfig 图形界面生成 board.c，可自动适配当前 SDK 版本！
     */
    XBAR_setInputPin(INPUTXBAR_BASE, XBAR_INPUT1, 12U);
}

void HAL_EPWM_Init(void)
{
    /* 关键：配置多模块 PWM 同步时基前，必须先关闭 TBCLKSYNC */
    SysCtl_disablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);

    hal_epwm_init_gpio();

    /* ---------------------------------------------------------------------
     * 1. 时基子模块 (Time-Base, TB)：Up-Down 对称计数，20 kHz
     * --------------------------------------------------------------------- */
    EPWM_setClockPrescaler(EPWM1_BASE,
                           EPWM_CLOCK_DIVIDER_1,
                           EPWM_HSCLOCK_DIVIDER_1);
    EPWM_setTimeBasePeriod(EPWM1_BASE, HAL_EPWM_TBPRD);
    EPWM_setTimeBaseCounter(EPWM1_BASE, 0U);
    EPWM_setTimeBaseCounterMode(EPWM1_BASE, EPWM_COUNTER_MODE_UP_DOWN);
    EPWM_disablePhaseShiftLoad(EPWM1_BASE);
    EPWM_setPhaseShift(EPWM1_BASE, 0U);

    /* ---------------------------------------------------------------------
     * 2. 计数比较子模块 (Counter-Compare, CC)：启用影子寄存器在 ZERO 装载
     *    防止控制周期中途改占空比产生毛刺或丢脉冲
     * --------------------------------------------------------------------- */
    EPWM_setCounterCompareShadowLoadMode(EPWM1_BASE,
                                         EPWM_COUNTER_COMPARE_A,
                                         EPWM_COMP_LOAD_ON_CNTR_ZERO);
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, 0U);

    /* ---------------------------------------------------------------------
     * 3. 动作限定子模块 (Action-Qualifier, AQ)：生成 Active-High 对称 PWM
     *    - CTR = CMPA (向上计数) -> 拉低 EPWM1A
     *    - CTR = CMPA (向下计数) -> 拉高 EPWM1A
     *    - CTR = TBPRD          -> 强制拉低 EPWM1A（防止 D=0 或边界异常）
     * --------------------------------------------------------------------- */
    EPWM_setActionQualifierAction(EPWM1_BASE,
                                  EPWM_AQ_OUTPUT_A,
                                  EPWM_AQ_OUTPUT_LOW,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_UP_CMPA);
    EPWM_setActionQualifierAction(EPWM1_BASE,
                                  EPWM_AQ_OUTPUT_A,
                                  EPWM_AQ_OUTPUT_HIGH,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_DOWN_CMPA);
    EPWM_setActionQualifierAction(EPWM1_BASE,
                                  EPWM_AQ_OUTPUT_A,
                                  EPWM_AQ_OUTPUT_LOW,
                                  EPWM_AQ_OUTPUT_ON_TIMEBASE_PERIOD);

    /* ---------------------------------------------------------------------
     * 4. 死区子模块 (Dead-Band, DB)：AHC 互补输出模式，500 ns 死区
     *    - EPWM1A = 原脉冲上升沿延时 50 ticks (500 ns)
     *    - EPWM1B = 原脉冲反相后上升沿延时 50 ticks (500 ns)
     * --------------------------------------------------------------------- */
    EPWM_setDeadBandDelayMode(EPWM1_BASE, EPWM_DB_RED, true);
    EPWM_setDeadBandDelayMode(EPWM1_BASE, EPWM_DB_FED, true);
    EPWM_setDeadBandDelayPolarity(EPWM1_BASE,
                                  EPWM_DB_RED,
                                  EPWM_DB_POLARITY_ACTIVE_HIGH);
    EPWM_setDeadBandDelayPolarity(EPWM1_BASE,
                                  EPWM_DB_FED,
                                  EPWM_DB_POLARITY_ACTIVE_LOW);
    EPWM_setRisingEdgeDeadBandDelayInput(EPWM1_BASE, EPWM_DB_INPUT_EPWMA);
    EPWM_setFallingEdgeDeadBandDelayInput(EPWM1_BASE, EPWM_DB_INPUT_EPWMA);
    EPWM_setRisingEdgeDelayCount(EPWM1_BASE, HAL_EPWM_DEADBAND_TICKS);
    EPWM_setFallingEdgeDelayCount(EPWM1_BASE, HAL_EPWM_DEADBAND_TICKS);

    /* ---------------------------------------------------------------------
     * 5. 错误联防子模块 (Trip-Zone, TZ)：硬件过流瞬间封波
     *    - 使能 One-Shot TZ1（低电平触发锁存）
     *    - 触发后绕过死区模块，纯硬件立即将 EPWM1A 与 EPWM1B 强制拉低
     * --------------------------------------------------------------------- */
    EPWM_enableTripZoneSignals(EPWM1_BASE, EPWM_TZ_SIGNAL_OSHT1);
    EPWM_setTripZoneAction(EPWM1_BASE,
                           EPWM_TZ_ACTION_EVENT_TZA,
                           EPWM_TZ_ACTION_LOW);
    EPWM_setTripZoneAction(EPWM1_BASE,
                           EPWM_TZ_ACTION_EVENT_TZB,
                           EPWM_TZ_ACTION_LOW);

    /* 上电初始化完毕默认先强制软件 OST 封波，确保未启动前功率管绝对安全 */
    EPWM_forceTripZoneEvent(EPWM1_BASE, EPWM_TZ_FORCE_EVENT_OST);

    /* ---------------------------------------------------------------------
     * 6. 【第 2 周预留】ADC SOCA 触发源配置：在 CTR = ZERO（平均电流中点）触发采样
     *    下周跑通 ADC 中断时取消下面注释即可：
     * ---------------------------------------------------------------------
     * EPWM_setADCTriggerSource(EPWM1_BASE, EPWM_SOC_A, EPWM_SOC_TBCTR_ZERO);
     * EPWM_setADCTriggerEventPrescale(EPWM1_BASE, EPWM_SOC_A, 1U);
     * EPWM_enableADCTrigger(EPWM1_BASE, EPWM_SOC_A);
     */

    /* 所有外设配置完成，统一打开时基同步时钟 */
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_TBCLKSYNC);
}

void HAL_EPWM_SetDuty(float duty)
{
    uint16_t cmpa_val;

    if (duty < HAL_PWM_DUTY_MIN) {
        duty = HAL_PWM_DUTY_MIN;
    } else if (duty > HAL_PWM_DUTY_MAX) {
        duty = HAL_PWM_DUTY_MAX;
    }

    cmpa_val = (uint16_t)(duty * (float)HAL_EPWM_TBPRD + 0.5f);
    EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, cmpa_val);
}

void HAL_EPWM_EnableOutput(void)
{
    EPWM_clearTripZoneFlag(EPWM1_BASE, EPWM_TZ_FLAG_OST | EPWM_TZ_FLAG_DCAEVT1);
}

void HAL_EPWM_ForceTrip(void)
{
    EPWM_forceTripZoneEvent(EPWM1_BASE, EPWM_TZ_FORCE_EVENT_OST);
}

bool HAL_EPWM_IsTripped(void)
{
    uint16_t flags = EPWM_getTripZoneFlagStatus(EPWM1_BASE);
    return ((flags & EPWM_TZ_FLAG_OST) != 0U);
}
