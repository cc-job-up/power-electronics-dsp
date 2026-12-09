/**
 * @file    hal_epwm_f28004x.h
 * @brief   TI C2000 ePWM 底层硬件抽象层（面向 LAUNCHXL-F280049C / C2000Ware DriverLib）
 *
 * 硬件引脚规划 (LAUNCHXL-F280049C)：
 *   - GPIO0  -> EPWM1A（半桥上管驱动信号）
 *   - GPIO1  -> EPWM1B（半桥下管互补驱动信号，带 500 ns 死区）
 *   - GPIO12 -> Input X-BAR INPUT1 -> TZ1（低电平有效硬件过流保护输入，内部上拉）
 *
 * 【若换用 LAUNCHXL-F28379D 的关键差异说明】
 *   - F280049C 主频 SYSCLK = 100 MHz，EPWMCLK 默认 /1 = 100 MHz；
 *   - F28379D  主频 SYSCLK = 200 MHz，但 EPWMCLK 默认 /2 = 100 MHz！
 *     因此只要确认调用了 SysCtl_setEPWMClockDivider(SYSCTL_EPWMCLK_DIV_2)，
 *     本文件中的 TBPRD = 2500 (20 kHz) 与 DEADBAND = 50 ticks (500 ns) 数值完全不变，
 *     仅需注意在较老版本 C2000Ware 中 XBAR_setInputPin() 可能不含 INPUTXBAR_BASE 首参。
 */

#ifndef HAL_EPWM_F28004X_H
#define HAL_EPWM_F28004X_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 时基与死区核心参数（20 kHz Up-Down 对称发波 + 500 ns 死区）
 * ========================================================================= */
#define HAL_EPWMCLK_HZ          (100000000UL)  /* EPWM 时钟 = 100 MHz (1 tick = 10 ns) */
#define HAL_PWM_FREQ_HZ         (20000UL)      /* 开关频率 = 20 kHz (Ts = 50 us) */

/* Up-Down 计数模式：f_pwm = f_epwmclk / (2 * TBPRD) => TBPRD = 100M / (2 * 20k) = 2500 */
#define HAL_EPWM_TBPRD          ((uint16_t)(HAL_EPWMCLK_HZ / (2UL * HAL_PWM_FREQ_HZ)))

/* 死区时间 = 500 ns => 500 ns / 10 ns = 50 ticks */
#define HAL_EPWM_DEADBAND_TICKS (50U)

#define HAL_PWM_DUTY_MIN        (0.0f)
#define HAL_PWM_DUTY_MAX        (0.95f)

/**
 * @brief 初始化 EPWM1（互补对称发波 + 500 ns 死区 + GPIO12/TZ1 硬件封波）
 * @note  初始化完成后默认处于 OST 封波状态，需显式调用 HAL_EPWM_EnableOutput() 才允许发波
 */
void HAL_EPWM_Init(void);

/**
 * @brief 更新 EPWM1A/B 占空比（限幅 [0.0, 0.95]，在计数器过零点由影子寄存器自动装载）
 * @param duty 占空比 [0.0f, 0.95f]
 */
void HAL_EPWM_SetDuty(float duty);

/**
 * @brief 清除 OST 故障标志，允许 EPWM1 恢复输出（仅在确认系统安全后调用）
 */
void HAL_EPWM_EnableOutput(void);

/**
 * @brief 软件强制触发一次硬件级 OST 封波（立即将 EPWM1A/B 拉低，微秒级响应）
 */
void HAL_EPWM_ForceTrip(void);

/**
 * @brief 查询 EPWM1 是否处于 Trip Zone (OST) 硬件封波锁存状态
 * @return true 表示已触发封波；false 表示允许正常发波
 */
bool HAL_EPWM_IsTripped(void);

#ifdef __cplusplus
}
#endif

#endif /* HAL_EPWM_F28004X_H */
