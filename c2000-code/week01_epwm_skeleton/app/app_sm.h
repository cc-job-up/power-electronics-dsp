/**
 * @file    app_sm.h
 * @brief   数字电源应用状态机与保护逻辑（应用层，零硬件依赖）
 * @note    状态流转：INIT -> IDLE -> SOFT_START -> RUN -> FAULT
 */

#ifndef APP_SM_H
#define APP_SM_H

#include <stdbool.h>
#include <stdint.h>
#include "../ctrl/ctrl_pi.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 变换器主状态机枚举
 */
typedef enum {
    APP_STATE_INIT = 0,       /**< 上电初始化态（禁止发波） */
    APP_STATE_IDLE,           /**< 待机态（已就绪，等待启动指令，封波） */
    APP_STATE_SOFT_START,     /**< 软启动态（参考电压按斜坡爬升） */
    APP_STATE_RUN,            /**< 稳态闭环运行态 */
    APP_STATE_FAULT           /**< 故障锁存态（立即封波，需人工/指令清除） */
} App_State_t;

/**
 * @brief 故障标志位掩码
 */
#define APP_FAULT_NONE    (0x0000U)
#define APP_FAULT_OVP     (1U << 0)  /**< 输出过压保护 */
#define APP_FAULT_OCP     (1U << 1)  /**< 电感过流保护 */
#define APP_FAULT_HW_TZ   (1U << 2)  /**< 硬件 Trip Zone (TZ1) 触发封波 */

/**
 * @brief 默认保护与软启动参数（48V -> 24V / 120W Buck）
 */
#define APP_DEFAULT_VREF_TARGET   (24.0f)    /* 目标输出电压 (V) */
#define APP_DEFAULT_V_OVP         (30.0f)    /* 软件 OVP 阈值 (V) */
#define APP_DEFAULT_I_OCP         (10.0f)    /* 软件 OCP 阈值 (A) */
#define APP_DEFAULT_SOFT_START_S  (0.015f)   /* 软启动时间 15 ms (对齐 params_buck_boost.m) */

/**
 * @brief 变换器上下文结构体（单实例封装，避免散落全局变量）
 */
typedef struct {
    App_State_t state;         /**< 当前状态机状态 */
    uint32_t    fault_flags;   /**< 故障锁存位掩码 */

    float       v_ref_target;  /**< 稳态目标输出电压 (V) */
    float       v_ref_active;  /**< 当前实际使用的电压参考（含软启动斜坡） */
    float       i_ref_cmd;     /**< 电压外环输出的电流内环指令 (A) */
    float       duty_cmd;      /**< 电流内环输出的 PWM 占空比指令 [0, 0.95] */

    float       v_meas;        /**< 最新母线/输出电压采样值 (V) */
    float       i_meas;        /**< 最新电感电流采样值 (A) */

    float       v_ovp_limit;   /**< 过压保护阈值 (V) */
    float       i_ocp_limit;   /**< 过流保护阈值 (A，按绝对值判断) */

    bool        pwm_enable;    /**< 输出至 HAL 的 PWM 使能标志 */

    Ctrl_Ramp_t v_ramp;        /**< 软启动斜坡器 */
    Ctrl_PI_t   pi_volt;       /**< 电压外环 PI */
    Ctrl_PI_t   pi_curr;       /**< 电流内环 PI */
} App_Converter_t;

/**
 * @brief 初始化变换器状态机与默认双闭环 PI 参数
 */
void App_Init(App_Converter_t *ctx, float v_ref_target);

/**
 * @brief 下发启动指令（仅在 IDLE 态有效，进入 SOFT_START）
 */
bool App_StartCmd(App_Converter_t *ctx);

/**
 * @brief 下发正常停机指令（回到 IDLE 并清零控制器状态）
 */
void App_StopCmd(App_Converter_t *ctx);

/**
 * @brief 清除故障锁存（仅当当前无硬件 TZ 触发且采样恢复正常时允许回到 IDLE）
 * @return true 清除成功；false 当前仍有故障条件未解除
 */
bool App_ClearFault(App_Converter_t *ctx, float v_meas, float i_meas, bool hw_tz_active);

/**
 * @brief 20 kHz 中断控制主节拍（保护检测 -> 状态机推进 -> 双闭环 PI 计算）
 * @param ctx           变换器上下文
 * @param v_meas        当前输出电压采样值 (V)
 * @param i_meas        当前电感电流采样值 (A)
 * @param hw_tz_active  硬件 Trip Zone 状态（true 表示 TZ 已拉低触发）
 */
void App_StepIsr(App_Converter_t *ctx, float v_meas, float i_meas, bool hw_tz_active);

#ifdef __cplusplus
}
#endif

#endif /* APP_SM_H */
