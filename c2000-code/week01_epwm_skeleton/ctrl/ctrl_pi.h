/**
 * @file    ctrl_pi.h
 * @brief   纯 ANSI C99 数字 PI 控制器与斜坡发生器（算法层，零硬件依赖）
 * @note    可直接运行于 TI F280049C (FPU32) 与 PC 主机单元测试环境
 */

#ifndef CTRL_PI_H
#define CTRL_PI_H

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 默认控制参数（与 simulink/01_bidirectional_buck_boost/params_buck_boost.m 对齐）
 * 工况：48V -> 24V / 120W 同步 Buck（L = 470 uH, C_L = 680 uF, fsw = 20 kHz）
 * ========================================================================= */
#define CTRL_TS        (50.0e-6f)    /* 控制周期 Ts = 50 us (20 kHz) */

#define CTRL_I_KP      (0.065f)       /* 电流内环 Kp (fc ≈ 1143 Hz, PM ≈ 49.7 deg, GM ≈ 9.5 dB) */
#define CTRL_I_KI      (90.0f)        /* 电流内环 Ki */
#define CTRL_I_MAX     (8.0f)         /* 电感电流指令上限 (A，对应 I_lim = 8 A) */
#define CTRL_I_MIN     (-8.0f)        /* 电感电流指令下限 (A，支持同步整流/双向) */

#define CTRL_V_KP      (0.90f)        /* 电压外环 Kp (fc ≈ 200 Hz, PM ≈ 79 deg, GM ≈ 17.1 dB) */
#define CTRL_V_KI      (550.0f)       /* 电压外环 Ki */
#define CTRL_DUTY_MAX  (0.95f)        /* 占空比上限（留足自举充电与保护余量） */
#define CTRL_DUTY_MIN  (0.05f)        /* 占空比下限（防窄脉冲失真） */

/**
 * @brief 离散 PI 控制器结构体
 */
typedef struct {
    float kp;        /**< 比例系数 Kp */
    float ki_ts;     /**< 积分增益与周期乘积 Ki * Ts */
    float integ;     /**< 积分累加项状态 I[k] */
    float prev_err;  /**< 上一周期误差 e[k-1]（Tustin 双线性变换使用） */
    float out_min;   /**< 输出限幅下限 */
    float out_max;   /**< 输出限幅上限 */
    float out;       /**< 当前控制器输出 u[k] */
} Ctrl_PI_t;

/**
 * @brief 软启动斜坡发生器结构体
 */
typedef struct {
    float target;    /**< 目标设定值 */
    float current;   /**< 当前斜坡输出值 */
    float step;      /**< 每个控制周期的最大变化步长 */
} Ctrl_Ramp_t;

/**
 * @brief 初始化 PI 控制器参数并清零内部状态
 */
void Ctrl_PI_Init(Ctrl_PI_t *pi, float kp, float ki, float ts,
                  float out_min, float out_max);

/**
 * @brief 清零 PI 积分器与历史误差（停机/故障复位时必调）
 */
void Ctrl_PI_Reset(Ctrl_PI_t *pi);

/**
 * @brief 执行一次 Tustin（双线性变换）位置式 PI 计算，含条件积分抗饱和
 * @param pi   控制器实例指针
 * @param err  当前控制误差 (ref - meas)
 * @return     限幅后的控制器输出
 */
float Ctrl_PI_RunTustin(Ctrl_PI_t *pi, float err);

/**
 * @brief 执行一次后向欧拉（Backward Euler）位置式 PI 计算，含条件积分抗饱和
 * @note  用于与 Tustin 方法在理论复习与面试手写代码中对照
 */
float Ctrl_PI_RunBackwardEuler(Ctrl_PI_t *pi, float err);

/**
 * @brief 初始化斜坡发生器
 * @param ramp             斜坡实例指针
 * @param initial_val      初始值
 * @param slew_rate_per_s  变化速率（单位/秒，例如 2400.0f 表示 10ms 升到 24V）
 * @param ts               控制周期 (s)
 */
void Ctrl_Ramp_Init(Ctrl_Ramp_t *ramp, float initial_val,
                    float slew_rate_per_s, float ts);

/**
 * @brief 设置新的目标值
 */
void Ctrl_Ramp_SetTarget(Ctrl_Ramp_t *ramp, float target);

/**
 * @brief 强制复位斜坡当前值与目标值
 */
void Ctrl_Ramp_Reset(Ctrl_Ramp_t *ramp, float val);

/**
 * @brief 每控制周期步进一次斜坡输出
 */
float Ctrl_Ramp_Step(Ctrl_Ramp_t *ramp);

#ifdef __cplusplus
}
#endif

#endif /* CTRL_PI_H */
