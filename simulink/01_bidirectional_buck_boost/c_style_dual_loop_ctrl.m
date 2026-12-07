function [d_top, d_bot, i_ref_out, v_ref_ramp] = c_style_dual_loop_ctrl(v_ref, v_meas, i_meas, enable, mode)
% C 风格离散双闭环控制器（可直接粘贴到 Simulink "MATLAB Function" 模块）
%
% 输入信号：
%   v_ref  : 目标输出/母线参考电压 (V)，Buck 模式建议 24.0，双向母线模式建议 48.0
%   v_meas : 电压采样反馈 (V)
%   i_meas : 电感电流采样反馈 (A)，正方向定义：低压侧 24V -> 开关节点 -> 高压侧 48V（或 Buck 输出正电流）
%   enable : 使能信号 (0=复位待机封波, 1=正常运行)
%   mode   : 工作模式 (0=Buck 48V->24V 稳压带软启动, 1=双向母线 24V<->48V 稳压)
%
% 输出信号：
%   d_top      : 上管 Q1 占空比 [0.05, 0.95]（接 ePWM1A）
%   d_bot      : 下管 Q2 互补占空比 = 1 - d_top（接 ePWM1B，硬件死区在 ePWM DB 模块生成）
%   i_ref_out  : 限幅后的内环电流参考值 (A)，用于调试观察
%   v_ref_ramp : 软启动斜坡后的内部参考电压 (V)
%
% 移植到 TI F280049C 对应结构体映射参考：
%   int_v, int_i -> ctrlState.outerInt, ctrlState.innerInt
%   v_ref_state  -> ctrlState.vRefRamp
%   d_top        -> EPWM_setCounterCompareValue(EPWM1_BASE, EPWM_COUNTER_COMPARE_A, ...)

%#codegen

%% 1. 固定控制器参数（与 params_buck_boost.m 保持严格一致）
T_s         = 50e-6;            % 控制周期 20 kHz
V_H_nom     = 48.0;             % 高压母线标称值 (V)
V_L_nom     = 24.0;             % 低压电池/端口标称值 (V)

Kp_v_buck   = 0.90;             % Buck 模式电压外环比例系数
Ki_v_buck   = 550.0;            % Buck 模式电压外环积分系数
Kp_v_bus    = 1.80;             % 双向母线稳压模式电压外环比例系数
Ki_v_bus    = 500.0;            % 双向母线稳压模式电压外环积分系数
Kp_i        = 0.065;            % 电流内环比例系数
Ki_i        = 90.0;             % 电流内环积分系数

I_lim       = 8.0;              % 电流参考饱和限幅 (A)
D_min       = 0.05;             % 最小占空比
D_max       = 0.95;             % 最大占空比
V_ramp_rate = 1600.0;           % 软启动斜坡速率 (24V / 0.015s = 1600 V/s)

%% 2. 静态状态变量（对应 C 语言 static 控制器结构体成员）
persistent int_v int_i v_ref_state
if isempty(int_v)
    int_v = 0.0;
end
if isempty(int_i)
    int_i = 0.0;
end
if isempty(v_ref_state)
    v_ref_state = 0.0;
end

%% 3. 未使能状态：清零/预置状态并返回封波值
if enable < 0.5
    int_v = 0.0;
    if mode < 0.5
        int_i       = 0.0;
        v_ref_state = 0.0;
    else
        % 双向母线模式假设母线已预充到 48V，预置下管占空比初值 1 - V_L/V_H = 0.50
        int_i       = 1.0 - (V_L_nom / V_H_nom);
        v_ref_state = v_ref;
    end
    d_top      = 0.0;
    d_bot      = 0.0;
    i_ref_out  = 0.0;
    v_ref_ramp = v_ref_state;
    return;
end

%% 4. 正常运行控制分支
if mode < 0.5
    % --- 模式 0：Buck 48V -> 24V 稳压（带斜坡软启动） ---
    step_v = V_ramp_rate * T_s;
    if v_ref_state < (v_ref - step_v)
        v_ref_state = v_ref_state + step_v;
    elseif v_ref_state > (v_ref + step_v)
        v_ref_state = v_ref_state - step_v;
    else
        v_ref_state = v_ref;
    end

    % 电压外环 PI + 抗积分饱和（钳位法）
    err_v     = v_ref_state - v_meas;
    u_v_unsat = Kp_v_buck * err_v + int_v;
    i_ref_sat = u_v_unsat;
    if i_ref_sat > I_lim
        i_ref_sat = I_lim;
    elseif i_ref_sat < -I_lim
        i_ref_sat = -I_lim;
    end
    if err_v * (u_v_unsat - i_ref_sat) <= 0.0
        int_v = int_v + Ki_v_buck * T_s * err_v;
        if int_v > I_lim
            int_v = I_lim;
        elseif int_v < -I_lim
            int_v = -I_lim;
        end
    end

    % 电流内环 PI + 抗积分饱和（非对称正限幅 [D_min, D_max] 同样适用 err*(u_unsat-u_sat)<=0）
    err_i     = i_ref_sat - i_meas;
    u_i_unsat = Kp_i * err_i + int_i;
    d_sat     = u_i_unsat;
    if d_sat > D_max
        d_sat = D_max;
    elseif d_sat < D_min
        d_sat = D_min;
    end
    if err_i * (u_i_unsat - d_sat) <= 0.0
        int_i = int_i + Ki_i * T_s * err_i;
        if int_i > D_max
            int_i = D_max;
        elseif int_i < 0.0
            int_i = 0.0;
        end
    end

    d_top = d_sat;
    d_bot = 1.0 - d_top;

else
    % --- 模式 1：双向直流母线稳压 24V <-> 48V（控制对象为下管占空比 d_bot） ---
    v_ref_state = v_ref;

    % 母线电压外环 PI + 抗积分饱和
    err_v     = v_ref_state - v_meas;
    u_v_unsat = Kp_v_bus * err_v + int_v;
    i_ref_sat = u_v_unsat;
    if i_ref_sat > I_lim
        i_ref_sat = I_lim;
    elseif i_ref_sat < -I_lim
        i_ref_sat = -I_lim;
    end
    if err_v * (u_v_unsat - i_ref_sat) <= 0.0
        int_v = int_v + Ki_v_bus * T_s * err_v;
        if int_v > I_lim
            int_v = I_lim;
        elseif int_v < -I_lim
            int_v = -I_lim;
        end
    end

    % 电流内环 PI（输出下管 Q2 占空比 d_bot，正电流升压放电、负电流降压回充）
    err_i     = i_ref_sat - i_meas;
    u_i_unsat = Kp_i * err_i + int_i;
    d_sat     = u_i_unsat;
    if d_sat > D_max
        d_sat = D_max;
    elseif d_sat < D_min
        d_sat = D_min;
    end
    if err_i * (u_i_unsat - d_sat) <= 0.0
        int_i = int_i + Ki_i * T_s * err_i;
        if int_i > D_max
            int_i = D_max;
        elseif int_i < D_min
            int_i = D_min;
        end
    end

    d_bot = d_sat;
    d_top = 1.0 - d_bot;
end

i_ref_out  = i_ref_sat;
v_ref_ramp = v_ref_state;

end
