function [d2_cmd, i_ref, v_ref_out, state_out, fault_flag] = bidir_controller_step( ...
    v_bus, i_L, v_bat, enable, v_bus_target, Ts, Kpv, Kiv, Kpi, Kii)
%#codegen
% =========================================================================
%  同步双向 Buck-Boost 离散控制函数（可直接贴入 Simulink MATLAB Function 模块）
%  设计约定：
%    1) 与未来 TI C2000 C 代码采用完全一致的状态机、Tustin 离散 PI 与抗饱和逻辑；
%    2) i_L > 0 表示电池向母线放电 (Boost)；i_L < 0 表示母线向电池充电 (Buck)；
%    3) d2_cmd 为下管 S2 占空比，上管 S1 取互补 PWM (1 - d2_cmd)；
%    4) 状态机编码：0 = IDLE, 1 = SOFT_START, 2 = RUN, 3 = FAULT(锁存保护)。
% =========================================================================

%% 持久状态变量（等效 C 代码中的 static 控制结构体）
persistent state v_ref v_int e_v_prev i_int e_i_prev fault_latched

if isempty(state)
    state         = 0;      % 0: IDLE
    v_ref         = 200.0;
    v_int         = 0.0;
    e_v_prev      = 0.0;
    i_int         = 0.0;
    e_i_prev      = 0.0;
    fault_latched = 0;
end

%% 保护阈值与限幅常数
V_BUS_OVP       = 460.0;    % 母线过压保护阈值 (V)
I_L_OCP         = 18.0;     % 电感过流保护阈值 (A)
I_REF_MAX       = 15.0;     % 电流内环双向给定限幅 [-15, +15] A
D2_MIN          = 0.05;     % 下管最小占空比
D2_MAX          = 0.85;     % 下管最大占空比
SOFT_START_TIME = 0.020;    % 20 ms 线性软启动斜坡

%% 1. 硬件级快速故障检测（一旦触发立即封波并锁存，直到 enable 拉低复位）
if (v_bus > V_BUS_OVP) || (abs(i_L) > I_L_OCP)
    fault_latched = 1;
    state = 3;
end

if enable < 0.5
    % 使能关闭：退出故障锁存并清零积分器，回到 IDLE
    fault_latched = 0;
    state     = 0;
    v_ref     = max(v_bus, 100.0);
    v_int     = 0.0;
    e_v_prev  = 0.0;
    i_int     = 0.0;
    e_i_prev  = 0.0;
    d2_cmd    = 0.0;
    i_ref     = 0.0;
    v_ref_out = v_ref;
    state_out = state;
    fault_flag = 0;
    return;
end

if fault_latched > 0.5
    state      = 3;
    v_int      = 0.0;
    i_int      = 0.0;
    d2_cmd     = 0.0;
    i_ref      = 0.0;
    v_ref_out  = v_ref;
    state_out  = state;
    fault_flag = 1;
    return;
end

%% 2. 运行状态机切换 (IDLE -> SOFT_START -> RUN)
if state == 0
    % 刚使能瞬间：以当前母线电压为软启动起点，防止上电冲击
    state    = 1;
    v_ref    = max(v_bus, 100.0);
    v_int    = 0.0;
    e_v_prev = 0.0;
    i_int    = 0.0;
    e_i_prev = 0.0;
end

if state == 1
    ramp_step = (abs(v_bus_target - 200.0) / SOFT_START_TIME) * Ts;
    if ramp_step < 1e-3
        ramp_step = (200.0 / SOFT_START_TIME) * Ts;
    end
    if v_ref < v_bus_target
        v_ref = min(v_bus_target, v_ref + ramp_step);
    elseif v_ref > v_bus_target
        v_ref = max(v_bus_target, v_ref - ramp_step);
    end
    if abs(v_ref - v_bus_target) <= 0.1
        v_ref = v_bus_target;
        state = 2;  % 软启动完成，进入稳态 RUN
    end
elseif state == 2
    v_ref = v_bus_target;
end

%% 3. 母线电压外环：Tustin 双线性变换 PI + 条件积分抗饱和
e_v = v_ref - v_bus;
v_int_candidate = v_int + 0.5 * Kiv * Ts * (e_v + e_v_prev);
i_ref_unsat     = Kpv * e_v + v_int_candidate;

% 限幅
if i_ref_unsat > I_REF_MAX
    i_ref = I_REF_MAX;
elseif i_ref_unsat < -I_REF_MAX
    i_ref = -I_REF_MAX;
else
    i_ref = i_ref_unsat;
end

% 抗积分饱和（Conditional Integration / Clamping）：未饱和或误差方向有助于退饱和时才更新积分
if (i_ref_unsat < I_REF_MAX && i_ref_unsat > -I_REF_MAX) || ...
   (i_ref_unsat >= I_REF_MAX && e_v < 0.0) || ...
   (i_ref_unsat <= -I_REF_MAX && e_v > 0.0)
    v_int = v_int_candidate;
end
e_v_prev = e_v;

%% 4. 电感电流内环：占空比前馈 + Tustin 离散 PI + 条件积分抗饱和
e_i = i_ref - i_L;
v_bus_safe = max(v_bus, 100.0);
d_ff = 1.0 - v_bat / v_bus_safe;    % 稳态工作点前馈，减小模式切换瞬态过冲

i_int_candidate = i_int + 0.5 * Kii * Ts * (e_i + e_i_prev);
d2_unsat        = d_ff + Kpi * e_i + i_int_candidate;

if d2_unsat > D2_MAX
    d2_cmd = D2_MAX;
elseif d2_unsat < D2_MIN
    d2_cmd = D2_MIN;
else
    d2_cmd = d2_unsat;
end

if (d2_unsat < D2_MAX && d2_unsat > D2_MIN) || ...
   (d2_unsat >= D2_MAX && e_i < 0.0) || ...
   (d2_unsat <= D2_MIN && e_i > 0.0)
    i_int = i_int_candidate;
end
e_i_prev = e_i;

%% 5. 输出观测信号
v_ref_out  = v_ref;
state_out  = state;
fault_flag = 0;

end
