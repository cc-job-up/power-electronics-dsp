%% 同步双向 Buck-Boost 主电路与双闭环参数配置 (MATLAB R2023a)
% 说明：
%   1. 本脚本可直接独立运行，也可在 design_bode_pi.m / sim_buck_boost_check.m 中调用。
%   2. 为避免覆盖调用脚本中的局部标志位，这里故意不使用 clear all / close all。
%   3. 硬件对应：TI LAUNCHXL-F280049C + 低压双向 Buck-Boost 功率板 (24V <-> 48V)。

%% 1. 额定电气参数
V_H       = 48.0;               % 高压侧直流母线电压 (V)
V_L       = 24.0;               % 低压侧端口/电池电压 (V)
P_N       = 120.0;              % 额定功率 (W)
I_L_rated = P_N / V_L;          % 额定电感平均电流 (5.0 A)
D_nom     = V_L / V_H;          % 理论稳态占空比 (Q1 上管 = 0.50)

%% 2. 负载电阻（供不同工况与小信号验证使用）
R_load       = V_L^2 / P_N;          % Buck 满载 120W 等效负载 (4.8 Ohm)
R_load_half  = V_L^2 / (0.5 * P_N);  % Buck 半载 60W 等效负载 (9.6 Ohm)
R_load_light = V_L^2 / (0.1 * P_N);  % Buck 10% 轻载 12W 等效负载 (48.0 Ohm)
R_bus        = V_H^2 / P_N;          % Boost 满载 120W 母线等效负载 (19.2 Ohm)

%% 3. 开关频率、离散控制周期与仿真步长
f_sw   = 20e3;                  % 开关频率 / 控制中断频率 (Hz)
T_s    = 1 / f_sw;              % 开关与采样控制周期 (50 us)
Ts_sim = 1e-6;                  % Simulink powergui 离散仿真步长 (T_s / 50 = 1 us)
t_dead = 500e-9;                % 上下管互补死区时间 (500 ns)

%% 4. 主电路储能元件参数
L       = 470e-6;               % 主功率电感 (H)
R_L     = 0.05;                 % 电感寄生直流电阻 DCR (Ohm)
C_L     = 680e-6;               % 低压侧滤波电容 (F)
R_esr_L = 0.025;                % 低压侧电容 ESR (Ohm)
C_H     = 1000e-6;              % 高压母线稳压电容 (F)
R_esr_H = 0.025;                % 高压母线电容 ESR (Ohm)

%% 5. 主电路关键理论指标（校核纹波与特征频率）
delta_iL = V_L * (1 - D_nom) / (L * f_sw);                        % 电感峰峰值电流纹波 (A)
delta_vL = delta_iL / (8 * f_sw * C_L) + delta_iL * R_esr_L;      % Buck 输出电压纹波估算 (V)
f_LC     = 1 / (2 * pi * sqrt(L * C_L));                          % Buck LC 谐振频率 (Hz)
f_rhp    = (D_nom^2 * R_bus) / (2 * pi * L);                      % Boost 模式右半平面零点频率 (Hz)

%% 6. 数字双闭环 PI 参数（已计入 1.5*T_s 数字采样与计算延迟）
% 电流内环：目标穿越频率 fc_i ≈ 1.14 kHz, PM ≈ 49.7 deg, GM ≈ 9.5 dB
Kp_i = 0.065;
Ki_i = 90.0;

% Buck 模式（48V -> 24V）电压外环：目标穿越频率 fc_v ≈ 200 Hz, PM ≈ 79 deg
Kp_v = 0.90;
Ki_v = 550.0;

% 双向母线稳压模式（24V <-> 48V）电压外环：避开 Boost 右半平面零点，fc_vb ≈ 122 Hz, PM ≈ 73 deg
Kp_vb = 1.80;
Ki_vb = 500.0;

%% 7. 离散化 PI 系数（供 Simulink 离散控制与 C2000 移植使用）
% (a) 后向欧拉积分增量：int += Ki * T_s * err
Ki_i_d  = Ki_i * T_s;
Ki_v_d  = Ki_v * T_s;
Ki_vb_d = Ki_vb * T_s;

% (b) Tustin 双线性变换差分方程系数：y[k] = y[k-1] + b0*e[k] + b1*e[k-1]
b0_i  =  Kp_i  + 0.5 * Ki_i  * T_s;
b1_i  = -Kp_i  + 0.5 * Ki_i  * T_s;
b0_v  =  Kp_v  + 0.5 * Ki_v  * T_s;
b1_v  = -Kp_v  + 0.5 * Ki_v  * T_s;
b0_vb =  Kp_vb + 0.5 * Ki_vb * T_s;
b1_vb = -Kp_vb + 0.5 * Ki_vb * T_s;

%% 8. 保护限幅与软启动参数
I_lim       = 8.0;              % 电感电流参考双向限幅 (A)
D_min       = 0.05;             % 最小允许占空比（防窄脉冲失真）
D_max       = 0.95;             % 最大允许占空比（留足自举驱动/保护裕量）
t_soft      = 0.015;            % Buck 启动软斜坡时间 (15 ms)
V_ramp_rate = V_L / t_soft;     % 软启动参考电压斜率 (1600 V/s)

%% 9. 命令行打印关键参数汇总
fprintf('\n==============================================================\n');
fprintf('  同步双向 Buck-Boost 参数已加载 (24V <-> 48V, 120W, 20kHz)\n');
fprintf('==============================================================\n');
fprintf('  主电路: L = %.0f uH, C_L = %.0f uF, C_H = %.0f uF, f_sw = %.0f kHz\n', ...
    L*1e6, C_L*1e6, C_H*1e6, f_sw/1e3);
fprintf('  理论值: dI_L = %.2f A (%.1f%%), dV_L = %.1f mV, f_LC = %.1f Hz, f_rhp = %.1f Hz\n', ...
    delta_iL, 100*delta_iL/I_L_rated, delta_vL*1e3, f_LC, f_rhp);
fprintf('  电流内环: Kp_i = %.3f, Ki_i = %.1f (Ki_i*Ts = %.6f)\n', Kp_i, Ki_i, Ki_i_d);
fprintf('  Buck外环: Kp_v = %.2f,  Ki_v = %.1f (Ki_v*Ts = %.6f)\n', Kp_v, Ki_v, Ki_v_d);
fprintf('  Bus 外环: Kp_vb = %.2f, Ki_vb = %.1f (Ki_vb*Ts = %.6f)\n', Kp_vb, Ki_vb, Ki_vb_d);
fprintf('==============================================================\n\n');
