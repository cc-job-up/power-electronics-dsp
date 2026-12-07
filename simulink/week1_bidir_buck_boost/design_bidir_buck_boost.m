%% =========================================================================
%  第 1 周：光储非隔离同步双向 Buck-Boost 频域整定与离散化脚本
%  拓扑参数：200 V 储能电池 <-> 400 V 直流母线 | 额定功率 2 kW | f_sw = 20 kHz
%  说明：本脚本设计电流内环 + 母线电压外环 PI 参数，计算 1.5*Ts 数字控制延时下的
%        稳定裕度，完成 Tustin 双线性离散化，并绘制伯德图保存至 waveforms/。
%  运行方式：在 MATLAB 中进入本脚本目录后直接运行 design_bidir_buck_boost
% =========================================================================

clear; clc; close all;

%% 1. 主电路与数字控制基本规格
Vbat      = 200;        % 电池侧额定电压 (V)
Vbus_ref  = 400;        % 直流母线目标电压 (V)
P_rated   = 2000;       % 额定双向功率 (W)
f_sw      = 20e3;       % 开关频率 = 控制中断频率 (Hz)
Ts        = 1 / f_sw;   % 采样/控制周期 (50 us)
Td        = 1.5 * Ts;   % 数字控制总延时：0.5*Ts(ZOH) + 1.0*Ts(计算到下周期装载)

L         = 2.0e-3;     % 功率电感 (H)
R_L       = 0.1;        % 电感串联等效电阻 ESR (Ohm)
C_bus     = 470e-6;     % 直流母线支撑电容 (F)
R_load    = Vbus_ref^2 / P_rated;   % Boost 满载等效电阻 80 Ohm

% 稳态工作点（符号约定：i_L > 0 表示电池向母线 Boost 放电；i_L < 0 表示母线向电池 Buck 充电）
% d2 为下管 S2 占空比，上管 S1 为互补 PWM (1 - d2)
D2        = 1 - Vbat / Vbus_ref;    % 稳态下管占空比 = 0.5
IL_rated  = P_rated / Vbat;         % 额定电感电流 = +10 A
Ibus_rated = P_rated / Vbus_ref;    % 额定母线负载电流 = +5 A

% 限幅保护参数（供 Simulink 控制器直接使用）
I_L_max   = 15.0;       % 电流内环双向限幅 [-15, +15] A
D_min     = 0.05;       % 最小占空比限幅
D_max     = 0.85;       % 最大占空比限幅

% 纹波与 Boost 右半平面零点 (RHPZ) 校核
delta_IL  = Vbat * D2 / (f_sw * L);         % 电感电流峰峰值纹波 (A)
delta_Vbus = Ibus_rated * D2 / (f_sw * C_bus); % 理想电容电压纹波估算 (V)
w_rhpz    = ((1 - D2)^2 * R_load) / L;
f_rhpz    = w_rhpz / (2 * pi);              % Boost 模式满载 RHPZ 频率

fprintf('============================================================\n');
fprintf('  第 1 周：200V <-> 400V (2 kW, 20 kHz) 同步双向 Buck-Boost\n');
fprintf('============================================================\n');
fprintf('稳态下管占空比 D2 = %.2f | 额定电感电流 IL = %.1f A\n', D2, IL_rated);
fprintf('电感电流纹波 dI_L  = %.2f A (%.1f%%) | 理论母线纹波 dV_bus = %.3f V\n', ...
    delta_IL, 100 * delta_IL / IL_rated, delta_Vbus);
fprintf('Boost 满载 RHPZ    = %.1f Hz (电压外环带宽必须远低于此值)\n\n', f_rhpz);

%% 2. 电流内环小信号建模与 PI 整定
%  由电感动态 L*di_L/dt + R_L*i_L = Vbat - (1 - d2)*Vbus 得控制-电感电流传函：
%  G_id(s) = i_L(s) / d2(s) = Vbus_ref / (L*s + R_L)
G_id = tf(Vbus_ref, [L, R_L]);

%  二阶 Pade 近似 1.5*Ts 数字控制延时（保证 feedback() 在各版本 MATLAB 均无内部延时报错）
[num_d, den_d] = pade(Td, 2);
G_delay = tf(num_d, den_d);

%  设计目标：穿越频率 f_ci = 1200 Hz (f_sw/16.7)，零点 f_zi = 150 Hz
f_ci = 1200;
w_ci = 2 * pi * f_ci;
f_zi = 150;
w_zi = 2 * pi * f_zi;

G_id_ci = Vbus_ref / (L * 1j * w_ci + R_L);
Kpi = 1 / (abs(G_id_ci) * abs(1 + w_zi / (1j * w_ci)));
Kii = Kpi * w_zi;

C_i = tf([Kpi, Kii], [1, 0]);       % C_i(s) = Kpi + Kii / s
T_i = C_i * G_id * G_delay;         % 电流内环开环传递函数

[Gm_i, Pm_i, Wcg_i, Wcp_i] = margin(T_i);
fprintf('--- [1] 电流内环整定结果 ---\n');
fprintf('Kpi = %.6f, Kii = %.3f\n', Kpi, Kii);
fprintf('实测穿越频率 fc_i = %.1f Hz | 相位裕度 PM_i = %.1f deg | 幅值裕度 GM_i = %.1f dB (@ %.1f Hz)\n\n', ...
    Wcp_i / (2 * pi), Pm_i, 20 * log10(Gm_i), Wcg_i / (2 * pi));

%% 3. 母线电压外环小信号建模与多工况校验
%  电流闭环传函 G_icl(s) = i_L(s) / i_ref(s)
G_icl = feedback(T_i, 1);

%  母线电容线性化小信号传函 G_vi(s) = v_bus(s) / i_L(s)：
%  (C_bus*s + 1/R_eq + IL*(1-D2)/Vbus)*v_bus = ((1-D2) - IL*(L*s + R_L)/Vbus)*i_L
%  工况 A：Boost 满载放电 (+2 kW, IL = +10 A, 阻性负载 R_eq = 80 Ohm)
G_vi_boost  = tf([-IL_rated * L, (1 - D2) * Vbus_ref - IL_rated * R_L] / Vbus_ref, ...
                 [C_bus, 1 / R_load + IL_rated * (1 - D2) / Vbus_ref]);

%  工况 B：空载待机 (0 kW, IL = 0 A, 1/R_eq = 0)
G_vi_noload = tf(1 - D2, [C_bus, 0]);

%  工况 C：Buck 满载充电 (-2 kW, IL = -10 A, 恒流型光伏注入等效 1/R_eq = 0)
%  注：恒功率/恒流源向母线馈电时占空比反馈项带来轻微负阻尼右半平面极点，由外环稳住
G_vi_buck   = tf([IL_rated * L, (1 - D2) * Vbus_ref + IL_rated * R_L] / Vbus_ref, ...
                 [C_bus, -IL_rated * (1 - D2) / Vbus_ref]);

%  设计目标：电压外环穿越频率 f_cv = 120 Hz (内环带宽的 1/10)，零点 f_zv = 25 Hz
f_cv = 120;
w_cv = 2 * pi * f_cv;
f_zv = 25;
w_zv = 2 * pi * f_zv;

G_icl_cv = evalfr(G_icl, 1j * w_cv);
G_vi_cv  = evalfr(G_vi_boost, 1j * w_cv);
Kpv = 1 / (abs(G_icl_cv * G_vi_cv) * abs(1 + w_zv / (1j * w_cv)));
Kiv = Kpv * w_zv;

C_v = tf([Kpv, Kiv], [1, 0]);       % C_v(s) = Kpv + Kiv / s
T_v_boost  = C_v * G_icl * G_vi_boost;
T_v_noload = C_v * G_icl * G_vi_noload;
T_v_buck   = C_v * G_icl * G_vi_buck;

[Gm_vb, Pm_vb, Wcg_vb, Wcp_vb] = margin(T_v_boost);
[Gm_vn, Pm_vn, Wcg_vn, Wcp_vn] = margin(T_v_noload);

%  Buck 恒流注入工况含 1 个低频开环不稳定极点 (~4.2 Hz)，用 allmargin 取穿越处裕度并校验闭环稳定
am_vk = allmargin(T_v_buck);
is_buck_stable = isstable(feedback(T_v_buck, 1));
idx_pm_vk = find(am_vk.PMFrequency > 2 * pi * 20, 1, 'first');
idx_gm_vk = find(am_vk.GMFrequency > 2 * pi * 100, 1, 'first');

fprintf('--- [2] 电压外环整定与全工况裕度校核 ---\n');
fprintf('Kpv = %.5f, Kiv = %.2f\n', Kpv, Kiv);
fprintf('工况 A (Boost +2kW 放电) : fc_v = %.1f Hz | PM_v = %.1f deg | GM_v = %.1f dB (@ %.1f Hz)\n', ...
    Wcp_vb / (2 * pi), Pm_vb, 20 * log10(Gm_vb), Wcg_vb / (2 * pi));
fprintf('工况 B (空载 0kW 待机)     : fc_v = %.1f Hz | PM_v = %.1f deg | GM_v = %.1f dB (@ %.1f Hz)\n', ...
    Wcp_vn / (2 * pi), Pm_vn, 20 * log10(Gm_vn), Wcg_vn / (2 * pi));
if ~isempty(idx_pm_vk) && ~isempty(idx_gm_vk)
    fprintf('工况 C (Buck -2kW 充电)  : fc_v = %.1f Hz | PM_v = %.1f deg | 高频 GM = %.1f dB (@ %.1f Hz) | 闭环稳定 = %d\n\n', ...
        am_vk.PMFrequency(idx_pm_vk) / (2 * pi), am_vk.PhaseMargin(idx_pm_vk), ...
        20 * log10(am_vk.GainMargin(idx_gm_vk)), am_vk.GMFrequency(idx_gm_vk) / (2 * pi), is_buck_stable);
end

%% 4. Tustin 双线性变换离散化（可直接对照写入 DSP C 代码）
C_i_d = c2d(C_i, Ts, 'tustin');
C_v_d = c2d(C_v, Ts, 'tustin');
[num_ci_d, ~] = tfdata(C_i_d, 'v');
[num_cv_d, ~] = tfdata(C_v_d, 'v');

%  位置式差分方程：u[k] = u[k-1] + b0*e[k] + b1*e[k-1]
b0_i = num_ci_d(1);  b1_i = num_ci_d(2);
b0_v = num_cv_d(1);  b1_v = num_cv_d(2);

fprintf('--- [3] Tustin 离散化参数（可复制进 C2000 C 工程） ---\n');
fprintf('#define CTRL_TS     (%.6ef)   /* 20 kHz 控制周期 */\n', Ts);
fprintf('#define KP_I        (%.6ff)\n', Kpi);
fprintf('#define KI_I        (%.4ff)\n', Kii);
fprintf('#define KP_V        (%.6ff)\n', Kpv);
fprintf('#define KI_V        (%.4ff)\n', Kiv);
fprintf('#define B0_I        (%.6ff)     /* u[k] = u[k-1] + B0*e[k] + B1*e[k-1] */\n', b0_i);
fprintf('#define B1_I        (%.6ff)\n', b1_i);
fprintf('#define B0_V        (%.6ff)\n', b0_v);
fprintf('#define B1_V        (%.6ff)\n\n', b1_v);

%% 5. 绘制伯德图并保存至 waveforms/
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
waveforms_dir = fullfile(script_dir, '..', '..', 'waveforms');

opts = bodeoptions;
opts.FreqUnits = 'Hz';
opts.Grid = 'on';
opts.XLim = {[10, 1e4]};

fig1 = figure('Name', 'Inner Current Loop Bode', 'Color', 'w', 'Position', [100, 100, 760, 560]);
margin(T_i);
set(findall(fig1, 'Type', 'axes'), 'XScale', 'log');
grid on;
title(sprintf('Inner Current Loop Open-Loop Bode (1.5Ts Delay): fc = %.0f Hz, PM = %.1f deg', ...
    Wcp_i / (2 * pi), Pm_i));

fig2 = figure('Name', 'Outer Voltage Loop Bode', 'Color', 'w', 'Position', [140, 140, 760, 560]);
bode(T_v_boost, 'b-', T_v_noload, 'g--', T_v_buck, 'r-.', {2 * pi * 1, 2 * pi * 5e3}, opts);
grid on;
legend('Boost Full Load (+2 kW)', 'No Load (0 kW)', 'Buck Charge (-2 kW)', 'Location', 'southwest');
title(sprintf('Outer DC-Bus Voltage Loop Bode: fc = %.0f Hz, PM = %.1f deg (Boost)', ...
    Wcp_vb / (2 * pi), Pm_vb));

if exist(waveforms_dir, 'dir')
    saveas(fig1, fullfile(waveforms_dir, 'w1_bode_inner_current.png'));
    saveas(fig2, fullfile(waveforms_dir, 'w1_bode_outer_voltage.png'));
    fprintf('已保存伯德图至：%s\n', waveforms_dir);
else
    fprintf('未检测到 waveforms 目录（当前路径下仅展示图形，未保存 PNG）。\n');
end
