%% 同步双向 Buck-Boost 频域小信号建模与伯德图 PI 整定 (MATLAB R2023a)
% 依赖工具箱：Control System Toolbox
% 功能：
%   1. 建立计入 1.5*Ts 数字控制延迟的电流内环、Buck 电压外环、双向母线电压外环小信号模型
%   2. 绘制开环伯德图并计算穿越频率 fc、相位裕度 PM、幅值裕度 GM
%   3. 对比“无延迟 vs 1.5*Ts 数字延迟”、“满载 vs 10% 轻载”、“放电(含RHP零点) vs 充电”
%   4. 导出后向欧拉与 Tustin 离散 PI 差分方程系数，直接用于 TI C2000 编码

params_buck_boost;

% 将下面设为 true，可自动将 3 张伯德图保存为 PNG 到 ../../waveforms/ 目录
SAVE_FIGS = false;

%% 1. 拉普拉斯变量与 1.5*Ts 数字延迟（三阶 Pade 逼近）
s = tf('s');
[num_del, den_del] = pade(1.5 * T_s, 3);
G_delay = tf(num_del, den_del);

%% 2. Buck 模式被控对象小信号传递函数 (48V -> 24V)
% 输出并联 RC 负载阻抗 Z_out(s) = R_load || (R_esr_L + 1/(s*C_L))
Z_out_full  = minreal((R_load       * (R_esr_L * C_L * s + 1)) / ((R_load       + R_esr_L) * C_L * s + 1), 1e-6);
Z_out_light = minreal((R_load_light * (R_esr_L * C_L * s + 1)) / ((R_load_light + R_esr_L) * C_L * s + 1), 1e-6);

% 占空比 -> 电感电流传递函数 G_id(s) = V_H / (s*L + R_L + Z_out(s))
G_id_full  = minreal(V_H / (s * L + R_L + Z_out_full),  1e-6);
G_id_light = minreal(V_H / (s * L + R_L + Z_out_light), 1e-6);

%% 3. 电流内环开环与闭环传函
G_ci        = Kp_i + Ki_i / s;
T_i_nodelay = minreal(G_ci * G_id_full, 1e-6);             % 理想连续模型（无数字延迟）
T_i         = minreal(G_ci * G_delay * G_id_full, 1e-6);   % 真实数字控制模型（含 1.5*Ts 延迟）
G_cl_i_full = minreal(feedback(T_i, 1), 1e-6);             % 满载电流内环闭环

T_i_light    = minreal(G_ci * G_delay * G_id_light, 1e-6);
G_cl_i_light = minreal(feedback(T_i_light, 1), 1e-6);      % 10% 轻载电流内环闭环

%% 4. Buck 电压外环开环传函
G_cv      = Kp_v + Ki_v / s;
T_v_full  = minreal(G_cv * G_cl_i_full  * Z_out_full,  1e-6);
T_v_light = minreal(G_cv * G_cl_i_light * Z_out_light, 1e-6);

%% 5. 双向直流母线稳压模式外环传函 (24V <-> 48V)
% 放电(+120W, Boost 模式)存在右半平面零点 f_rhp = D^2 * R_bus / (2*pi*L)
G_vh_dis = (D_nom - I_L_rated * R_L / V_H - (L * I_L_rated / V_H) * s) / (C_H * s + 2.0 / R_bus);
% 充电(-120W, 能量从母线流向电池)为零点在左半平面的非最小相位反面（相位更充裕）
G_vh_chg = (D_nom + I_L_rated * R_L / V_H + (L * I_L_rated / V_H) * s) / (C_H * s + 1e-3);

G_cvb    = Kp_vb + Ki_vb / s;
T_vb_dis = minreal(G_cvb * G_cl_i_full * G_vh_dis, 1e-6);
T_vb_chg = minreal(G_cvb * G_cl_i_full * G_vh_chg, 1e-6);

%% 6. 计算并打印各环路稳定裕度
loops = {
    'Inner Current (No Delay)',        T_i_nodelay;
    'Inner Current (1.5*Ts Delay)',    T_i;
    'Buck Outer (100% Full Load)',     T_v_full;
    'Buck Outer (10% Light Load)',     T_v_light;
    'Bus Outer (+120W Discharge/RHP)', T_vb_dis;
    'Bus Outer (-120W Charge)',        T_vb_chg
};

fprintf('--- 频域稳定裕度汇总 (20 kHz 数字控制, 1.5*Ts = %.1f us) ---\n', 1.5*T_s*1e6);
fprintf('%-34s | %9s | %9s | %9s\n', 'Loop', 'fc (Hz)', 'PM (deg)', 'GM (dB)');
fprintf('-----------------------------------------------------------------------\n');
for idx = 1:size(loops, 1)
    [Gm, Pm, ~, Wcp] = margin(loops{idx, 2});
    fc_hz = Wcp / (2 * pi);
    if isinf(Gm)
        gm_str = 'Inf';
    else
        gm_str = sprintf('%.2f', 20 * log10(Gm));
    end
    fprintf('%-34s | %9.1f | %9.1f | %9s\n', loops{idx, 1}, fc_hz, Pm, gm_str);
end
fprintf('-----------------------------------------------------------------------\n\n');

%% 7. 打印离散化差分方程系数（用于 C2000 移植与校验）
G_ci_tustin  = c2d(G_ci,  T_s, 'tustin');
G_cv_tustin  = c2d(G_cv,  T_s, 'tustin');
G_cvb_tustin = c2d(G_cvb, T_s, 'tustin');

[num_ci,  ~] = tfdata(G_ci_tustin,  'v');
[num_cv,  ~] = tfdata(G_cv_tustin,  'v');
[num_cvb, ~] = tfdata(G_cvb_tustin, 'v');

fprintf('--- 离散 PI 差分方程系数 (Ts = %.0f us) ---\n', T_s*1e6);
fprintf('  [后向欧拉] u[k] = Kp*e[k] + int[k], int[k] = int[k-1] + (Ki*Ts)*e[k]\n');
fprintf('    Inner Current : Kp = %.4f, Ki*Ts = %.6f\n', Kp_i,  Ki_i_d);
fprintf('    Buck Outer    : Kp = %.4f, Ki*Ts = %.6f\n', Kp_v,  Ki_v_d);
fprintf('    Bus Outer     : Kp = %.4f, Ki*Ts = %.6f\n', Kp_vb, Ki_vb_d);
fprintf('  [Tustin]   y[k] = y[k-1] + b0*e[k] + b1*e[k-1]\n');
fprintf('    Inner Current : b0 = %+10.6f, b1 = %+10.6f\n', num_ci(1),  num_ci(2));
fprintf('    Buck Outer    : b0 = %+10.6f, b1 = %+10.6f\n', num_cv(1),  num_cv(2));
fprintf('    Bus Outer     : b0 = %+10.6f, b1 = %+10.6f\n\n', num_cvb(1), num_cvb(2));

%% 8. 绘制伯德图（使用英文图注，避免 Windows MATLAB 中文乱码方块）
opts = bodeoptions;
opts.FreqUnits = 'Hz';
opts.Grid = 'on';
opts.PhaseWrapping = 'off';
w_plot = 2 * pi * logspace(0, log10(20000), 1000);

% Fig 1: 电流内环（无延迟 vs 1.5*Ts 数字延迟）
fig1 = figure('Name', 'Inner Current Loop Bode', 'Color', 'w');
bodeplot(T_i_nodelay, 'b--', T_i, 'r-', w_plot, opts);
legend('Ideal Continuous (No Delay)', 'Digital Control (1.5*Ts Delay)', 'Location', 'SouthWest');
title('Inner Current Loop Open-Loop Bode: Effect of 1.5*Ts Digital Delay');

% Fig 2: Buck 模式电压外环（满载 vs 10% 轻载）
fig2 = figure('Name', 'Buck Outer Voltage Loop Bode', 'Color', 'w');
bodeplot(T_v_full, 'b-', T_v_light, 'm--', w_plot, opts);
legend('100% Full Load (4.8 Ohm)', '10% Light Load (48 Ohm)', 'Location', 'SouthWest');
title('Buck Mode Outer Voltage Loop Open-Loop Bode (48V -> 24V)');

% Fig 3: 双向母线稳压外环（+120W 放电含 RHP 零点 vs -120W 充电）
fig3 = figure('Name', 'Bidirectional Bus Voltage Loop Bode', 'Color', 'w');
bodeplot(T_vb_dis, 'r-', T_vb_chg, 'g--', w_plot, opts);
legend('+120W Discharge (Boost, w/ RHP Zero)', '-120W Charge (Buck)', 'Location', 'SouthWest');
title('Bidirectional Bus Outer Voltage Loop Open-Loop Bode (24V <-> 48V)');

%% 9. 可选：保存图像到 waveforms/ 目录
if SAVE_FIGS
    waveforms_dir = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'waveforms');
    if ~exist(waveforms_dir, 'dir')
        mkdir(waveforms_dir);
    end
    saveas(fig1, fullfile(waveforms_dir, 'bode_inner_current_loop.png'));
    saveas(fig2, fullfile(waveforms_dir, 'bode_buck_outer_loop.png'));
    saveas(fig3, fullfile(waveforms_dir, 'bode_bidir_bus_loop.png'));
    fprintf('已保存 3 张伯德图到: %s\n', waveforms_dir);
end
