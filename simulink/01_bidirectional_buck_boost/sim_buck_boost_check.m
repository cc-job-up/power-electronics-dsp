%% 同步双向 Buck-Boost 纯 MATLAB 开关级闭环验证脚本 (MATLAB R2023a)
% 功能：
%   无需打开 Simulink 即可用 1 us 开关级物理步长 + 20 kHz 离散控制 + 1 拍计算延迟
%   直接验证 c_style_dual_loop_ctrl.m 的时域波形与动态指标：
%     场景 1 (mode=0): Buck 48V -> 24V 软启动 + 半载/满载突加与突卸
%     场景 2 (mode=1): 双向 24V <-> 48V 母线稳压 + 放电(+120W)/充电(-120W) 无缝切换

clear c_style_dual_loop_ctrl;
params_buck_boost;

% 将下面设为 true，可自动将 2 张时域验证波形图保存为 PNG 到 ../../waveforms/
SAVE_FIGS = false;

t_total   = 0.080;                      % 每个场景仿真总时长 80 ms
N_pwm     = round(t_total / T_s);       % 开关周期总数 (1600)
sub_steps = round(T_s / Ts_sim);        % 每个开关周期内仿真步数 (50)
dt        = T_s / sub_steps;            % 实际积分步长 (1 us)
N_pts     = N_pwm * sub_steps;          % 总记录点数 (80000)

%% ========================================================================
%  场景 1：Buck 模式 (48V -> 24V) 软启动 + 负载突加/突卸
% =========================================================================
v_c        = 0.0;
i_L        = 0.0;
d_top_next = 0.0;

% 复位控制器内部持久变量
c_style_dual_loop_ctrl(V_L, 0.0, 0.0, 0, 0);

t1_log    = zeros(N_pts, 1);
v1_log    = zeros(N_pts, 1);
i1_log    = zeros(N_pts, 1);
iref1_log = zeros(N_pts, 1);
vref1_log = zeros(N_pts, 1);
d1_log    = zeros(N_pts, 1);

idx = 1;
for k = 1:N_pwm
    t_k = (k - 1) * T_s;
    if (t_k >= 0.035) && (t_k < 0.055)
        Rl = R_load;            % 35~55 ms: 100% 满载 (5.0 A)
    else
        Rl = R_load_half;       % 0~35 ms, 55~80 ms: 50% 半载 (2.5 A)
    end

    % 1 拍数字计算延迟：本开关周期执行上一周期计算出的占空比
    d_applied = d_top_next;

    % 周期起点采样（ZOH）
    v_meas = (v_c + i_L * R_esr_L) / (1.0 + R_esr_L / Rl);
    i_meas = i_L;

    % 运行 20 kHz 离散双闭环控制器
    [d_top_next, ~, i_ref_k, v_ref_k] = c_style_dual_loop_ctrl(V_L, v_meas, i_meas, 1, 0);

    % 开关级物理积分（上管导通 on_steps 步，其余下管续流）
    on_steps = round(d_applied * sub_steps);
    for m = 1:sub_steps
        if m <= on_steps
            v_sw = V_H;
        else
            v_sw = 0.0;
        end
        v_out = (v_c + i_L * R_esr_L) / (1.0 + R_esr_L / Rl);
        i_L   = i_L + ((v_sw - R_L * i_L - v_out) / L) * dt;
        v_c   = v_c + ((i_L - v_out / Rl) / C_L) * dt;

        t1_log(idx)    = t_k + (m - 1) * dt;
        v1_log(idx)    = v_out;
        i1_log(idx)    = i_L;
        iref1_log(idx) = i_ref_k;
        vref1_log(idx) = v_ref_k;
        d1_log(idx)    = d_applied;
        idx = idx + 1;
    end
end

% 提取场景 1 关键指标
idx_ss1      = (t1_log >= 0.033) & (t1_log < 0.035);
idx_start1   = (t1_log < 0.035);
idx_step1    = (t1_log >= 0.035) & (t1_log < 0.055);
idx_unload1  = (t1_log >= 0.055);

V_ss_buck    = mean(v1_log(idx_ss1));
start_ov     = max(v1_log(idx_start1)) - V_L;
step_dip     = V_L - min(v1_log(idx_step1));
unload_spike = max(v1_log(idx_unload1)) - V_L;

fprintf('--- 场景 1 校验结果: Buck 48V -> 24V (15ms软启动 + 2.5A<->5A突加突卸) ---\n');
fprintf('  稳态输出电压 V_ss   = %.3f V (目标 %.1f V)\n', V_ss_buck, V_L);
fprintf('  软启动过冲          = %.3f V (%.2f%%)\n', start_ov, 100*start_ov/V_L);
fprintf('  突加满载跌落        = %.3f V (%.2f%%)\n', step_dip, 100*step_dip/V_L);
fprintf('  突卸负载过冲        = %.3f V (%.2f%%)\n\n', unload_spike, 100*unload_spike/V_L);

fig_buck = figure('Name', 'Scenario 1: Buck 48V->24V Verification', 'Color', 'w');
subplot(4,1,1);
plot(t1_log*1e3, v1_log, 'b', t1_log*1e3, vref1_log, 'r--', 'LineWidth', 1.1);
grid on; ylabel('Voltage (V)'); legend('V_{out}', 'V_{ref\_ramp}', 'Location', 'SouthEast');
title('Scenario 1: Buck 48V -> 24V Soft-Start & Load Step (2.5A <-> 5.0A)');

subplot(4,1,2);
plot(t1_log*1e3, i1_log, 'b', t1_log*1e3, iref1_log, 'r--', 'LineWidth', 1.0);
grid on; ylabel('Current (A)'); legend('i_L', 'i_{ref}', 'Location', 'NorthEast');

subplot(4,1,3);
plot(t1_log*1e3, d1_log, 'k', 'LineWidth', 1.1);
grid on; ylabel('Duty d_{top}'); ylim([0 1]);

subplot(4,1,4);
idx_zoom = (t1_log >= 0.0340) & (t1_log <= 0.0343);
plot(t1_log(idx_zoom)*1e3, i1_log(idx_zoom), 'b', 'LineWidth', 1.2);
grid on; xlabel('Time (ms)'); ylabel('i_L zoom (A)');
title('Zoomed Steady-State Inductor Current Switching Ripple (34.0 - 34.3 ms)');

%% ========================================================================
%  场景 2：双向直流母线稳压模式 (24V <-> 48V) 充放电方向瞬态切换
% =========================================================================
v_h_cap    = V_H;               % 48V 母线已完成预充
i_L        = 0.0;
d_bot_next = 1.0 - D_nom;       % 0.50
i_to_bus   = 0.0;

% 复位控制器为 mode=1
c_style_dual_loop_ctrl(V_H, V_H, 0.0, 0, 1);

t2_log    = zeros(N_pts, 1);
v2_log    = zeros(N_pts, 1);
i2_log    = zeros(N_pts, 1);
iref2_log = zeros(N_pts, 1);
d2_log    = zeros(N_pts, 1);
ibus_log  = zeros(N_pts, 1);

idx = 1;
for k = 1:N_pwm
    t_k = (k - 1) * T_s;
    if (t_k < 0.030) || (t_k >= 0.060)
        i_bus = 2.5;            % 放电 +120W (电池 24V -> 母线 48V)
    else
        i_bus = -2.5;           % 充电 -120W (母线 48V -> 电池 24V)
    end

    % 1 拍数字计算延迟
    d_bot_applied = d_bot_next;
    d_top_applied = 1.0 - d_bot_applied;

    % 周期起点采样（ZOH）
    v_meas = v_h_cap + R_esr_H * (i_to_bus - i_bus);
    i_meas = i_L;

    % 运行 20 kHz 离散双闭环控制器 (mode = 1)
    [~, d_bot_next, i_ref_k, ~] = c_style_dual_loop_ctrl(V_H, v_meas, i_meas, 1, 1);

    % 开关级物理积分：下管 Q2 导通 q2_steps 步 (v_sw=0)，上管 Q1 导通其余步 (v_sw=v_h)
    q2_steps = round(d_bot_applied * sub_steps);
    for m = 1:sub_steps
        if m <= q2_steps
            i_to_bus = 0.0;
            i_ch     = i_to_bus - i_bus;
            v_h      = v_h_cap + R_esr_H * i_ch;
            v_sw     = 0.0;
        else
            i_to_bus = i_L;
            i_ch     = i_to_bus - i_bus;
            v_h      = v_h_cap + R_esr_H * i_ch;
            v_sw     = v_h;
        end
        i_L     = i_L + ((V_L - R_L * i_L - v_sw) / L) * dt;
        v_h_cap = v_h_cap + (i_ch / C_H) * dt;

        t2_log(idx)    = t_k + (m - 1) * dt;
        v2_log(idx)    = v_h;
        i2_log(idx)    = i_L;
        iref2_log(idx) = i_ref_k;
        d2_log(idx)    = d_top_applied;
        ibus_log(idx)  = i_bus;
        idx = idx + 1;
    end
end

% 提取场景 2 关键指标
idx_dis_ss = (t2_log >= 0.025) & (t2_log < 0.030);
idx_chg_ss = (t2_log >= 0.055) & (t2_log < 0.060);
idx_trans  = (t2_log >= 0.015);

V_bus_dis  = mean(v2_log(idx_dis_ss));
V_bus_chg  = mean(v2_log(idx_chg_ss));
bus_dip    = V_H - min(v2_log(idx_trans));
bus_spike  = max(v2_log(idx_trans)) - V_H;

fprintf('--- 场景 2 校验结果: 双向 24V <-> 48V 母线稳压 (+120W <-> -120W) ---\n');
fprintf('  放电稳态母线 V_dis  = %.3f V (目标 %.1f V)\n', V_bus_dis, V_H);
fprintf('  充电稳态母线 V_chg  = %.3f V (目标 %.1f V)\n', V_bus_chg, V_H);
fprintf('  方向切换最大跌落    = %.2f V (%.2f%%)\n', bus_dip, 100*bus_dip/V_H);
fprintf('  方向切换最大过冲    = %.2f V (%.2f%%)\n\n', bus_spike, 100*bus_spike/V_H);

fig_bidir = figure('Name', 'Scenario 2: Bidirectional 24V<->48V Bus Regulation', 'Color', 'w');
subplot(3,1,1);
plot(t2_log*1e3, v2_log, 'b', [0 t_total*1e3], [V_H V_H], 'r--', 'LineWidth', 1.1);
grid on; ylabel('Bus Voltage (V)'); legend('V_{bus}', 'V_{ref} (48V)', 'Location', 'SouthEast');
title('Scenario 2: Bidirectional 24V <-> 48V Bus Regulation (+120W Discharge <-> -120W Charge)');

subplot(3,1,2);
plot(t2_log*1e3, i2_log, 'b', t2_log*1e3, iref2_log, 'r--', t2_log*1e3, ibus_log, 'g:', 'LineWidth', 1.1);
grid on; ylabel('Current (A)'); legend('i_L (24V side)', 'i_{ref}', 'i_{bus} (48V load)', 'Location', 'NorthEast');

subplot(3,1,3);
plot(t2_log*1e3, d2_log, 'k', 'LineWidth', 1.1);
grid on; xlabel('Time (ms)'); ylabel('Duty d_{top}'); ylim([0 1]);

%% 可选：保存图像到 waveforms/ 目录
if SAVE_FIGS
    waveforms_dir = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'waveforms');
    if ~exist(waveforms_dir, 'dir')
        mkdir(waveforms_dir);
    end
    saveas(fig_buck,  fullfile(waveforms_dir, 'sim_buck_load_step.png'));
    saveas(fig_bidir, fullfile(waveforms_dir, 'sim_bidir_charge_discharge.png'));
    fprintf('已保存 2 张开关级校验波形图到: %s\n', waveforms_dir);
end
