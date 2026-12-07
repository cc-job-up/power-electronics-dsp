# 第 1 周实战：同步双向 Buck-Boost 仿真启动包 (MATLAB R2023a)

本目录是 [6 周实战学习路线](../../docs/02-six-week-study-roadmap.md) 第 1~2 周的完整 MATLAB/Simulink 起步工程，目标拓扑为**低压同步双向半桥 Buck-Boost（24 V ↔ 48 V，120 W，20 kHz）**，与后续采购的 `TI LAUNCHXL-F280049C` + 低压双向功率板参数完全对齐。

---

## 一、快速开始（拿到代码后先跑通这 3 步）

1. 在本地电脑拉取最新仓库：
   ```bash
   git pull
   ```
2. 打开 **MATLAB R2023a**，将当前工作目录切换（`cd`）到本目录 `simulink/01_bidirectional_buck_boost`。
3. 在命令行依次运行以下 3 个脚本（**前两步不打开 Simulink 就能出全套伯德图与开关波形**）：
   ```matlab
   params_buck_boost        % 第 1 步：加载主电路与 PI 参数并打印理论指标
   design_bode_pi           % 第 2 步：画 3 张开环伯德图，计算 fc/PM/GM 与 Tustin 系数
   sim_buck_boost_check     % 第 3 步：跑 1 us 开关级纯 MATLAB 闭环校验（Buck 突加突卸 + 双向充放电）
   ```

> **提示**：如果想把伯德图和开关校验波形自动导出到 `../../waveforms/` 供简历作品集使用，将 `design_bode_pi.m` 和 `sim_buck_boost_check.m` 顶部的 `SAVE_FIGS = false;` 改为 `true` 即可。

### 预期输出参考值（运行结果应与下表一致）

| 校验项目 | 穿越频率 $f_c$ | 相位裕度 PM | 幅值裕度 GM | 关键工程现象 |
|---|---:|---:|---:|---|
| 电流内环（无延迟） | ~1143 Hz | ~81° | ∞ | 忽略 $1.5 T_s$ 延迟会严重高估裕度 |
| **电流内环（计入 $1.5 T_s$ 延迟）** | **~1143 Hz** | **~49.7°** | **~9.5 dB** | 满足 $45^\circ \sim 60^\circ$ 设计规范 |
| Buck 电压外环（100% 满载 4.8 Ω） | ~200 Hz | ~79° | ~17.1 dB | 内外环带宽比 ~5.7:1 |
| Buck 电压外环（10% 轻载 48 Ω） | ~211 Hz | ~70° | ~16.8 dB | 轻载仍保留充足裕度 |
| 双向母线外环（+120 W 放电 / 含 RHP 零点） | ~122 Hz | ~73° | ~14.0 dB | 远低于 Boost RHP 零点 $f_{\text{rhp}} \approx 1625\text{ Hz}$ |
| 双向母线外环（-120 W 充电） | ~126 Hz | ~75° | ~22.0 dB | 左半平面零点，裕度更充裕 |

纯开关级时域校验预期结果：
- **场景 1（Buck 48V → 24V）**：15 ms 软启动过冲约 `+0.7 V`，`2.5 A → 5.0 A` 突加满载跌落约 `1.45 V`（~6%），突卸负载过冲约 `1.6 V`。
- **场景 2（双向 24V ↔ 48V）**：`+120 W` 放电与 `-120 W` 充电稳态母线均稳定在 `48.00 V`，方向瞬间反转时电感电流在 `+5 A ↔ -5 A` 平滑过零，母线最大波动约 `±4 V`（~8%）。

---

## 二、主电路参数选型依据

- **额定工况**：$V_H = 48\text{ V}$，$V_L = 24\text{ V}$，$P_N = 120\text{ W}$，$I_{L,\text{rated}} = 5\text{ A}$，$D_{\text{nom}} = V_L / V_H = 0.50$，$f_{\text{sw}} = 20\text{ kHz}$（$T_s = 50\ \mu\text{s}$）。
- **电感 $L = 470\ \mu\text{H}$（DCR = $0.05\ \Omega$）**：
  $$\Delta i_L = \frac{V_L (1 - D_{\text{nom}})}{L f_{\text{sw}}} = \frac{24 \times 0.5}{470 \times 10^{-6} \times 20 \times 10^3} \approx 1.28\text{ A} \quad (25.5\%\text{ 纹波率})$$
  纹波率落在工程经验区间 $20\% \sim 30\%$ 内，既保证电流环信噪比，又不会让电感体积过大。
- **低压电容 $C_L = 680\ \mu\text{F}$（ESR = $0.025\ \Omega$）**：
  估算输出电压纹波 $\Delta v_L \approx \frac{\Delta i_L}{8 f_{\text{sw}} C_L} + \Delta i_L R_{\text{esr},L} \approx 44\text{ mV}$（$0.18\%$），LC 谐振频率 $f_{\text{LC}} \approx 281.5\text{ Hz}$。
- **高压母线电容 $C_H = 1000\ \mu\text{F}$（ESR = $0.025\ \Omega$）**：
  抑制 Boost 放电侧及能量方向突变时的母线电压跌落/尖峰。Boost 右半平面零点为：
  $$f_{\text{rhp}} = \frac{D_{\text{nom}}^2 R_{\text{bus}}}{2\pi L} \approx 1625\text{ Hz}$$
  因此母线外环带宽限制在 $122\text{ Hz} < f_{\text{rhp}} / 10$，避开右半平面零点引起的相位塌陷。

---

## 三、Simulink 手动搭建步骤（R2023a `Specialized Power Systems`）

在 MATLAB 中先运行 `params_buck_boost` 将所有变量写入 Workspace，然后新建空白 Simulink 模型开始搭建。推荐优先使用 **Simscape → Electrical → Specialized Power Systems（命令行输入 `powerlib` 打开）**，电力电子模块最直观、报错最少。

### 第 1~2 天：开环模型 `buck_boost_openloop.slx`（验证发波与纹波）

1. **放置求解器环境（最先放，绝不能漏）**：
   - 从 `powerlib` 拖入 `powergui`。
   - 双击 `powergui` → `Solver` 页：Simulation type 选 **`Discrete`**，Sample time 填 **`Ts_sim`**（即 `1e-6` s）。
2. **搭建同步半桥主电路**：
   - **高压母线侧（左）**：`DC Voltage Source` 设为 `V_H`（48 V），并联 `Series RLC Branch`（选 `RC` 或 `C` 设 `C_H`，电阻 `R_esr_H`）。
   - **半桥开关管（中）**：拖入 2 个 `MOSFET`（或 `IGBT/Diode`）：
     - 上管 `Q1`：**Drain (D) 接 48V 正极，Source (S) 接开关节点 SW**。
     - 下管 `Q2`：**Drain (D) 接开关节点 SW，Source (S) 接 GND**。
     - 双击 MOSFET 取消勾选 `Measurement port`（或留作观察，内部电阻默认 `1e-3` Ω 即可）。
   - **电感与低压负载侧（右）**：
     - 开关节点 `SW` → `Current Measurement`（**`+` 端朝向 SW，`-` 端朝向电感**，测正方向电流 $i_L$）→ `Series RLC Branch`（选 `RL`，设 `R = R_L`，`L = L`）→ 低压节点 `V_L_node`。
     - `V_L_node` 对 GND 并联：输出电容分支（`Series RLC Branch` 选 `RC`，`R = R_esr_L`，`C = C_L`）、纯阻性负载（`Series RLC Branch` 选 `R`，`R = R_load`）以及 `Voltage Measurement` 测输出电压。
3. **开环驱动信号（20 kHz 固定占空比 $D = 0.50$）**：
   - 拖入 `PWM Generator (DC-DC)`（在 `powerlib` 控制与测量库中），或者用 `Repeating Sequence`（时间 `[0, T_s/2, T_s]`，输出 `[0, 1, 0]`）与 `Constant`（`0.5`）通过 `Relational Operator (>=)` 比较生成上管 PWM，经过 `Logical Operator (NOT)` 生成下管互补 PWM（可接 `On/Off Delay` 设 `t_dead` 体会死区）。
4. **运行与验收**：
   - 仿真时间设为 `0.03` s，查看 `Scope`：稳态输出电压应约为 `23.8~24.0 V`，电感电流平均值 `5.0 A`、三角波峰峰值约 `1.28 A`。

### 第 3~5 天：离散双闭环模型 `buck_boost_dual_loop.slx`（接入 C 风格控制）

1. **在开环模型基础上删掉固定占空比 `Constant(0.5)`，加入数字控制延时链路**（极其重要，与理论 $1.5 T_s$ 对齐）：
   - 采样保持：将电压采样 `v_meas` 和电流采样 `i_meas` 各经过一个 **`Zero-Order Hold`**（Sample time 设为 **`T_s`**）。
   - 计算延迟：在控制器输出的占空比 `d_top` 之后串联一个 **`Unit Delay`**（Sample time 设为 **`T_s`**），模拟 DSP 本周期采样计算、下一周期才更新 ePWM 影子寄存器的 `1*T_s` 计算延迟。
2. **插入 C 风格控制器**：
   - 拖入 `User-Defined Functions → MATLAB Function` 模块，双击打开编辑器。
   - 直接把本目录下 [`c_style_dual_loop_ctrl.m`](c_style_dual_loop_ctrl.m) 的全部代码覆盖粘贴进去保存。
   - 输入端口接入：
     - `v_ref` ← `Constant(V_L)`
     - `v_meas` ← ZOH 后的 `v_out`
     - `i_meas` ← ZOH 后的 `i_L`
     - `enable` ← `Constant(1)`
     - `mode` ← `Constant(0)`（Buck 稳压模式）
   - 输出 `d_top` 经过 `Unit Delay(T_s)` 送入 PWM 比较器（三角载波频率 `f_sw = 20 kHz`，幅值 `[0, 1]`）。
3. **加入突加/突卸负载测试**：
   - 在输出侧保留一条 `R_load_half (9.6 Ω)` 常接支路，再并联一条受 `Breaker`（`Ideal Switch` 或 `Breaker`）控制的 `R_load_half (9.6 Ω)` 支路。
   - `Breaker` 在 `t = 0.035` s 闭合（并联后总负载 `4.8 Ω` 满载），在 `t = 0.055` s 断开（回到 `9.6 Ω` 半载）。
4. **验收**：对比 Simulink 波形与 `sim_buck_boost_check.m` 场景 1 波形，两者的软启动过程、突加跌落（~1.45 V）与突卸过冲（~1.6 V）应基本吻合。

### 第 6~7 天（延伸至第 2 周）：双向充放电无缝切换模型 `buck_boost_bidir.slx`

1. **改造主电路端口**：
   - 高压侧（48 V）：保留 `C_H` 稳压电容（初始电容电压设为 `V_H = 48 V`），移除 48 V 理想电压源，改为一个 `Controlled Current Source`（从母线正极抽流 `i_bus`），并用 `Step` 或 `Signal Builder` 给定 `0~30 ms` 抽流 `+2.5 A`（放电 +120 W），`30~60 ms` 注入 `-2.5 A`（充电 -120 W），`60~80 ms` 切回 `+2.5 A`。
   - 低压侧（24 V）：直接挂 `DC Voltage Source(V_L = 24 V)` 模拟电池。
   - **电流表极性保持一致**：`+` 端朝 24 V 电池侧，`-` 端朝开关节点 `SW`（正电流表示电池向母线放电）。
2. **切换控制器模式**：
   - `MATLAB Function` 端口 `v_ref` 设为 `Constant(V_H)`，`v_meas` 接母线 `V_bus`，`mode` 改为 **`Constant(1)`**。
   - 运行 `0.08` s，验证电流在 `+5 A ↔ -5 A` 平滑过零，母线稳定在 `48 V`。

---

## 四、Simulink R2023a 新手必避的 5 个坑

1. **忘记放 `powergui` 或用了变步长连续求解器**：
   不放 `powergui` 直接报错；用连续步长在高频 PWM 处会极慢或发散。务必设 `Discrete` + `Ts_sim = 1e-6`。
2. **没有在控制输出后加 `Unit Delay(T_s)` 导致代数环报错**：
   电流采样直接进控制器再直接控开关会产生代数环（Algebraic Loop），且丢失了 DSP 真实存在的 1 拍计算延迟，加 `Unit Delay(T_s)` 一举两得。
3. **MOSFET 体二极管方向接反**：
   `Specialized Power Systems` 的 MOSFET 内部反并联二极管是从 `S → D`。如果上下管接反，48 V 电源会直接通过体二极管短路。牢记：**上管 D 接正、S 接 SW；下管 D 接 SW、S 接 GND**。
4. **电流传感器反接导致闭环发散**：
   如果电感电流测量表反接，负反馈瞬间变成正反馈，占空比会直接撞到 `0.05` 或 `0.95` 死区。运行前先开环检查电感电流方向与期望正方向一致。
5. **只做连续仿真忽略 $1.5 T_s$ 延迟**：
   用纯连续 PI 整定出 `fc = 2 kHz` 看似稳定，一旦离散化或上 DSP 就会振荡（相位裕度被 `1.5*Ts` 吃掉 54°）。请用 `design_bode_pi.m` 看清延迟对比图。

---

## 五、本周产出与截图归档规范

跑通后请将关键图像保存到 `../../waveforms/`，建议命名：
- `bode_inner_current_loop.png`（电流内环伯德图对比）
- `bode_buck_outer_loop.png`（Buck 外环伯德图）
- `bode_bidir_bus_loop.png`（双向母线外环伯德图）
- `sim_buck_load_step.png`（Buck 软启动 + 突加突卸开关级波形）
- `sim_bidir_charge_discharge.png`（双向充放电平滑切换波形）

完成验证后记得把你自己搭建的 `.slx` 文件（不要提交 `.slxc` 或 `slprj/` 缓存文件夹）与更新后的 `PROGRESS.md` 一并提交到 GitHub！
