# 第 1 周 · 第 1 步统一学习指南：同步双向 Buck-Boost 建模与 F280049C 发波起步

> **定位说明**：你目前已完成 MATLAB R2023a 与 CCS 套件安装，并已下单原装 `LAUNCHXL-F280049C`。本指南把仓库里已经准备好的**两套 Simulink 仿真启动包**和**新增的 C2000 分层代码骨架**串成一条清晰路线，避免多目录迷路。

---

## 一、仓库目录分工（先认路，再动手）

| 目录 | 定位与规格 | 与谁对齐 / 何时做 |
| :--- | :--- | :--- |
| [01_bidirectional_buck_boost](file:///home/antigravity/cc-job-up/power-electronics-dsp/simulink/01_bidirectional_buck_boost/README.md) | **【第 1 步主线 · 先做这个】**<br>低压同步双向 Buck-Boost（`24V ↔ 48V / 120W / 20 kHz`） | 与下方 C2000 骨架参数 **100% 一致**，方便后续接低压单板/RC 闭环和功率板联调 |
| [week1_bidir_buck_boost](file:///home/antigravity/cc-job-up/power-electronics-dsp/simulink/week1_bidir_buck_boost/README.md) | **【进阶光储母线版 · 简历主力】**<br>高压直流母线双向 Buck-Boost（`200V ↔ 400V / 2 kW / 20 kHz`） | 跑通上面低压主线后再跑这套；其 `README.md` Step 5 附带 **`LAUNCHXL-F280049C` 10 分钟开箱验板清单** |
| [week01_epwm_skeleton](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/README.md) | **【C2000 硬件与主机代码骨架】**<br>3 层工业架构（`ctrl/` + `app/` + `hal/` + `tests/`） | 面向 `LAUNCHXL-F280049C`，在 CCS 导入跑通 `ePWM` 互补发波 + 500 ns 死区 + `TZ1` 硬件封波 |

---

## 二、第 1 步立刻可执行的 3 个动作

### 动作 1：在 MATLAB 跑通频域整定与开关校验（15 分钟）

在 Windows 电脑拉取最新仓库（`git pull`）后，打开 MATLAB R2023a，将工作目录切换到 `simulink/01_bidirectional_buck_boost`，依次运行：

```matlab
params_buck_boost        % 加载主电路 (48V->24V/120W, L=470uH, C_L=680uF) 与双闭环 PI 参数
design_bode_pi           % 画 3 张开环伯德图，计算 fc/PM/GM 与 Tustin 差分系数
sim_buck_boost_check     % 跑 1 us 开关级纯 MATLAB 闭环校验（Buck 突加突卸 + 双向充放电切换）
```

**验收核对指标**：
- **电流内环（计入 $1.5 T_s$ 延时）**：$f_{ci} \approx 1143\text{ Hz}$，相位裕度 $\text{PM} \approx 49.7^\circ$，幅值裕度 $\text{GM} \approx 9.5\text{ dB}$（不计延时时 PM 高达 $\sim 81^\circ$，直观看到延迟吃掉了约 $31^\circ$ 相位）。
- **Buck 电压外环**：100% 满载（$4.8\ \Omega$）下 $f_{cv} \approx 200\text{ Hz}$，$\text{PM} \approx 79^\circ$；10% 轻载下 $\text{PM} \approx 70^\circ$。
- **开关级动态校验**：15 ms 软启动过冲约 `+0.7 V`；`2.5 A → 5.0 A` 突加满载跌落约 `1.45 V`；双向 `24V ↔ 48V` 切换时电感电流在 `+5 A ↔ -5 A` 平滑过零。
- **留存作品集素材**：把 `design_bode_pi.m` 与 `sim_buck_boost_check.m` 顶部的 `SAVE_FIGS` 改为 `true` 再跑一次，自动导出图像到 `waveforms/`。

> 完成这套后，再切到 `simulink/week1_bidir_buck_boost` 跑一遍 `design_bidir_buck_boost`，对比 `400 V` 光储母线下的参数与 RHPZ 零点处理思路。

---

### 动作 2：在 Simulink 搭通 `powergui` 离散 1 μs 开关模型（60 分钟）

严格按照 [01_bidirectional_buck_boost/README.md](file:///home/antigravity/cc-job-up/power-electronics-dsp/simulink/01_bidirectional_buck_boost/README.md) 第三节动手搭建：
1. **先搭开环（`buck_boost_openloop.slx`）**：`powergui` 设为 `Discrete`（`Ts_sim = 1e-6`），固定占空比 `D = 0.50`、20 kHz 载波，确认稳态输出约 `23.8~24.0 V`、电感电流呈 `1.28 A` 峰峰值三角波。
2. **再接 20 kHz 离散双闭环（`buck_boost_dual_loop.slx`）**：
   - 电压/电流采样先过 `Zero-Order Hold(T_s)`（$0.5 T_s$ 延迟）；
   - `MATLAB Function` 贴入 [c_style_dual_loop_ctrl.m](file:///home/antigravity/cc-job-up/power-electronics-dsp/simulink/01_bidirectional_buck_boost/c_style_dual_loop_ctrl.m) 代码；
   - 控制器输出 `d_top` 串联 `Unit Delay(T_s)`（$1.0 T_s$ 计算装载延迟）再送进 PWM 比较器；
   - 加 `Breaker` 在 `t = 0.035 s` / `0.055 s` 做半载 ↔ 满载突加突卸，波形与 `sim_buck_boost_check` 交叉验证。

---

### 动作 3：吃透 C2000 分层骨架并在 CCS 编通（45 分钟）

打开并研读 [c2000-code/week01_epwm_skeleton](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/README.md)：
1. **理解 3 层工业架构**（参数已在 [ctrl_pi.h](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/ctrl/ctrl_pi.h) 中与 `params_buck_boost.m` 对齐为 `Kp_i=0.065, Ki_i=90, Kp_v=0.90, Ki_v=550`）：
   - **算法层** [ctrl_pi.c](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/ctrl/ctrl_pi.c)：Tustin 梯形积分 + 条件积分抗饱和 + 15 ms 软启动斜坡；
   - **应用状态机层** [app_sm.c](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/app/app_sm.c)：`INIT -> IDLE -> SOFT_START -> RUN -> FAULT` 与 OVP/OCP/硬件 TZ1 故障锁存；
   - **硬件驱动层** [hal_epwm_f28004x.c](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/hal/hal_epwm_f28004x.c)：100 MHz 时钟下 `TBPRD = 2500` Up-Down 对称发波（20 kHz）、`AHC` 模式 `50 ticks`（500 ns）死区、`GPIO12 -> Input X-BAR INPUT1 -> TZ1` 硬件封波。
2. **板卡未到货前**：在 CCS 中导入 C2000Ware 的 `empty_driverlib_project`，把 `ctrl/`、`app/`、`hal/` 和 [main_f28004x_template.c](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/main_f28004x_template.c) 合入工程先**零报错编译通过**；如有 MinGW `gcc` 也可在 PC 跑一遍 [test_host_sim.c](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/tests/test_host_sim.c)。
3. **板卡到货后**：先按 [week1_bidir_buck_boost/README.md](file:///home/antigravity/cc-job-up/power-electronics-dsp/simulink/week1_bidir_buck_boost/README.md) Step 5 完成 10 分钟 XDS110 验板与 `led_ex1_blinky` 闪灯，随后下载 `WEEK1_OPEN_LOOP_EPWM_TEST = 1` 的工程，用示波器拍下 **GPIO0/GPIO1 互补方波、500 ns 死区、以及 GPIO12 拉低后 TZ1 瞬间封波**照片存入 `waveforms/`。

---

## 三、30 分钟控制理论速通卡片

1. **同步 Buck 小信号模型与为什么“先内环后外环”**：
   - 输出阻抗（电容 + 负载并联）：
     $$Z_{out}(s) = R \parallel \left(r_C + \frac{1}{sC}\right) = \frac{R(1 + s r_C C)}{1 + s(R + r_C)C}$$
   - 控制到电感电流传函（一阶主导，高频呈现 $-20\text{ dB/dec}$、相位接近 $-90^\circ$）：
     $$G_{id}(s) = \frac{\hat{i}_L(s)}{\hat{d}(s)} = \frac{V_{in}}{sL + r_L + Z_{out}(s)}$$
   - 电流到输出电压传函：$G_{vi}(s) = Z_{out}(s)$。
   - 双闭环把二阶对象拆成**两个近似一阶环节串级**，内环带宽取外环的 **5~10 倍**（本工程为 $1143 / 200 \approx 5.7$ 倍），外环动作时内环可近似等效为受控电流源，同时电感电流天然受限流保护。

2. **$1.5 T_s$ 数字控制延时从哪来？**
   - **采样保持延时（ZOH）$= 0.5 T_s$**；
   - **ADC 转换 + 中断运算 + 影子寄存器等到下一周期装载 $= 1.0 T_s$**；
   - 合计相位滞后：
     $$\Delta\phi(f_c) = 360^\circ \cdot f_c \cdot 1.5 T_s$$
   - 以本步 $T_s = 50\ \mu\text{s}$、电流环 $f_{ci} = 1143\text{ Hz}$ 计算：$\Delta\phi = 360^\circ \times 1143 \times 75\times 10^{-6} \approx 30.9^\circ$。这就是为什么数字控制穿越频率通常控制在 $f_{sw}/10$ 以内。

3. **手推连续 PI → 离散差分方程与抗积分饱和**：
   - 连续域：$G_c(s) = K_p + \frac{K_i}{s}$
   - **后向欧拉**（$s \leftarrow \frac{1 - z^{-1}}{T_s}$）：
     $$u[k] = K_p e[k] + I[k], \quad I[k] = I[k-1] + K_i T_s e[k]$$
   - **Tustin 双线性变换**（$s \leftarrow \frac{2}{T_s}\frac{1 - z^{-1}}{1 + z^{-1}}$，精度更高）：
     $$u[k] = K_p e[k] + I[k], \quad I[k] = I[k-1] + \frac{K_i T_s}{2}\bigl(e[k] + e[k-1]\bigr)$$
   - **条件积分抗饱和（Clamping）**：当计算输出超出 `[out_min, out_max]` 且积分增量继续把输出推向饱和侧时，**冻结积分累加**，避免大阶跃或软启动结束时发生严重超调。

---

## 四、5 道第 1 步高频面试自测题

1. **为什么 C2000 电源发波普遍采用 Up-Down 对称计数模式，而不是单纯 Up 向上计数？**
   - *要点*：Up-Down 对称发波使 PWM 关于 `CTR=0` 与 `CTR=TBPRD` 中心对称；**电感电流纹波中点恰好等于平均电流**，因此在 `CTR=0`（或 `TBPRD`）触发 ADC 采样可直接采到无开关毛刺的平均电流，天然避开开关管开通瞬间的 $di/dt$ 尖峰。
2. **死区时间（Dead-Band）设太小或太大会有什么后果？本工程怎么配？**
   - *要点*：太小会造成上下管直通炸管；太大会导致体二极管续流时间变长、损耗增大、有效占空比损失及波形畸变。本工程在 `100 MHz` EPWMCLK 下用 `AHC` 互补模式，设 `RED = FED = 50 ticks`（`500 ns`）。
3. **有了软件过流保护（ISR 判断 `i_meas > I_OCP`），为什么还必须配硬件 Trip Zone（TZ）封波？**
   - *要点*：软件过流受限于 ADC 周期与中断延迟（几十微秒），面对桥臂直通或电感饱和短路根本来不及；**TZ 模块是纯硬件组合逻辑**，外部比较器拉低 `TZ1` 后**绕过 CPU 和死区模块在纳秒~微秒级强制将 PWM 引脚拉低并锁存（OST）**。
4. **$1.5 T_s$ 延迟为什么会限制环路带宽？工程上如何减小数字延迟？**
   - *要点*：延迟贡献线性相移 $-360^\circ f \cdot 1.5 T_s$，穿越频率越高相位裕度损耗越严重。工程上可通过提高开关频率、采用**双采样双更新**（在 `CTR=0` 和 `CTR=TBPRD` 各采算一次，把延迟压缩到约 $0.75 T_s$）或优化装载时机来改善。
5. **只限幅 PI 输出而不做抗积分饱和（Anti-Windup）会发生什么？怎么手写？**
   - *要点*：输出饱和期间误差若仍同号，积分器会持续累积到很大数值；当采样回到目标附近时积分难以快速退去，导致严重电压超调或震荡。常用**条件积分法（Clamping）**或**反算追踪法（Back-Calculation）**，直接参考 [ctrl_pi.c](file:///home/antigravity/cc-job-up/power-electronics-dsp/c2000-code/week01_epwm_skeleton/ctrl/ctrl_pi.c)。
