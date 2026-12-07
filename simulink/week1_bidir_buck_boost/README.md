# 第 1 周任务：同步双向 Buck-Boost 仿真与环路整定指南

> 本任务 **0 硬件依赖**，在你等待 `LAUNCHXL-F280049C` 顺丰快递的 2 天内就可以直接跑通，并立即产出第一批能放进简历与作品集的 **伯德图 + 双闭环充放电切换波形**。

---

## 0. 为什么选这组参数？（200 V 电池 ↔ 400 V 直流母线，2 kW，20 kHz）

这套电压等级不是随便拍的，而是直接对齐 **第 1～5 周的完整光储系统**：
* **本周（第 1 周）**：储能侧 `200 V ↔ 400 V` 双向 DC-DC（稳态占空比 $D_2 = 0.5$，Boost 放电与 Buck 充电对称性最好）；
* **第 2～3 周**：母线后级直接挂 `400 V DC → 220 V/50 Hz AC` 单相逆变器；
* **第 4～5 周**：母线前级再挂 `PV Boost MPPT` 直流源，瞬间拼成一份**完整的 400 V 共直流母线光储系统项目**写进简历！

---

## Step 0：5 分钟确认软件环境

1. **MATLAB/Simulink**：在 MATLAB 命令行输入 `ver`，确认列表里有：
   * `Simscape Electrical`（电力电子器件库）
   * `Control System Toolbox`（画伯德图、`margin`、`c2d`）
2. **TI CCS 工具链**（确认电脑里已装好这 3 个配套软件，没装顺手下载）：
   * `C2000Ware`（驱动库与官方例程）
   * `SysConfig`（独立版或随 CCS 内置的图形化引脚配置工具）
   * `VOFA+`（免费串口波形上位机，板子到了立刻能用）

---

## Step 1：运行频域整定脚本，生成伯德图（10 分钟）

在 MATLAB 中把当前工作目录切换到本文件夹 `simulink/week1_bidir_buck_boost`，命令行直接运行：

```matlab
design_bidir_buck_boost
```

### 预期输出结果（用于核对是否正常）
* **主电路特征**：稳态下管占空比 $D_2 = 0.50$，额定电感电流 $I_L = 10\text{ A}$，电流纹波 $\Delta I_L = 2.5\text{ A}$ (25%)，Boost 满载右半平面零点 $f_{\text{rhpz}} \approx 1591.5\text{ Hz}$。
* **电流内环**：$K_{pi} \approx 0.03741,\ K_{ii} \approx 35.26$
  * 穿越频率 $f_{ci} \approx 1200\text{ Hz}$，相位裕度 $\text{PM}_i \approx 50.9^\circ$，幅值裕度 $\text{GM}_i \approx 8.7\text{ dB}$。
* **电压外环**：$K_{pv} \approx 0.66357,\ K_{iv} \approx 104.23$
  * Boost 放电满载：穿越频率 $f_{cv} \approx 120\text{ Hz}$，相位裕度 $\text{PM}_v \approx 75.5^\circ$，幅值裕度 $\text{GM}_v \approx 16.5\text{ dB}$；
  * 空载与 Buck 充电工况均保持稳定（$\text{PM}_v \approx 76^\circ\sim 78^\circ$）。
* 命令行还会直接打印好 `#define B0_I / B1_I / B0_V / B1_V` 宏，两周后直接粘进 CCS 工程。
* 弹出的两张伯德图会自动保存为：
  * `waveforms/w1_bode_inner_current.png`
  * `waveforms/w1_bode_outer_voltage.png`

---

## Step 2：在 Simulink 搭建开关级仿真模型 `bidir_buck_boost.slx`

运行完 Step 1 后，MATLAB 工作区里已经有了 `Vbat`、`L`、`C_bus`、`Ts`、`Kpv`、`Kiv`、`Kpi`、`Kii` 等全部变量，可以直接在 Simulink 模块参数框里填变量名。

### 1. 环境与求解器设置（必设，否则会卡顿或波形畸变）
* 放入 **`powergui`** 模块：Simulation type 选 **`Discrete`**，Sample time 设为 **`1e-6`**（1 μs，保证 20 kHz 开关周期内有 50 个仿真步长，500 ns 死区也能大致分辨；若需更精细观察死区可设 `5e-7`）。
* 仿真参数（`Ctrl+E`）：Stop time = **`0.15`**，Solver 选 **`Fixed-step / discrete (no continuous states)`**，步长 **`1e-6`**（与 `powergui` 一致）。

### 2. 主电路搭接（Simscape Electrical → Specialized Power Systems）
1. **电池侧直流源**：`DC Voltage Source`，电压 `Vbat` (`200 V`)；
2. **功率电感**：`Series RLC Branch`，Branch type 选 `RL`，`R = R_L` (`0.1 Ω`)，`L = L` (`2.0e-3 H`)；
3. **同步半桥开关管**：2 个 `MOSFET`（或 `IGBT/Diode`）：
   * **上管 $S_1$**：漏极接 400 V 母线正极，源极接电感右侧（SW 节点）；
   * **下管 $S_2$**：漏极接 SW 节点，源极接母线负极 GND；
4. **直流母线支撑电容**：`Series RLC Branch`，Branch type 选 `C`，`C = C_bus` (`470e-6 F`)，**双击勾选 `Set initial capacitor voltage` 并设为 `200`（`Vbat`）**，模拟上电前体二极管自然预充，避免第 0 秒大电流冲击；
5. **双向负载/光伏扰动支路**：在 400 V 母线两端并联一个 **`Controlled Current Source`**，方向为**从母线正极抽流到负极**，用 `Step` 或 `Repeating Sequence Stair` 给定电流波形：
   * `t = 0.00 ~ 0.04 s`：`+1 A`（轻载 400 W，完成软启动稳态）；
   * `t = 0.04 ~ 0.08 s`：阶跃至 **`+5 A`**（Boost 满载 2 kW 放电）；
   * `t = 0.08 ~ 0.12 s`：阶跃至 **`-5 A`**（模拟前级光伏倒灌 2 kW，系统自动无缝切换为 Buck 给电池充电！）；
   * `t = 0.12 ~ 0.15 s`：切回 **`+5 A`**。
6. **电压/电流传感器**：接出 `v_bus`、`v_bat`（可用常数 `200` 或电压表）和电感电流 `i_L`（**注意电流表正方向：从电池正极流向 SW 开关节点为正**）。

### 3. DSP 真实离散控制链路（体现工程味的关键！）
1. **模拟 20 kHz 采样**：将测量到的 `v_bus`、`i_L`、`v_bat` 先经过 **`Zero-Order Hold`**（Sample time = `Ts`，即 `50e-6`）；
2. **接入控制器**：拖入 **`MATLAB Function`** 模块，双击把 [bidir_controller_step.m](file:///home/antigravity/cc-job-up/power-electronics-dsp/simulink/week1_bidir_buck_boost/bidir_controller_step.m) 的代码完整粘贴进去：
   * 输入端口：`v_bus, i_L, v_bat, enable (=1), v_bus_target (=400), Ts, Kpv, Kiv, Kpi, Kii`；
   * 输出端口：`d2_cmd, i_ref, v_ref_out, state_out, fault_flag`；
3. **模拟 1 拍数字计算延时（关键！）**：将控制器输出的 `d2_cmd` 经过一个 **`Unit Delay`**（Sample time = `Ts`，Initial condition = `0`）后再送给 PWM 比较器——这样 **ZOH ($0.5T_s$) + Unit Delay ($1.0T_s$)** 就 1:1 复现了 DSP 真实的 $1.5T_s$ 延时！
4. **互补 PWM + 死区生成**：
   * 用 `Repeating Sequence` 生成 `20 kHz` 三角载波（时间 `[0, Ts/2, Ts]`，幅值 `[0, 1, 0]`）；
   * 下管 $S_2$ 门极：`d2_cmd >= carrier`；
   * 上管 $S_1$ 门极：对下管信号取反（`NOT`）；
   * **加入 500 ns 死区**：上下管各串一个 **`On Delay`（上升沿延时 `500e-9 s`，下降沿不延时）**，彻底对齐 C2000 `ePWM` 死区模块 `RED/FED` 行为！

---

## Step 3：波形验收标准与截图归档

运行完 `bidir_buck_boost.slx` 后，用 Scope 重点观察并截图保存至 `waveforms/`：
1. **`waveforms/w1_soft_start.png`**（`0 ~ 0.04 s`）：`v_bus` 跟随 `v_ref_out` 在 20 ms 内平滑升至 400 V，超调量 $< 10\text{ V}$（~2.5%），无电感过流冲击；
2. **`waveforms/w1_bidir_switch.png`**（`0.03 ~ 0.14 s` 全景）：观察 `t = 0.04 s`（+400 W → +2 kW）母线跌落（约 `-9 V`）和 `t = 0.08 s`（+2 kW → -2 kW 充放电反转）时，**`i_L` 从 `+10 A` 平滑过零反转到 `-10 A`，没有模式切换毛刺**，母线过冲约 `+23 V`（< 6%）并迅速恢复到 `400 V`；
3. **`waveforms/w1_steady_ripple.png`**（放大 `0.070 ~ 0.071 s`）：看清电感电流 20 kHz 三角波纹波（约 2.5 A 峰峰值）与母线电压稳态纹波。

---

## Step 4：第 1 周顺便吃透的 3 个高频面试问题

1. **为什么同步双向 Buck-Boost 不用“模式切换逻辑”，一个统一电流内环就能充放电无缝切换？**
   * 因为上下管采用**互补 PWM**，能量正反向只由电流参考值 $i_{\text{ref}}$ 的正负号自然决定；只要直流母线电压外环输出允许双向（`[-15, +15] A`），电流过零时不切控制器拓扑，就不会产生模式跳变抖动。
2. **为什么要把仿真步长和延时设成 $1.5T_s$（ZOH + Unit Delay）？**
   * 零阶保持器平均引入 $0.5T_s$ 相位滞后，ADC 采样计算到下一拍装载 shadow 寄存器再引入 $1.0T_s$；在 $1.2\text{ kHz}$ 处一共吃掉约 $32^\circ$ 相位裕度，如果仿真不加这 $1.5T_s$，上真板很容易啸叫振荡。
3. **Boost 放电模式下的右半平面零点（RHPZ）是怎么限制电压外环带宽的？**
   * RHPZ 带来 $-90^\circ$ 相位滞后且幅值上升（与左半平面零点相反）。本模型满载 $f_{\text{rhpz}} \approx 1.59\text{ kHz}$，因此必须将电压外环穿越频率 $f_{cv}$ 压在远低于它的 $120\text{ Hz}$（同时低于内环 $1.2\text{ kHz}$ 的 $1/10$），才能保证全工况相位裕度 $> 70^\circ$。

---

## Step 5：两天后 `LAUNCHXL-F280049C` 到货 10 分钟开箱验板清单

快递一到，按这 4 步快速验证原装套件功能正常（确认 7 天无理由无隐患）：
1. **外观检查**：确认红盒内有 `LAUNCHXL-F280049C` 主板 + Micro-USB 数据线，左上角隔离区 `JP1/JP2/JP3` 跳线帽插齐，背面丝印一般为 `MCU025B`（Rev.B）。
2. **电脑识别**：插上电脑 USB，打开 Windows「设备管理器 → 端口 (COM 和 LPT)」，应出现 **XDS110 Class Application/User UART** 和 **Auxiliary Data Port** 两个串口。
3. **CCS 连通性测试**：打开 CCS，新建 Target Configuration（选 `TMS320F280049C` + `Texas Instruments XDS110 USB Debug Probe`），点击 **`Test Connection`**，看到 `The JTAG DR integrity scan-test has succeeded` 即验证仿真器完全正常。
4. **导入第一个闪灯例程**：从 `C2000Ware` 导入 `boards/LaunchPads/LAUNCHXL_F280049C` 下的 `led_ex1_blinky` 编译烧录，看到板载 LED 闪烁即可正式开始第 2 周硬件 `ePWM` 实战！
