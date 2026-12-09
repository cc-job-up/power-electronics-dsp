# 第 1 周 · 第 1 步 C2000 分层代码骨架 (`week01_epwm_skeleton`)

本目录展示电力电子数字电源的 **3 层工业级软件架构**，算法层与状态机层完全与 TI 芯片解耦，因此既可直接烧录进已下单的 `LAUNCHXL-F280049C`，也可先在电脑上用 `gcc` 做全功能闭环仿真与故障保护单元测试。本目录 PI 控制参数与 `simulink/01_bidirectional_buck_boost/params_buck_boost.m` 100% 一致。

## 1. 目录与分层结构

```text
week01_epwm_skeleton/
├── ctrl/
│   ├── ctrl_pi.h / .c          # 【算法层】Tustin & 后向欧拉离散 PI（含条件积分抗饱和）+ 软启动斜坡
├── app/
│   ├── app_sm.h / .c           # 【应用层】状态机 (INIT->IDLE->SOFT_START->RUN->FAULT) + OVP/OCP/TZ 保护
├── hal/
│   ├── hal_epwm_f28004x.h / .c # 【驱动层】C2000Ware DriverLib: 20kHz 互补 ePWM + 500ns 死区 + TZ1 硬件封波
├── tests/
│   └── test_host_sim.c         # 【主机测试】在 PC 上直接运行 20kHz 闭环仿真与故障锁存测试（不编入 CCS）
└── main_f28004x_template.c     # 【CCS 入口】第 1 步开环发波/死区/TZ 测试模板 + 第 2 周 ADC 中断预留骨架
```

## 2. 电脑端先行跑通算法与状态机单元测试（无需开发板）

在仓库根目录执行（Windows 可用 MSYS2/MinGW `gcc`，或直接读懂测试流程）：

```bash
gcc -Wall -Wextra -Werror -std=c99 -I c2000-code/week01_epwm_skeleton \
  c2000-code/week01_epwm_skeleton/ctrl/ctrl_pi.c \
  c2000-code/week01_epwm_skeleton/app/app_sm.c \
  c2000-code/week01_epwm_skeleton/tests/test_host_sim.c \
  -lm -o /tmp/test_host_sim && /tmp/test_host_sim
```

## 3. 导入 TI CCS 跑通硬件发波与 TZ 封波（板卡到位后）

1. 打开 CCS，菜单选择 **Project → Import CCS Projects...**，从 C2000Ware 导入官方空白工程：
   `<C2000Ware>\driverlib\f28004x\examples\empty_projects\empty_driverlib_project`
2. 将工程名改为 `week01_epwm_buck`，把本目录的 `ctrl/`、`app/`、`hal/` 拷入工程目录（注意：**不要**把 `tests/` 拷进去，避免两个 `main()` 冲突），并用 `main_f28004x_template.c` 替换默认 `empty_driverlib_main.c`。
3. 右键工程 → **Properties → Build → C2000 Compiler → Include Options**，确认工程根目录已加入 Include Path（使 `#include "hal/hal_epwm_f28004x.h"` 生效）。
4. 确认 `WEEK1_OPEN_LOOP_EPWM_TEST` 为 `1`，编译并点击 Debug（小虫子按钮）下载到 `LAUNCHXL-F280049C`：
   - 示波器 CH1 接 **GPIO0 (EPWM1A)**，CH2 接 **GPIO1 (EPWM1B)**，地线夹接 LaunchPad `GND`。
   - 观测 20 kHz 互补方波，放大上升沿/下降沿测量 **500 ns 死区**。
   - 用一根短杜邦线将 **GPIO12 短接到 GND**，示波器上立即观测到双路 PWM 同时强制拉低（**TZ1 硬件封波锁存**）。
5. **注（关于 SysConfig）**：实际工程中推荐用 CCS 自带的 SysConfig 图形界面配置引脚和 X-BAR（会自动生成 `board.c / board.h`），这样能避免不同版本 C2000Ware 中 `XBAR_setInputPin()` 参数数量差异引起的编译报错。
