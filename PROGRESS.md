# 6 周实战学习进度追踪（双向同步看板）

> 本文件作为本地与 Antigravity Remote Project 的共享进度记录。每次推进完一个小目标，勾选并简记结果后提交到 GitHub，换任何电脑或设备打开都能无缝衔接。

## 第 0 天：环境与硬件准备
- [x] 安装 MATLAB / Simulink（确认含 `Simscape Electrical` 与 `Control System Toolbox`）
- [x] 安装 CCS v12.x（待补查是否已含 `C2000Ware`、`SysConfig` 与 `VOFA+`）
- [x] 下单 TI C2000 开发板（已下单原装 `LAUNCHXL-F280049C` LaunchPad 开发套件）
- [ ] 下单单板实验小配件包（10 cm 杜邦线 + 400 孔面包板 + 1 kΩ/10 kΩ 电阻 + 104/105 独石电容 + 轻触按键/电位器；功率板后续按需加购）
- [ ] 确认实验室示波器 + 限流直流稳压电源借用

## 阶段一（第 1~2 周）：基础发波、采样与单环仿真
- [ ] Simulink 搭建开环/单环基础模型并验证波形
- [ ] C2000 跑通互补 ePWM（带死区 + TZ 硬件保护）
- [ ] C2000 跑通 ePWM 触发 ADC 采样 + 中断翻转 GPIO 测耗时
- [ ] 用 RC 低通滤波完成纯低压零风险闭环验证

## 阶段二（第 3~4 周）：光储逆变闭环与频域整定
- [ ] Simulink / PLECS 完成电压电流双闭环仿真与伯德图 PI 整定
- [ ] 实现单相 SOGI-PLL / 三相 SRF-PLL 并网锁相仿真
- [ ] 硬件板跑通电压/电流闭环并抓取示波器波形存档至 `waveforms/`

## 阶段三（第 5~6 周）：突加突卸、核心拓扑梳理与简历更新
- [ ] 完成突加/突卸负载动态响应测试与波形归档
- [ ] 整理核心拓扑面试笔记（NPC/T 型三电平、双向 LLC、双向 Buck-Boost、VIENNA）
- [ ] 更新 DSP 软件工程师定向简历与项目阐述话术

---

## 更新日志
- **2026-12-04**：初始化仓库结构，导入简历差距分析、6 周学习路线与软硬件清单。
- **2026-12-06**：创建第 1 周同步双向 Buck-Boost 仿真启动包（`simulink/01_bidirectional_buck_boost/`：主电路参数、伯德图 PI 整定、开关级校验脚本、C 风格双闭环控制器与 R2023a 搭建指南）。
- **2026-12-07**：已下单 TI 原装 LAUNCHXL-F280049C 套件，确认 MATLAB/Simulink 与 CCS 已就绪；新增 400 V 光储母线版双向 Buck-Boost 整定脚本与板卡到货验板清单（`simulink/week1_bidir_buck_boost/`），启动阶段一。
