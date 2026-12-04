# 电力电子工程师（DSP / 光储逆变）双向同步学习项目

本项目通过 **本地电脑 ⇄ GitHub 私有仓库 ⇄ Antigravity Remote Project** 实现多设备双向同步：无论是在实验室电脑、宿舍电脑还是手机浏览器登录同一个 Google 账号，都能访问并持续迭代最新的学习笔记、Simulink 仿真与 TI C2000 代码。

## 目录结构

- `PROGRESS.md`：6 周实战进度看板（本地与云端 Agent 共用的进度追踪）
- `power-electronics-dsp-handbook.md`：全量汇总手册
- `docs/`：分篇规划与技术笔记
  - `01-resume-gap-analysis.md`：岗位简历差距分析
  - `02-six-week-study-roadmap.md`：6 周并行实战方案
  - `03-hardware-software-checklist.md`：软硬件准备清单与防烧板铁律
- `simulink/`：MATLAB/Simulink 或 PLECS 仿真模型
- `c2000-code/`：TI C2000（CCS）工程源码
- `waveforms/`：示波器实测波形与仿真结果截图

## 日常双向同步工作流

1. **本地改完同步到远程**：
   ```bash
   git pull --rebase
   git add .
   git commit -m "简述本次进度"
   git push
   ```
   推送后，在任何电脑/手机打开 Antigravity 的 **Remote Project** 新建对话，都会自动拉取最新版本。

2. **在远程（Remote Project）改完同步回本地**：
   - 在 Remote Project 里让 Agent 修改笔记/代码并提交到 GitHub（或合并 PR）；
   - 回到本地电脑后执行一次 `git pull` 即可拿到最新改动。
