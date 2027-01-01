# Bounded-Gain TD3 Multi-Objective Tuning for VGDO-ASTSMC Quadrotor Control

MATLAB/Python reproduction code for the V1 manuscript **"基于有界增益TD3多目标整定的四旋翼无人机抖振抑制"**
(*Bounded-gain TD3 multi-objective tuning for chattering suppression of a quadrotor with VGDO-ASTSMC*).

> 本仓库仅包含 V1 论文复现所需的源代码与 DE 离线标称整定参数，**不含论文文稿、论文配图、训练所得智能体或运行产生的仿真数据**。

## 方法概述

- 被控对象：6-DOF "X" 形四旋翼，位置—姿态双闭环、执行器限幅、阵风与质量/惯量摄动。
- 控制器：变增益干扰观测器（VGDO）+ 非奇异快速终端滑模面 + 指数加速超螺旋趋近律（ASTSMC）+ 抗饱和积分项。
- 观测器输入**物理可实现**：使用限幅后的执行器指令 `U1–U4`、实测姿态/角速率与标称模型参数计算指令加速度，不使用真值质量/惯量与未知阵风。
- 增益整定：DE 离线整定标称到达律增益 `k1i0, k2i0` 与 VGDO 参数 `m1–m7`（适应度 `J_DE(x)=∑_{k=1}^6 w_k∫_0^T|e_k(t)|dt`，`w=[0.133,0.133,0.134,0.2,0.2,0.2]`）；TD3 在 IAE 近似不变的约束下学习有界缩放因子 `ρ=(ρ1,ρ2)∈[0.7,1.3]²`，依次施加增益投影、饱和门控、速率限制与一阶低通。
- 统计口径：统一 `baseSeed=2000`（30 组配对工况），配对 t 检验、Bonferroni 校正与 Cohen's d。
- 稳定性：给出观测器估计误差与标称/有界增益闭环的一致最终有界（UUB）条件及 `k2>0.206` 的交叉项吸收条件。

## 目录结构

```
VGDO-ASTSMC-TD3-Quadrotor/
├── matlab/                  V1 主 MATLAB 代码
│   ├── setup_paths.m        路径配置
│   ├── QuadrotorVGDOEnv.m   单步 RL 环境（含可实现观测器输入）
│   ├── default_cfg.m        默认仿真/阵风/约束层配置
│   ├── train_td3*.m         TD3 训练入口
│   ├── eval_*.m             30 组配对评估、消融与随机摄动鲁棒性
│   ├── make_paper_plots.m   论文时域对比图
│   ├── summarize_*.m        结果汇总
│   └── run_all.m            一键复现 V1 主实验
├── quadrotor/               四旋翼对象、VGDO-ASTSMC 与对比控制器（PID/SMC/STSMC/ISMC/FNITSMC）
│                            及 7 个 DE 离线标称参数文件（*.mat）
├── python/                  配对统计汇总脚本 analyze_rerun.py
├── CODE_AVAILABILITY.md     论文代码可用性声明（中英双语）
├── LICENSE                  MIT
└── .gitignore
```

## 运行环境

- MATLAB R2022b 或更新版本，需安装 **Reinforcement Learning Toolbox** 与 **Deep Learning Toolbox**。
- Python 3.9+（仅运行统计汇总时）：`numpy scipy`。

```bash
python -m pip install numpy scipy
```

## 复现步骤（V1 主结果）

在 MATLAB 中进入仓库根目录后运行：

```matlab
cd('matlab');
setup_paths();

% 1) 训练 200 回合（seed=2 抖振感知策略；seed=1 跟踪型对照策略）
train_td3_chatter(200, 2, 'td3_agent_chatter_200ep.mat');
train_td3(200, 1, 'td3_agent_200ep.mat');

% 2) 30 组配对评估（统一 baseSeed=2000）
eval_static_random(30, 2000, 'static_chatter');
eval_random('td3_agent_chatter_200ep.mat', 30, 2000, 'chatter_200ep_random');
eval_ablation(30, 2000, 'ablation');
eval_random_perturbed('td3_agent_chatter_200ep.mat', 30, 2000, 'perturbed_random');

% 3) 论文时域对比图与汇总
make_paper_plots();
plot_chatter_results();
summarize_chatter();
```

也可在 MATLAB 命令窗口直接运行 `run_all` 按上述顺序执行（完整训练与评估耗时数小时，取决于 CPU）。

配对统计汇总（配对 t 检验 / Bonferroni / Cohen's d）：

```bash
cd python
python analyze_rerun.py
```

## 主要结果（baseSeed=2000，30 组配对工况）

| 指标 | 固定 DE | TD3-chatter | 变化 | 配对 t 检验 / Bonferroni |
|---|---:|---:|---:|---:|
| 平均加权 IAE | 0.3144 | 0.3163 | +0.61% | p=0.437 / 1.000（不显著） |
| 平均抖振指数 | 2.7683 | 2.1205 | −23.40% | p=2.17×10⁻⁶ / 6.50×10⁻⁶ |
| 平均控制代价 | 0.3862 | 0.3646 | −5.60% | p=3.42×10⁻⁵ / 1.03×10⁻⁴ |

平均增益匹配静态基线 `ρ=(0.717,0.731)`：IAE=0.3218、抖振=2.2215、控制代价=0.3696；TD3 在三项上均显著更低（p=0.0044、0.0059、0.0061）。

## 代码可用性声明 / Code availability

**中文**：本文所用四旋翼动力学模型、VGDO-ASTSMC 控制器、DE 离线标称整定参数、TD3 训练与配对评估脚本及统计绘图代码在 MIT 许可证下开源，地址为 `https://github.com/<username>/VGDO-ASTSMC-TD3-Quadrotor`；软件环境与复现步骤见仓库 README。

**Code availability**: The MATLAB implementation of the quadrotor dynamics, VGDO-ASTSMC controller, DE offline nominal tuning parameters, TD3 training and paired-evaluation scripts, and statistical/plotting code are publicly available under the MIT license at `https://github.com/<username>/VGDO-ASTSMC-TD3-Quadrotor`; software requirements and reproduction steps are documented in the repository README.

## 引用与许可

如使用本代码，请引用对应论文。代码采用 MIT 许可证，详见 `LICENSE`。
