# 收获机路径跟踪

本项目用 MATLAB 和 Simulink 研究收获机割台中心沿参考路径行驶时的跟踪误差。轮式平台比较 Fixed-MPC、MHE-MPC、独立强化学习（RL）以及两种候选转角的融合控制。双履带平台用于研究长路线、车辆与地面参数失配、负载阶跃条件下的在线学习。仓库收录截至 2026 年 12 月 8 日的仿真结果。

## 看实际轨迹和成绩

下图为 2.0 m/s、存在车速波动时的一趟连续双 Ω 作业。两次掉头分别给出割台实际轨迹和带符号的横向误差。[逐弯成绩及回带判据](fresh_path_following/results/fusion_continuous_20261202/逐场成绩.md)

![连续双 Ω 作业两次掉头的实际轨迹和有符号横向误差](fresh_path_following/results/fusion_continuous_20261202/figures/G_wave_02_交接.png)

| 内容 | 入口 |
|---|---|
| 项目进展、各阶段证据和适用范围 | [项目状态](fresh_path_following/docs/CURRENT_STATUS.md) |
| 轮式和双履带车辆模型 | [Simulink 模型目录](fresh_path_following/models/) · [双履带模型说明](fresh_path_following/docs/DUAL_TRACK_MODEL.md) |
| 定版独立 RL | [MATLAB 加载入口](fresh_path_following/load_final_rl_controller.m) · [版本与指纹](fresh_path_following/models/final_rl_controller.json) |
| Fixed-MPC、MHE-MPC 定版设置 | [同场配置表](fresh_path_following/results/final_three_matrix_20261201/frozen_mpc_configurations.csv) · [MHE-MPC 冻结配置](fresh_path_following/results/mhe_mpc_freeze_j1_20261104/extract/frozen_config.json) |
| 三个独立控制器，708 个工况 | [2,124 条逐场成绩](fresh_path_following/results/final_three_matrix_20261201/runs.csv) · [对照工作簿](fresh_path_following/results/final_three_matrix_20261201/三控制器逐场对照.xlsx) · [逐场对照图册](fresh_path_following/results/final_three_matrix_20261201/逐场对照图.pdf) |
| 连续双 Ω，8 个工况、7 种控制方式 | [成绩与分母](fresh_path_following/results/fusion_continuous_20261202/逐场成绩.md) · [全程实轨](fresh_path_following/results/fusion_continuous_20261202/figures/G_wave_01_全程.png) · [两次掉头轨迹与有符号横偏](fresh_path_following/results/fusion_continuous_20261202/figures/G_wave_02_交接.png) |
| 联合失配下的独立和融合 RL | [联合失配试验](fresh_path_following/results/joint_mismatch_online_20261207/结果报告.md) · [损失及价值曲线](fresh_path_following/results/joint_mismatch_online_20261207/learning_curves/损失与价值曲线.pdf) |
| 随机起步在线学习 | [轮式持续学习](fresh_path_following/results/continual_omega_20261208/结果报告.md) · [双履带价值学习](fresh_path_following/results/dualtrack_value_20261208/结果报告.md) |
| 两种车辆、六轮长路线和负载阶跃 | [试验报告](fresh_path_following/results/fleet_online_20261208/结果报告.md) · [四条路线的实际轨迹](fresh_path_following/results/fleet_online_20261208/figures/四条混合路线实际轨迹.png) · [逐场成绩](fresh_path_following/results/fleet_online_20261208/scores/逐场成绩.csv) |
| 价值估计与收敛核查 | [核查报告](fresh_path_following/results/fleet_convergence_20261208/价值收敛核查.md) · [留出路线拟合损失](fresh_path_following/results/fleet_convergence_20261208/figures/实际拟合损失与留出TD误差.png) |

## 在 MATLAB 中运行

从仓库根目录执行下列代码。第一段加载定版 PPO15，对一组 22 维输入作一次推理。第二段运行左右履带速度指令下的车辆模型，读取物理状态的采样时间。两段可以分别运行。

```matlab
cd fresh_path_following
[policy, release] = load_final_rl_controller();
disp(release.checkpoint)                                  % ppo15
action = predict(policy.actor, dlarray(zeros(22,1,'single'), 'CB'));
disp(extractdata(action))
```

```matlab
% 在 fresh_path_following 目录运行
modelFile = build_dualtrack_harvester();
load_system(modelFile)
out = sim('DualTrackHarvester');
state = out.yout.getElement(1).Values;
disp([state.Time(1), state.Time(end), numel(state.Time)]) % 0  12  61
```

这两个入口已在 Apple 芯片的 macOS 和 MATLAB R2026b 上实测。加载 PPO15 需要 Deep Learning Toolbox，车辆示例需要 Simulink。仓库附带双履带动力学的 C++ 源码及该平台的 MEX 文件，其他平台首次运行需配置 MATLAB 支持的 C++17 编译器。使用 `quadprog` 的 MPC 试验还需要 Optimization Toolbox，14 自由度轮式模型另需 Vehicle Dynamics Blockset。历史 Python 启动脚本可以通过环境变量 `MATLAB_JAVA` 指定本机使用的 Java 运行时。

## 数据和版本核对

仓库提供逐场、逐弯和逐轮成绩，以及失败、约束和持续回带统计。论文稿件、排版源文件和逐拍原始记录保存在本地研究档案。报告中指向 `runs/`、`workers/` 或原生 MAT 日志的链接需要相应的本地数据才能打开。

定版 PPO15 由加载器校验。双履带长期试验还提供两条训练链各自独立学习和共享学习的第六轮快照。[PPO15 版本和指纹](fresh_path_following/models/final_rl_controller.json) · [四份快照指纹](fresh_path_following/results/fleet_online_20261208/supplement_checkpoint_sha256.json)

文件清单列出每个发布文件的路径、字节数及 SHA-256，清单自身除外。公开版将研究机路径改为可移植的引用，并校验随附的双履带 MEX 与源码。受这些调整影响的文件附有原归档哈希。三个试验目录内的 `*_research.json` 保留对应试验当时的源码指纹。[文件清单](文件清单.csv)

## 许可证

本仓库中项目作者提供的代码、模型、权重、文档和结果图表按 MIT 许可证开放。允许使用、修改、商用和再分发，复制或分发软件或其实质部分时须保留版权与许可声明。MATLAB、Simulink 和各工具箱由 MathWorks 单独授权。[MIT 许可证全文](LICENSE)
