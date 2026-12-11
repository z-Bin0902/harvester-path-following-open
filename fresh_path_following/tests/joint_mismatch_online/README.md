# 联合失配与作业内学习闭环试验

三个独立轮次包含六条留出路线，每条各跑一次匹配基准和一次联合失配。每个条件运行 Fixed-MPC、MHE-MPC、三种独立 RL 和三种融合控制器。独立及融合 RL 都包括冻结无探索、冻结加探索、作业内更新加探索。独立 RL 的输入为 12 通道传感器总线，融合增加原有的 MHE-MPC 分支。正式定版的策略文件仍由 `load_final_rl_controller()` 加载。[登记与参数](../../results/joint_mismatch_online_20261207/protocol.json) · [结果报告](../../results/joint_mismatch_online_20261207/结果报告.md)

在项目根目录运行下列命令。仿真沿用项目的本机 MATLAB/Simulink、Deep Learning、MPC 等依赖和现有工作进程配置。评分与制图使用 Python、NumPy、h5py 和 Matplotlib。已登记的相同请求可续跑。

```sh
python3 tests/joint_mismatch_online/study.py run -n 6
python3 tests/joint_mismatch_online/analyze.py
python3 tests/joint_mismatch_online/verify.py
python3 tests/joint_mismatch_online/figures.py
python3 tests/joint_mismatch_online/publish.py
python3 tests/joint_mismatch_online/learning_curves.py
```

每趟作业新建一个策略对象。冻结版本使用定版 PPO15 的原生输出。另两种版本用同一逐拍探索序列，在线版本每 20 拍根据刚观察到的传感器回报更新输出层。Simulink 的 Outputs 计算动作，Update 在动作已经确定后提交该拍观测和回报，避免同一采样时刻被多次更新。每次更新的生效时刻、实际 RL 权重和所有输出层快照都可独立重放。[在线算法](OnlineSteering.m) · [场景及控制器调用](joint_case.m) · [逐拍重算](analyze.py)

每个 `runs/<场景>/<控制器>/` 保存实际运行到结束或失效的全部数据。对应的 `*_nom` 和 `*_gap` 共用路径、种子、速度、初始位姿和测量条件。

| 文件 | 核对内容 |
|---|---|
| `request.json`、`result.json`、`run.mat` | 登记配置、结束原因、约束及回退计数、原生模型输出、真实车辆状态、估计器和完整策略参数快照 |
| `tracking.csv`、`series.csv`、`segments.csv` | 割台 XY 实际坐标与参考点、带符号横偏、里程、指令和实际后轮角、各几何分段 |
| `learning.csv`、`updates.csv` | 每个有 RL 的控制器的测量、原始与更新策略输出、探索样本、有效权重、下发命令、逐拍回报、更新窗口与参数变化 |
| `authority.csv` | 融合的两个候选角、RL 实际权重、执行器指令、单独记录的长弧末端和完整掉头后的接管阶段 |
| `scores/paired_learning.csv`、`scores/paired_gap.csv` | 相同路线上的训练方式配对、匹配至联合失配配对、可用分母和路线标识 |

[逐场成绩及图](../../results/joint_mismatch_online_20261207/逐场成绩.md) · [策略损失与价值曲线](../../results/joint_mismatch_online_20261207/learning_curves/曲线说明.md) · [所有运行](../../results/joint_mismatch_online_20261207/runs/) · [失败及回退](../../results/joint_mismatch_online_20261207/scores/incidents.csv) · [复核结果](../../results/joint_mismatch_online_20261207/verification.json)
