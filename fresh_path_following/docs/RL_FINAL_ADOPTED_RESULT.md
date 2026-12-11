# 最终采用的独立 RL 控制器

**2026-12-01，经用户决定，项目最终采用 13 点预瞄、四档车速共享权重的 PPO 第 15 轮策略（`ppo15`）。** 后续独立 RL 对照和论文引用以这份权重为准。2026-11-15 采用的 M-s04 是上一版独立策略。10 月融合实验的 Actor 与对应数据按原实验版本引用。[定版清单](../models/final_rl_controller.json) · [M-s04 冻结记录](RL_CANDIDATE_FREEZE.md) · [融合实验的策略来源](../src/restored_shared_rl_baseline_protocol.m)

## 在 MATLAB 中加载

将 `fresh_path_following` 加入 MATLAB 路径后调用下式。`policy` 包含执行转向的网络及其配置，`release` 提供记录本次对照所需的版本和文件哈希。

```matlab
[policy, release] = load_final_rl_controller();
```

加载入口按定版清单核对 MAT 文件的 SHA-256。MAT 沿用训练时的导出文件名 `candidate.mat`。闭环使用已验证的 22 维观测构造和后轮转角增量映射。[加载函数](../load_final_rl_controller.m) · [转向控制模块](../results/dense_preview_90/runtime/harness/dense_runtime_controller.m) · [带车速波动的闭环运行器](../results/rl13_speed_fluctuation_20261130/runtime/wave_rl_runner.m)

| 文件 | SHA-256 |
|---|---|
| [MATLAB 策略与配置](../results/rl13_shared_omega_20261130/candidate.mat) | `7e773c091a71442ab9aceba05b03e53c816786a4fd9f43993622e80de5fa4d3c` |
| [第 15 轮网络权重](../results/rl13_shared_omega_20261130/ppo/u15/actor.json) | `e4503a76b6ec567eeddfd56ab5a68ca2dc21ffe9631d423dc927125229e249b2` |

## 采用的配置和证据

- **控制方式。** 确定性策略每 0.2 s 读取 22 项观测，其中 13 项是未来 0.2 至 2.6 s 的参考曲率。测得的车速参与逐拍转向计算。目标速度为 0.8、1.0、1.25、2.0 m/s 及行驶途中车速波动时，使用同一套权重。命令轮角上限为 ±32°，实际轮角上限为 ±33°，两项速率上限均为 16°/s。
- **训练和选模。** 从原低中速策略出发，经 12 轮闭环回报搜索和 20 轮 PPO，在独立的 3 条选模路径上选定第 15 轮，随后才开启另外 8 条路径的测试。本轮新增模仿更新为零。[训练与选模记录](../results/rl13_shared_omega_20261130/lock.json) · [导出记录](../results/rl13_shared_omega_20261130/export_lock.json)
- **独立测试。** 空载、参数匹配的双 Ω 仿真覆盖 4 档目标车速和 3 档纵向扰动。定版 RL 在 96/96 个工况到达终点，故障、回退和转向超限均为零。2.0 m/s 的 24 个工况中，四次换向的合并横向 RMS 从训练前的 28.64 cm 降为 13.53 cm。高速完整掉头与 Fixed-MPC 配对的 23 场全部更准，与 MHE-MPC 单独配对的 23 场平均为 28.50 cm 对 28.10 cm。[分阶段报告及六幅图](../results/rl13_shared_omega_20261130/结果报告.md) · [配对数据](../results/rl13_shared_omega_20261130/paired_changes.csv)
- **性能边界。** 高速换向仍以 MHE-MPC 的误差最小。四方共同记录的 45 次高速出弯中，持续回到 ±5 cm 的次数为定版 RL 22 次、MHE-MPC 44 次。三档较低车速的掉头及出弯综合误差均下降，中间长圆弧误差分别上升约 1.29、1.37、1.08 cm。本次证据范围为上述仿真工况。[出弯恢复记录](../results/rl13_shared_omega_20261130/exit_recovery.csv) · [分阶段均值](../results/rl13_shared_omega_20261130/phase_means.csv)

12 月 1 日通过定版入口加载策略，并重放 96 条既有独立测试轨迹的 95,866 个转向动作。归一化动作最大绝对差为 `6.85 × 10⁻⁷`，逐拍转角命令最大绝对差为 `2.19 × 10⁻⁶°`，左右镜像动作残差为零。[原始动作复核](../results/rl13_shared_omega_20261130/verification/result.json) · [工况审计](../results/rl13_shared_omega_20261130/audit.json)

<a id="adoption-20260915"></a>
<details>
<summary>2026-09-15 的历史采用记录（其后由 M-s04 接替）</summary>

更新时间：2026-09-15。

用户明确决定：“RL 的方法并不一定要超过 fixed-mpc、mhe-mpc，目前的效果还不错，可以作为最终的 RL 结果。”据此，固定采用下列已封存策略及十二场景结果。该决定取代此前继续追求 RL 超过两套 MPC、继续优化高速弯道或推进 Critic 修正为新 Actor 的建议；除非用户另行明确提出，不继续训练、调参或更换策略。

`user_adopted_as_final=true`；`further_optimization_planned=false`；既有 `conclusion_allowed=false` 保持不变。用户采用决定不把已有场景回归改称最终盲测，不自动推进契约、理论门、正式冻结或论文科学结论资格。

## 固定来源

- 策略文件：[final_state.mat](../results/rl_td3_preview_training/small_joint_20260914_212745_527/final_state.mat)，来自第三十次 Actor 更新。文件 SHA-256：`d9358567e84662ae4a834baed77fc6ef911ba4e1b78dc67eea754cd94dda7ea6`。
- 采用的跟踪结果：[十二场景说明](../results/rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526/README.md)，内容树 SHA-256：`e3778ff5975be1077f058454493378297f075dcc78c008c0639f3336592cfac2`。
- 两套 MPC 对照来源：[当前联合 MHE／Fixed 原始报告](../results/mhe_joint_validation/tracking_matrix_20260912_183857_680/report.mat)。保留独立控制核心及原参数，不通过改变对照控制器取得优势。
- [完整配对指标](../results/rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526/tracking_comparison.csv)；[全部跟踪、转角与速率指标](../results/rl_td3_preview_result_audit/current_mpc_tracking_20260915_164012_526/tracking_metrics.csv)。

来源文件原位保留，不复制检查点、不覆盖原 BC、不修改旧报告。本次只记录采用决定并核对已有直线数据，没有训练、仿真、检查点择优或控制器运行参数变更。

## 已证明范围

四路径（直线、左弯、右弯、双 Ω）× 三速度（0.8、1.25、2.0 m/s），初始 s=2 m、横向误差 0.4 m、航向误差为零，空载、理想同步测量、既有失配与积分设置。最新 RL 的十二条新闭环轨迹全部到达终点；对应三十六条三控制器记录的评分区间中，命令和实际执行器角度／速率违反数均为零。RL 独立控制，运行时不读取 Plant 真值，Truth 仅用于 Analysis。

采用依据为用户接受当前控制表现，不以 RL 全面优于 MPC 为条件。低速左右弯的 RL 横向 RMSE 较低，中高速单弯较高，跨场景差异如实保留。现有数据已用于诊断及教师数据构造，应称为已有场景回归；本结果不证明 Critic 专用信息修正改善了 Actor，不证明 TD3 再训练退化已根治。

## 直线图数值核对

只读来源为采用结果目录内的 `comparison_data.mat`，使用三个速度、三种控制器的原生评分序列。以首次出现 `|ey|≤0.02 m` 为统一描述标准，时间来自图中的评分时间轴，X 为直线路径投影坐标。该描述标准不修改项目验收阈值，也不把首次进入误差带当作此后永不离开。

| 速度 m/s | 控制器 | 首次进入 ±2 cm 的 X / m | 图中时间 / s | 命令绝对峰值 / ° | 实际转角绝对峰值 / ° |
|---|---|---:|---:|---:|---:|
| 0.80 | Fixed-MPC | 8.041701 | 9.8 | 12.451235 | 13.005415 |
| 0.80 | MHE-MPC | 7.883136 | 9.6 | 12.418452 | 12.972635 |
| 0.80 | RL | 7.096197 | 8.6 | 12.607853 | 13.209828 |
| 1.25 | Fixed-MPC | 7.380750 | 5.6 | 9.377818 | 9.958637 |
| 1.25 | MHE-MPC | 7.381020 | 5.6 | 9.311489 | 9.892950 |
| 1.25 | RL | 8.069382 | 6.2 | 10.234830 | 10.727411 |
| 2.00 | Fixed-MPC | 7.633520 | 3.4 | 7.808763 | 8.052683 |
| 2.00 | MHE-MPC | 7.634308 | 3.4 | 7.743948 | 7.980560 |
| 2.00 | RL | 8.319334 | 3.8 | 7.452472 | 7.527299 |

三速度在相近空间位置完成主要纠偏，但时间和转角幅值不同。图中初始 X=2 m，所以进入 ±2 cm 之前实际前进约 5.1–6.3 m；不能把图中 X≈10 m 当成已经行驶 10 m。轨迹从起点就在纠偏，后续仍有小幅波动。RL 末十秒横向 RMSE 按低中高速分别约为 0.007829、0.024178、0.017376 m，不能声称严格趋于零。统一 ±40° 转角图纵轴保留约束参照，但视觉上压缩了约 7–13° 的峰值差异。

## 总结

当前独立 RL 策略及十二场景配对结果已按用户决定最终采用，后续不以超越两套 MPC 为必要条件继续优化。保留现有证据、控制器独立性和结果属性；再次修改或训练须来自用户新的明确要求。

</details>

## 定版后的全场景复验

12 月 1 日用同一份权重与 Fixed-MPC、MHE-MPC 同场复验 708 个工况，独立 RL 有 701 场到达终点。精度按各阶段共同完成的工况配对。各组完成数与退出原因可从报告查到。[全场景复验](../results/final_three_matrix_20261201/结果报告.md) · [复验图件索引](../results/final_three_matrix_20261201/图件索引.md)

## 定版 RL 在融合中的使用

12 月 2 日的融合试验复用本页的 PPO 第 15 轮策略和冻结的 MPG 配置。每 0.2 s，RL 和 MHE-MPC 分别根据同一辆车的观测及上一拍实际下发的转角给出候选命令，再将加权后的后轮转角送入执行器。按最近三拍跟踪误差决定权重的版本在八个新的 2.0 m/s 双 Ω 工况全部驶到终点。提前 2.0 s 增加 RL 权重的方案已完成同状态、逐掉头的局部比较，仍待在整条路径上连续验证。[融合接线](FUSION_IMPLEMENTATION.md) · [逐段结果与轨迹](../results/fusion_handoff_20261202/结果报告.md)

## 早期文档适用的策略

- 9 月的三点预瞄 TD3、冻结 Critic 的方向检验、用 MHE 估计替换策略输入，均对应当期策略。原 MATLAB 动画入口也按其文档列出的旧运行目录回放。12 月双 Ω 的轨迹另见上面的工程报告。[TD3 训练](RL_TD3_PREVIEW_TRAINING.md) · [Critic 设计](RL_FROZEN_POLICY_DIRECTION_DESIGN.md) · [MHE 状态输入对照](RL_MHE_STATE_COMPARISON.md) · [旧运行的动画入口](HARVESTER_REPLAY.md)
- 10 月共享 Actor 设计、11 月 M-s04 冻结记录分别说明当期的训练与选择。当前独立 RL 及 12 月融合试验的 RL 分支均使用本页所列 PPO 权重。[10 月共享 Actor 设计](SHARED_RL_REDESIGN.md) · [11 月冻结记录](RL_CANDIDATE_FREEZE.md)
