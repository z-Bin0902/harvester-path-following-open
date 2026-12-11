# 项目总览

本页是 `fresh_path_following/` 的管理与文件索引。截至 2026-12-03，三种独立控制器已定版。MHE-MPC 与独立 RL 的三种交接方案已完成四条新几何、八个工况的连续双 Ω 同场复验。当前执行阶段为**核心系统补齐**。工程版本按冻结和采用记录识别，正式实验资格按理论门核对。[当前进度表](CURRENT_STATUS.md) · [理论确认门](THEORY_GATES.md)

[四个子目标](#research-status) · [新旧文件的用途](#retained-assets) · [114 个顶层 MATLAB 文件](#matlab-entries) · [兼容入口对照](#compatibility-entries)

<a id="research-status"></a>

## 四个子目标与当前使用的版本

| 子目标 | 当前使用的对象与证据 | 入口 |
|---|---|---|
| 可信仿真与测量基础 | 正式对照共用 18 状态 Plant-Known。几何、质量、质心、转向执行器和结构已在限定范围内验证。轮胎、载荷分配和横摆惯量仍有未标定项。参考路径和同步测量按各自契约使用。 | [项目契约](PROJECT_CONTRACT.md) · [车辆初始化](../init_pfcs18_params.m) · [车辆侧失配配置说明](MISMATCH_PLANTS.md) |
| 固定模型控制基线 | 动态 Fixed-MPC 已通过 5 Hz 审计并冻结基线权重。11 月对照还区分固定模型配置 F 与低速调硬的 FG。复现该对照时按场景脚本选择权重。 | [固定控制器审计](../verify_fixed_mpc_controller.m) · [对照配置定义](MPC_CONFIRM_C1_PROTOCOL.md) · [配置代码](../tests/mpc_confirm_c1/c1_case.m) |
| MHE 自适应控制系统 | 2026-11-04 冻结 MPG 工程配置。运行器需要显式传入冻结记录中的 MHE、执行器辨识、稳态参考和低速权重选项。ANMPC 正式验收及联合实时性仍待完成。 | [MPG 冻结记录](MHE_MPC_FREEZE.md) · [场景运行器](../src/fixed_mpc_scenario_runner.m) · [冻结核验报告](../results/mhe_mpc_freeze_j1_20261104/REPORT.md) |
| 正式实验、结果审计与论文 | 正式矩阵仍是草案（G11），实验前冻结（G12A）和结果审计（G12B）尚未启动。12 月 3 日主稿给出样机硬件与几何、MHE-MPC 和 RL 结构、分段融合公式、原生 Simulink 控制子系统与 56 趟连续双 Ω 对照。表 2 比较弯内精度和持续回带，图 6–9 对照割台轨迹、误差与入弧实际轮角。附录列出分阶段、逐弯和逐场成绩。[独立控制器复验](../results/final_three_matrix_20261201/结果报告.md) · [连续交接复验](../results/fusion_continuous_20261202/结果报告.md) | [矩阵草案](EXPERIMENT_MATRIX.md) · [PPO 测试报告](../results/rl13_shared_omega_20261130/结果报告.md) |

| 查找 RL、融合或近期对照 | 使用的版本或条件 | 直接入口 |
|---|---|---|
| 独立 RL | 2026-12-01 最终采用 PPO 第 15 轮的共享权重。22 维观测含 13 个预瞄点，四档速度共用一个独立转向策略。 | [最终采用记录](RL_FINAL_ADOPTED_RESULT.md) · [加载入口](../load_final_rl_controller.m) · [权重与运行代码清单](../models/final_rl_controller.json) · [双 Ω 测试结果](../results/rl13_shared_omega_20261130/结果报告.md) |
| MHE-MPC + RL 融合 | 定版 MPG 与 PPO15 每 0.2 s 各给一条候选后轮转角。在 G–J 的 8 个连续双 Ω 工况中，提前 2 s 让 RL 占 80% 改善了合并长弧精度，完整掉头结束后交回 MHE-MPC 6 s，使持续回带由 10/16 增至 16/16。 | [融合控制器实现](FUSION_IMPLEMENTATION.md) · [分阶段成绩](CURRENT_TRACKING_RESULTS.md) · [连续作业的实际轨迹与原始记录](../results/fusion_continuous_20261202/结果报告.md) |
| 10 月历史融合 | 10 月融合实验按其封存的 Actor 复现。11 月 16 日的切换试验已还原。 | [融合运行器](../src/fusion_shared_rl_scenario_runner.m) · [融合策略路径与哈希](../src/restored_shared_rl_baseline_protocol.m) · [还原报告](../results/rl_fusion_switch_rs1_20261116/REPORT.md) |
| 车辆侧失配 | 在同一车辆模型上改变载荷或轮胎刚度，控制器保留名义配置。P1b 复用了满载工作包的三个辅助脚本。 | [满载报告](../results/rl_plant_mismatch_pm1_20261117/REPORT.md) · [软胎报告](../results/rl_plant_mismatch_p1b_20261118/REPORT.md) · [软胎场景入口](../tests/rl_plant_mismatch_p1b/p1b_case.m) · [复用清单](RL_PLANT_MISMATCH_P1B_PROTOCOL.md) |

**三个执行阶段。** “现状整理与基线冻结”负责资产归属、接口兼容和基线留证，本次导航整理属于该阶段。“核心系统补齐”是当前研究阶段。“正式验证与成果交付”仍待实验设计确认及项目级冻结。[总体计划](PROJECT_PLAN.md) · [理论确认门](THEORY_GATES.md)

<a id="retained-assets"></a>

## 新旧文件的用途

| 在目录里看到的对象 | 为什么还在这里 |
|---|---|
| `models/PlantUnknownVDB14DOF.slx` 和 VDB 入口 | 2026-08-21 决定归档，保留模型、源码、测试和证据的原路径。RL 冻结源码清单仍列有 24 个与该路线有关的源码路径。方案 B 中跨独立模型的研究问题仍缺验证证据。[归档决定](PROJECT_CONTRACT.md) · [源码清单](../results/rl_candidate_freeze_rf1_20261115/src_hashes.json) |
| 历次独立 RL 的权重 | 9 月 TD3 和 11 月 M-s04 用于复现各自的实验。12 月定版清单指向四档车速共用的 PPO 权重。[最终采用记录及版本沿革](RL_FINAL_ADOPTED_RESULT.md) · [M-s04 冻结记录](RL_CANDIDATE_FREEZE.md) |
| 未采用的 MHE-MPC 修正与诊断开关 | E1、F1 两次修正均未纳入 MPG。诊断、失败记录及对应测试可用于追查冻结配置的选择依据。[冻结范围](MHE_MPC_FREEZE.md) · [E1 结果](../results/mhe_mpc_fix_e1_20261104/REPORT.md) · [F1 结果](../results/mhe_mpc_fix_f1_20261104/REPORT.md) |
| 顶层旧名称、早期模型和演示 | 16 个兼容入口仍转调现行函数或脚本。原型和集成模型保留各自时期的烟测用途。[兼容名称对照](#compatibility-entries) · [演示与集成模型](#smoke-models) |
| `docs/`、`tests/`、`results/` | 88 份 Markdown 中有 58 份按 `_PROTOCOL.md` 命名。协议、相应场景代码与结果按工作包关联。截至 12 月 2 日，134 个一级结果目录包含研究证据、运行所需权重和回归来源。 |
| Simulink 自动保存和缓存 | 2026-11-24 将顶层六份临时模型恢复文件原名移入工程同级的暂存目录，清单记录各自的原路径与哈希。两个顶层 `.slxc` 文件及 `slprj/` 仍在原位置。[暂存位置](../../工程整理暂存/2026-11-24/) · [恢复清单](CURRENT_STATUS.md#inventory-20261124) |

<a id="matlab-entries"></a>

## 顶层 MATLAB 文件索引

覆盖 11 月盘点的 113 个顶层 `.m` 文件及 12 月加入的最终 RL 加载入口，共 114 个。每个文件在下列用途组中只列一次。

[可信仿真与测量基础](#plant-measurement) · [固定模型控制基线](#fixed-baseline) · [MHE 自适应控制系统的模块验收与早期闭环](#mhe-validation) · [车辆侧失配与外扰](#mismatch-tools) · [结果对照、轨迹复核与论文图表](#analysis-tools) · [独立 RL 的加载、训练与评价](#independent-td3) · [融合、共享策略及其既有工作包](#fusion-shared) · [早期演示和集成模型](#smoke-models) · [已归档的 VDB 14DOF 路线](#vdb-archive) · [兼容入口与转调目标](#compatibility-entries)

<a id="plant-measurement"></a>

<details>
<summary>可信仿真与测量基础（10）</summary>

18 状态车辆的初始化、实测辨识、物理与测量审计。审计和验证入口可能写出工作包证据。

| 文件 | 用途 |
|---|---|
| [init_pfcs18_params.m](../init_pfcs18_params.m) | 初始化 18 状态车辆、执行器及测量配置 |
| [identify_steering_actuator_from_test_data.m](../identify_steering_actuator_from_test_data.m) | 从转向实测数据辨识后轮执行器 |
| [verify_coordinate_and_force_signs.m](../verify_coordinate_and_force_signs.m) | 核对坐标、转向与力的符号 |
| [verify_plant_known_equations.m](../verify_plant_known_equations.m) | 核对已知车辆方程 |
| [verify_plant_known_tire_and_actuator.m](../verify_plant_known_tire_and_actuator.m) | 核对轮胎、载荷闭合与执行器 |
| [verify_plant_known_parameter_consistency.m](../verify_plant_known_parameter_consistency.m) | 核对车辆参数来源及物理一致性 |
| [verify_plant_known_implementation.m](../verify_plant_known_implementation.m) | 用隔离夹具验证 18 状态车辆实现 |
| [verify_reference_path_and_preview.m](../verify_reference_path_and_preview.m) | 核对参考路径、控制点、误差和预瞄 |
| [verify_sensor_chain_and_synchronizer.m](../verify_sensor_chain_and_synchronizer.m) | 核对传感器与同步器 |
| [run_sensor_provenance_single_scenario.m](../run_sensor_provenance_single_scenario.m) | 单场景核对测量来源和日志接线 |

</details>

<a id="fixed-baseline"></a>

<details>
<summary>固定模型控制基线（11）</summary>

包括基线审计、探索扫描和 QP 离线诊断。复现时按相应记录选择权重、输入和场景。

| 文件 | 用途 |
|---|---|
| [verify_fixed_mpc_controller.m](../verify_fixed_mpc_controller.m) | 固定模型控制器的基线审计 |
| [run_fixed_mpc_controller_evaluation.m](../run_fixed_mpc_controller_evaluation.m) | 单场景完整控制器评价 |
| [run_fixed_mpc_characterization_sweep.m](../run_fixed_mpc_characterization_sweep.m) | 可恢复的探索性特征扫描 |
| [run_fixed_mpc_path_speed_matrix.m](../run_fixed_mpc_path_speed_matrix.m) | 早期四路径、三速度覆盖 |
| [run_fixed_mpc_mirror_initial_condition.m](../run_fixed_mpc_mirror_initial_condition.m) | 成对比较镜像初始误差 |
| [run_fixed_mpc_weight_tuning.m](../run_fixed_mpc_weight_tuning.m) | 按预声明的名义场景整定权重 |
| [run_fixed_mpc_post_freeze_replay.m](../run_fixed_mpc_post_freeze_replay.m) | 冻结权重后的延迟工况重放 |
| [verify_fixed_mpc_endpoint_completion_policy.m](../verify_fixed_mpc_endpoint_completion_policy.m) | 用既有记录核对终点完成分类 |
| [diagnose_fixed_mpc_prediction_consistency.m](../diagnose_fixed_mpc_prediction_consistency.m) | 重放已保存数据，核对预测一致性 |
| [analyze_qp_solver_replay.m](../analyze_qp_solver_replay.m) | 离线重放保存的二次规划求解样本 |
| [analyze_qp_failure_ablation.m](../analyze_qp_failure_ablation.m) | 分解二次规划失败的原因 |

</details>

<a id="mhe-validation"></a>

<details>
<summary>MHE 自适应控制系统的模块验收与早期闭环（4）</summary>

这组顶层入口保留各自时期的配置。11 月的 MPG 使用冻结记录中显式给出的选项。

| 文件 | 用途 |
|---|---|
| [analyze_parameter_identifiability.m](../analyze_parameter_identifiability.m) | 可观测性与参数可辨识性的离线分析 |
| [run_mhe_module_acceptance.m](../run_mhe_module_acceptance.m) | 因果测量输入下的 MHE 模块验收 |
| [run_mhe_mpc_controller_evaluation.m](../run_mhe_mpc_controller_evaluation.m) | MHE-MPC 的单场景探索评价 |
| [run_mhe_anmpc_path_speed_matrix.m](../run_mhe_anmpc_path_speed_matrix.m) | 早期 MHE-ANMPC 四路径、三速度覆盖 |

</details>

<a id="mismatch-tools"></a>

<details>
<summary>车辆侧失配与外扰（4）</summary>

这些入口复用已知车辆的物理方程，使用各包规定的名义配置。11 月满载和软胎的实际入口另见本页的版本表。

| 文件 | 用途 |
|---|---|
| [run_mismatch_plant_validation.m](../run_mismatch_plant_validation.m) | 核对失配配置、测量隔离和三秒闭环接线 |
| [run_fixed_parameter_mismatch_comparison.m](../run_fixed_parameter_mismatch_comparison.m) | 早期恒定载荷失配对照 |
| [run_time_varying_mismatch_comparison.m](../run_time_varying_mismatch_comparison.m) | 按规定载荷曲线做时变失配对照 |
| [run_time_varying_disturbed_mismatch_comparison.m](../run_time_varying_disturbed_mismatch_comparison.m) | 时变载荷叠加指定侧向外力的对照 |

</details>

<a id="analysis-tools"></a>

<details>
<summary>结果对照、轨迹复核与论文图表（13）</summary>

各工具使用指定版本的已存记录。出图与分析可能创建独立的派生结果目录。

| 文件 | 用途 |
|---|---|
| [analyze_fixed_mpc_trajectories.m](../analyze_fixed_mpc_trajectories.m) | 检查已存固定 MPC 轨迹 |
| [compare_fixed_mhe_path_speed_matrix.m](../compare_fixed_mhe_path_speed_matrix.m) | 配对固定 MPC 与 MHE-MPC 的已存矩阵 |
| [compare_fixed_mhe_rl_path_speed_matrix.m](../compare_fixed_mhe_rl_path_speed_matrix.m) | 对照固定 MPC、MHE-MPC 和 RL 的已存矩阵 |
| [plot_fixed_mpc_performance.m](../plot_fixed_mpc_performance.m) | 绘制固定 MPC 的探索性性能图 |
| [plot_fixed_mpc_path_speed_matrix.m](../plot_fixed_mpc_path_speed_matrix.m) | 绘制固定 MPC 路径与速度矩阵 |
| [plot_mhe_anmpc_path_speed_matrix.m](../plot_mhe_anmpc_path_speed_matrix.m) | 绘制 MHE-ANMPC 路径与速度矩阵 |
| [plot_rl_td3_path_speed_matrix.m](../plot_rl_td3_path_speed_matrix.m) | 绘制 TD3 路径与速度矩阵 |
| [plot_rl_td3_preview_tracking.m](../plot_rl_td3_preview_tracking.m) | 绘制旧预瞄策略的轨迹对照 |
| [plot_fixed_mhe_tracking_revision.m](../plot_fixed_mhe_tracking_revision.m) | 绘制固定 MPC 与 MHE-MPC 的修订跟踪图 |
| [plot_fixed_mhe_rl_journal_tracking.m](../plot_fixed_mhe_rl_journal_tracking.m) | 绘制三类控制器的期刊格式轨迹图 |
| [plot_publication_figures.m](../plot_publication_figures.m) | 从存储的运行记录生成论文格式图表 |
| [replay_path_following.m](../replay_path_following.m) | 从 Analysis 记录回放收获机运动 |
| [verify_paper_prediction_alignment.m](../verify_paper_prediction_alignment.m) | 复核相应版本的论文预测模型与工程实现 |

</details>

<a id="independent-td3"></a>

<details>
<summary>独立 RL 的加载、训练、评价与诊断（21）</summary>

新实验通过 `load_final_rl_controller` 加载最终独立策略。名称含 `td3` 或 `current` 的历史入口按各自研发时期的协议复现。

| 文件 | 用途 |
|---|---|
| [load_final_rl_controller.m](../load_final_rl_controller.m) | 校验定版 MATLAB 权重并加载共享车速的独立 RL |
| [run_rl_td3_smoke_training.m](../run_rl_td3_smoke_training.m) | 最小规模的 TD3 训练链路验证 |
| [run_rl_td3_training.m](../run_rl_td3_training.m) | 独立转向策略训练 |
| [run_rl_td3_staged_training.m](../run_rl_td3_staged_training.m) | 按阶段使用教师和车辆训练策略 |
| [run_rl_td3_preview_training.m](../run_rl_td3_preview_training.m) | 预瞄策略的行为克隆、TD3 与跟踪测试 |
| [run_rl_td3_controller_evaluation.m](../run_rl_td3_controller_evaluation.m) | 按当期冻结策略做控制器评价 |
| [run_rl_td3_path_speed_matrix.m](../run_rl_td3_path_speed_matrix.m) | 运行 TD3 的四路径、三速度矩阵 |
| [run_rl_td3_current_mpc_comparison.m](../run_rl_td3_current_mpc_comparison.m) | 按当期策略与配对的 MPC 对照 |
| [run_rl_td3_current_tracking_simulation.m](../run_rl_td3_current_tracking_simulation.m) | 按当期策略做两条跟踪闭环 |
| [run_rl_td3_current_policy_direction.m](../run_rl_td3_current_policy_direction.m) | 干预单步动作，检查当期冻结策略的方向 |
| [run_rl_td3_local_action_diagnosis.m](../run_rl_td3_local_action_diagnosis.m) | 检查第一次动作干预的影响 |
| [run_rl_td3_near_action_probe.m](../run_rl_td3_near_action_probe.m) | 在训练工况探测邻近动作 |
| [run_rl_td3_near_pair_fit.m](../run_rl_td3_near_pair_fit.m) | 按预定预算拟合邻近动作对 |
| [run_rl_td3_near_pair_continuation.m](../run_rl_td3_near_pair_continuation.m) | 执行当期协议的邻近动作对续训 |
| [run_rl_td3_frozen_critic_diagnosis.m](../run_rl_td3_frozen_critic_diagnosis.m) | 离线诊断冻结价值网络 |
| [audit_rl_td3_control_design.m](../audit_rl_td3_control_design.m) | 用冻结数据审查旧策略的控制设计 |
| [audit_rl_td3_current_policy_direction.m](../audit_rl_td3_current_policy_direction.m) | 复核当期策略方向记录 |
| [audit_rl_td3_current_policy_training_signal.m](../audit_rl_td3_current_policy_training_signal.m) | 检查冻结训练记录中的更新信号 |
| [audit_rl_td3_frozen_critic.m](../audit_rl_td3_frozen_critic.m) | 独立复核冻结价值网络的数值计算 |
| [audit_rl_td3_near_pair_signal.m](../audit_rl_td3_near_pair_signal.m) | 审查邻近动作对损失与实际更新 |
| [audit_rl_td3_preview_results.m](../audit_rl_td3_preview_results.m) | 审查预瞄策略训练来源与已有结果 |

</details>

<a id="fusion-shared"></a>

<details>
<summary>融合、共享策略及其既有工作包（23）</summary>

融合入口仍使用原策略。此组同时包含正在被引用的基线、早期接线验证和多轮已结束的训练或修复程序。每个入口按自己的协议解释。

| 文件 | 用途 |
|---|---|
| [run_fusion_interface_validation.m](../run_fusion_interface_validation.m) | 合成输入下的融合接口核对 |
| [run_fusion_closed_loop_validation.m](../run_fusion_closed_loop_validation.m) | 融合控制器的短闭环验证 |
| [run_fusion_shared_rl_interface_validation.m](../run_fusion_shared_rl_interface_validation.m) | 共享策略与融合控制器的接口核对 |
| [run_fusion_shared_rl_closed_loop_validation.m](../run_fusion_shared_rl_closed_loop_validation.m) | 共享策略接入后的十秒闭环验证 |
| [run_fusion_shared_rl_straight_comparison.m](../run_fusion_shared_rl_straight_comparison.m) | 完整直线路径上的融合消融 |
| [run_fusion_td3_interface_validation.m](../run_fusion_td3_interface_validation.m) | 合成输入下的 TD3 融合训练接口检查 |
| [run_fusion_td3_collection_validation.m](../run_fusion_td3_collection_validation.m) | 冻结策略下的闭环数据采集核对 |
| [run_fusion_td3_critic_diagnosis.m](../run_fusion_td3_critic_diagnosis.m) | 用已声明训练数据诊断价值网络 |
| [run_fusion_td3_frozen_critic_training.m](../run_fusion_td3_frozen_critic_training.m) | 冻结策略后按协议训练价值网络 |
| [run_restored_shared_rl_baseline.m](../run_restored_shared_rl_baseline.m) | 恢复原策略的共享控制基线及其回归 |
| [run_rl_mhe_state_comparison.m](../run_rl_mhe_state_comparison.m) | 比较冻结策略使用不同状态观测的效果 |
| [run_shared_rl_verification.m](../run_shared_rl_verification.m) | 合成数据上的共享策略检查 |
| [run_shared_rl_closed_loop_verification.m](../run_shared_rl_closed_loop_verification.m) | 共享策略的诊断性短闭环 |
| [run_shared_rl_training.m](../run_shared_rl_training.m) | 共享策略训练协议入口，默认返回草案 |
| [run_shared_rl_training_pilot.m](../run_shared_rl_training_pilot.m) | 首轮共享策略训练与评价 |
| [run_shared_rl_path_speed_comparison.m](../run_shared_rl_path_speed_comparison.m) | 共享策略的路径与速度配对对照 |
| [run_shared_rl_teacher_refinement.m](../run_shared_rl_teacher_refinement.m) | 三组教师拟合修订 |
| [run_shared_rl_teacher_startup_repair.m](../run_shared_rl_teacher_startup_repair.m) | 教师示范下的起步修复 |
| [run_shared_rl_startup_repair.m](../run_shared_rl_startup_repair.m) | 起步样本与行为克隆对照 |
| [run_shared_rl_speed_curve_repair.m](../run_shared_rl_speed_curve_repair.m) | 按速度与曲率补充行为克隆样本 |
| [run_shared_rl_retention_repair.m](../run_shared_rl_retention_repair.m) | 保留既有能力的训练修复 |
| [run_shared_rl_equilibrium_repair.m](../run_shared_rl_equilibrium_repair.m) | 平衡点与受控动态的修复试验 |
| [run_shared_rl_speed_branch_repair.m](../run_shared_rl_speed_branch_repair.m) | 按速度分支修复并复核旧能力 |

</details>

<a id="smoke-models"></a>

<details>
<summary>早期演示和集成模型（7）</summary>

前四项属于已被取代的 16 状态原型。后三项保留 18 状态集成模型与烟测调用。当前闭环矩阵由各运行器组装模型。

| 文件 | 用途 |
|---|---|
| [init_pfcs_params.m](../init_pfcs_params.m) | 16 状态烟测原型的初始化 |
| [build_path_following_model.m](../build_path_following_model.m) | 构建早期 16 状态模型 |
| [open_path_following_model.m](../open_path_following_model.m) | 打开早期 16 状态模型 |
| [run_path_following_demo.m](../run_path_following_demo.m) | 构建并运行早期演示，保存烟测输出 |
| [build_path_following_model_18state.m](../build_path_following_model_18state.m) | 构建 18 状态集成模型 |
| [open_path_following_model_18state.m](../open_path_following_model_18state.m) | 打开已生成的 18 状态集成模型 |
| [run_path_following_demo_18state.m](../run_path_following_demo_18state.m) | 使用隔离控制夹具运行 18 状态烟测 |

</details>

<a id="vdb-archive"></a>

<details>
<summary>已归档的 VDB 14DOF 路线（5）</summary>

2026-08-21 已停止该路线的后续工作。以下五项保留旧接口、验收逻辑和已有证据的对应关系。

| 文件 | 用途 |
|---|---|
| [verify_plant_unknown_implementation.m](../verify_plant_unknown_implementation.m) | 旧独立车辆参数和后轮转向映射的审计 |
| [run_plant_unknown_vdb_preflight.m](../run_plant_unknown_vdb_preflight.m) | 旧 VDB 构建前提与参数映射审计 |
| [run_plant_unknown_integration_audit.m](../run_plant_unknown_integration_audit.m) | 旧模型结构与因果测量集成审计 |
| [run_plant_unknown_vdb_smoke.m](../run_plant_unknown_vdb_smoke.m) | 旧模型短时开环烟测 |
| [run_plant_unknown_openloop_acceptance.m](../run_plant_unknown_openloop_acceptance.m) | 旧模型独立开环验收程序 |

</details>

<a id="compatibility-entries"></a>

<details>
<summary>兼容入口与转调目标（16）</summary>

左栏名称和调用签名为已有调用方保留。右栏列出实际转到的函数或脚本。

| 保留的旧名称 | 实际转到的函数或脚本 |
|---|---|
| [run_g01_sign_audit.m](../run_g01_sign_audit.m) | `verify_coordinate_and_force_signs` |
| [run_g02_equation_audit.m](../run_g02_equation_audit.m) | `verify_plant_known_equations` |
| [run_g03_dynamics_audit.m](../run_g03_dynamics_audit.m) | `verify_plant_known_tire_and_actuator` |
| [run_g04_actuator_id.m](../run_g04_actuator_id.m) | `identify_steering_actuator_from_test_data` |
| [run_g04b_parameter_check.m](../run_g04b_parameter_check.m) | `verify_plant_known_parameter_consistency` |
| [run_g06_reference_audit.m](../run_g06_reference_audit.m) | `verify_reference_path_and_preview` |
| [run_g07_sensor_audit.m](../run_g07_sensor_audit.m) | `verify_sensor_chain_and_synchronizer` |
| [run_g08_controller_audit.m](../run_g08_controller_audit.m) | `verify_fixed_mpc_controller` |
| [run_g08_qp_failure_ablation.m](../run_g08_qp_failure_ablation.m) | `analyze_qp_failure_ablation` |
| [run_g08_qp_replay_audit.m](../run_g08_qp_replay_audit.m) | `analyze_qp_solver_replay` |
| [run_g09a_identifiability.m](../run_g09a_identifiability.m) | `analyze_parameter_identifiability` |
| [run_plant18_validation.m](../run_plant18_validation.m) | `verify_plant_known_implementation` |
| [run_fixed_mpc_characterization.m](../run_fixed_mpc_characterization.m) | `run_fixed_mpc_characterization_sweep` |
| [run_fixed_mpc_journal_figures.m](../run_fixed_mpc_journal_figures.m) | `plot_publication_figures` |
| [run_fixed_mpc_performance_plots.m](../run_fixed_mpc_performance_plots.m) | `plot_fixed_mpc_performance` |
| [run_fixed_mpc_trajectory_review.m](../run_fixed_mpc_trajectory_review.m) | `analyze_fixed_mpc_trajectories` |

</details>

## 管理记录与协作规则

权威要求查项目契约和已通过的理论门。计划和矩阵记录阶段依赖及正式实验草案。既有进展、不可变证据和代码用于核对实现。总览只提供导航。[项目契约](PROJECT_CONTRACT.md) · [理论确认门](THEORY_GATES.md) · [总体计划](PROJECT_PLAN.md) · [实验矩阵](EXPERIMENT_MATRIX.md)

8 月的功能快照、命名映射和终点口径仍按原日期查阅。接续提示词保留部分早期科学摘要，继续工作以最新用户决定、契约和对应工作包为准。[功能基线快照](FUNCTION_BASELINE_AND_MIGRATION.md) · [命名与分类](PROGRAM_NAMING_AND_CLASSIFICATION.md) · [终点与同步口径](ENDPOINT_AND_SYNCHRONIZATION_POLICY_REVIEW.md) · [接续提示词](PROJECT_CONTINUATION_PROMPT.md) · [早期进展](PROGRESS.md)

<details>
<summary>展开项目已有的七项协作共识</summary>

1. **当前代码与文档关系**：工程结构、现有可观察行为和已实现事实，以当前代码与不可变证据为准，文档随代码同步；如果代码与用户最新决定、项目契约或已通过的理论口径冲突，必须显式登记并另行申请处理，不能静默修改理论来迁就代码。
2. **交流必须直观、简洁**：面向用户使用中文名称或含义明确的英文技术名称，先给结论和紧凑表格，技术细节按需展开；内部编号只作为理论门、版本或证据索引，不作为用户的选择项或批准口令。
3. **代码按目标和模块整理**：稳定代码按四个子目标和技术模块分类，阶段只记录工作流与验收状态。
4. **整理不能丢功能**：整理与功能开发分包；首次迁移保留公开函数名、调用签名和薄兼容入口，一次只整理一个模块，无法证明等价时必须退出整理包。
5. **只读无需批准，修改前先获同意**：读取文件、只读检索、核对和分析可直接进行，仍遵守项目边界与历史材料使用限制。修改、创建、移动、重命名、删除，以及实验、仿真、训练或会改变文件和外部状态的命令、测试及工具动作前，须列明目标、准确对象、影响、不做事项、验证方法和风险，取得用户明确同意；已批准范围不重复申请，新增修改或实验范围需另行批准。完成后报告实际变化与验证结果。
6. **结果不可静默改写**：只有配置、设计和指标版本完全一致的运行中目录可以恢复；历史目录和已封存目录只读；派生分析写入新目录并独立封存。
7. **持续维护进度表**：获批工作确实改变项目状态、证据或治理信息时，同步更新 [当前进度表](CURRENT_STATUS.md)，不用主观百分比掩盖缺口。

</details>

文件整理与暂存位置见[11 月 24 日整理记录](CURRENT_STATUS.md#inventory-20261124)。后续工作从[当前项目状态](CURRENT_STATUS.md)接续。
