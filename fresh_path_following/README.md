# Path Following Control System

收获机路径跟踪现行工程（`AUTHORITATIVE_NEW_REBUILD`）。2026-12-01 定版的**独立 RL 控制器为 13 点预瞄的 PPO 第 15 轮策略**，四档作业车速共用一套权重。在工程目录执行 `policy = load_final_rl_controller();` 即可加载。本次定版依据是 11 月 30 日的新双 Ω 路径对照。[最终 RL 采用记录](docs/RL_FINAL_ADOPTED_RESULT.md) · [双 Ω 验证报告](results/rl13_shared_omega_20261130/结果报告.md)

**截至 2026-12-03，三种独立控制器已定版，第四种 MHE-MPC + RL 融合已完成连续双 Ω 的交接复验。** Fixed-MPC、MHE-MPC 和独立 RL 已重跑 708 个工况。另取四条留出路径，在 2.0 m/s、空载、参数匹配的两种纵向力条件下连续驾驶。提前 2 s 给 RL 80% 转向权，使合并长圆弧横向 RMS 从 59.16 降至 43.59 cm。完整掉头结束后再交给 MHE-MPC 6 s，使持续回带由 10/16 增至 16/16。项目处于核心系统补齐阶段，正式实验矩阵仍是草案。[连续双 Ω 实际轨迹与误差](results/fusion_continuous_20261202/结果报告.md) · [逐场成绩](results/fusion_continuous_20261202/逐场成绩.md) · [项目状态](docs/CURRENT_STATUS.md) · [理论确认门](docs/THEORY_GATES.md)

## 从这里开始

| 要找的内容 | 入口 |
|---|---|
| 四个子目标、现行版本、哪些旧文件还要保留 | [项目总览](docs/PROJECT_OVERVIEW.md) |
| 按用途查找顶层 MATLAB 文件，或从旧函数名找到新入口 | [114 个顶层文件索引](docs/PROJECT_OVERVIEW.md#matlab-entries) · [16 个兼容入口对照](docs/PROJECT_OVERVIEW.md#compatibility-entries) |
| 已知车辆、参考路径与同步测量 | [18 状态初始化](init_pfcs18_params.m) · [参考路径核对](verify_reference_path_and_preview.m) · [测量与同步核对](verify_sensor_chain_and_synchronizer.m) |
| 固定 MPC 和 MHE-MPC | [固定控制器核对](verify_fixed_mpc_controller.m) · [MHE-MPC 的 MPG 冻结配置](docs/MHE_MPC_FREEZE.md) · [同场景对照使用的配置代码](tests/mpc_confirm_c1/c1_case.m) |
| 最终独立 RL | [MATLAB 加载入口](load_final_rl_controller.m) · [定版清单](models/final_rl_controller.json) · [冻结权重](results/rl13_shared_omega_20261130/candidate.mat) |
| MHE-MPC + RL 融合（开发验证） | [连续双 Ω 交接与原始记录](results/fusion_continuous_20261202/运行记录.md) · [单个掉头的同状态试验](results/fusion_handoff_20261202/结果报告.md) · [首轮三种权重规则对照](results/fusion13_pilot_20261202/结果报告.md) · [每拍下发转角的接线](docs/FUSION_IMPLEMENTATION.md) |
| 历史融合与独立 RL | [10 月融合分支的策略](src/restored_shared_rl_baseline_protocol.m) · [11 月切换还原记录](results/rl_fusion_switch_rs1_20261116/REPORT.md) · [M-s04 冻结记录](docs/RL_CANDIDATE_FREEZE.md) |
| 各版本的工况对照 | [定版三控制器全场景复验](results/final_three_matrix_20261201/结果报告.md) · [最终 RL 的车速波动对照](results/rl13_shared_omega_20261130/结果报告.md) · [M-s04 轮胎变软](results/rl_plant_mismatch_p1b_20261118/REPORT.md) · [M-s04 满载](results/rl_plant_mismatch_pm1_20261117/REPORT.md) |
| 工作记录 | [工作包记录](docs/CURRENT_STATUS.md) · [本次暂存清单及原路径](docs/CURRENT_STATUS.md#inventory-20261124) |

## 研究边界与协作

所有正式对照共用手写的 18 状态 Plant-Known。固定 MPC 使用同步测量，MHE-ANMPC 使用因果状态与参数估计，两套控制器各自拥有独立的 MPC 实现。车辆真值只进入 Analysis。原 VDB 14DOF 路线已于 2026-08-21 归档，相关模型、入口和证据原位保留。[项目契约](docs/PROJECT_CONTRACT.md)

研究决定依次查用户最新明确决定、项目契约、已通过的理论门、总体计划和实验矩阵。工程采用的具体版本可从上表追到冻结记录与实际入口。[总体计划](docs/PROJECT_PLAN.md) · [实验矩阵草案](docs/EXPERIMENT_MATRIX.md)

## 早期实现与运行示例

<details>
<summary>展开 2026 年 8 月的已知车辆模型、历史验收和探索性示例</summary>

以下数值、配置与示例属于当时的实现。复现具体工作包时，以该包记录的入口和配置为准。[当期进展](docs/PROGRESS.md) · [功能基线快照](docs/FUNCTION_BASELINE_AND_MIGRATION.md)

### 已知车辆固定模型闭环

```text
路径/误差/预瞄
        ↓
同步测量 -> 动态固定模型预测控制 -> δcmd 非直通端口
        ↑                              ↓
        └--------- 18 状态 Plant-Known
                                       ↑
                            8 路速度/环境直通端口
```

当时已实现以下部件。

- 18 状态平面双轨 Plant-Known；
- 四轮旋转和侧偏角松弛；
- 后轮 Ackermann；
- Fiala 横向力和摩擦椭圆缩放；
- 同一 RHS 的隐式载荷闭合；
- 由空机和载荷分布生成的准静态 \(m,l_f,l_r,h_G,I_z\) 调度；
- 显式外力作用高度进入俯仰/侧倾载荷转移；
- dynamic play-like 转向回差状态 \(z_h\)；
- Plant 内部速度 PI 状态 \(\xi_v\) 与抗饱和；
- 二阶后轮转向及角度/速率限制；
- 割台控制点、最近点/Frenet 误差、路径库和曲率预瞄（历史索引 G06）；
- Sensor S-Function、噪声/时延/量化/同步使能门与 Truth 隔离（历史索引 G07）；
- 标准对照组 Fixed-MPC（独立 6 状态预测引擎；场景初始化完成后由
  `fixed_mpc_initial_parameter_snapshot` 一次性复制 Plant 在 t=0 给定且 MPC 可表达的
  物理参数，随后整场冻结；运行时不读取 Plant 参数或 Truth，θ0 接口仅为 MHE 保留）：
  Np=Nc=13（5 Hz 拍长，2.6 s 时域）、无 move blocking、逐拍 16°/s（3.2°/拍）、
  LTV↔NL 硬切换、完整 104 行软约束；端到端预算 200 ms = MHE 80 + MPC 100 + 开销 20；
- 独立 MHE-ANMPC `anmpc_*` 栈：MHE 状态进入测量融合，MHE 参数每拍进入
  预测线性化、非线性滚动、终端模型和 QP；无当前数值解保持最近有效参数，
  首次有效解前使用 θ0；
- 两套控制器分别实现数值等价的 active-set solver profile、
  shift→顺序投影→当前 QP 重算 slack 的可行 warm start，以及控制 QP
  触顶 fail-loud 回退；
- Plant 双输入端口：`delta_cmd` 无直接馈通，其余 8 路直接馈通；
- Simulink 模型、日志、指标和结果图。

Fixed-MPC 的初始参数规则自 2026-08-25 起为 `COPY_PLANT_T0_THEN_FREEZE`。载荷选择、
`rhoCalpha` 和允许的 Plant 参数覆盖先形成场景 t=0 Plant，随后只把质量、横摆惯量、
轴距分配、前后轴侧偏刚度、控制点力臂和转向执行器参数的数值快照交给 Fixed-MPC；
`controller_sfun` 将该快照作为不可调参数使用，运行期间没有 Plant 参数或 Truth 输入。
历史封存 Fixed-MPC 结果仍绑定原有“覆盖前名义模型”口径，只读保留，不能与新口径
结果混作严格成对比较。MHE-ANMPC 的独立 θ0 和运行时参数更新策略未随本次变更修改。

当时记录的验证与冻结事项包括以下几项。

- 正式实验前对固定控制冻结权重及完整配置的项目级哈希冻结（历史索引 G12A）；
- MHE-ANMPC 的多场景估计精度、代价函数质量、闭环收益、稳定性和正式联合实时性验证；
- 轮胎/λf/Iz/速度环占位参数的额外实测标定（当前仍 `UNVALIDATED`）；
- 模型失配与外扰的正式实验矩阵。

当前冻结权重实现的入口等价回归中，六轮均为 CV1–CV5 全通过、1104/1104
有效控制拍求解成功、零触顶/超期/fallback；最大 active-set 迭代 92（距上限
108），缓存查询/命中/未命中为 1104/1057/47。六轮最大控制核心耗时为
26.10–32.21 ms，均低于 70 ms 门限；这些墙钟值只用于整理等价诊断，不是论文
结果、物理高保真证明或控制器对比结论。

### 已有示例

以下示例从已选定的 `fresh_path_following` 工程目录执行。部分调用会构建模型、运行仿真或写结果，执行范围以对应工作包为准。

```matlab
metrics = run_path_following_demo_18state();
validation = verify_plant_known_implementation();
referenceAudit = verify_reference_path_and_preview();
sensorAudit = verify_sensor_chain_and_synchronizer();
controllerAudit = verify_fixed_mpc_controller();
open_path_following_model_18state();
```

探索性 MHE-ANMPC 场景入口为 `mhe_mpc_scenario_runner`，默认使用 M4 全参数
估计。该入口只用于开发验证；参数效果和控制收益必须在运行后由 Analysis 评价，
不能因为求解器返回了参数就宣称 MHE 或 ANMPC 有效。

四路径×三速度的探索性覆盖入口为 `run_mhe_anmpc_path_speed_matrix`。无输入调用会
串行运行直线、左转、右转、S 弯与 0.8、1.25、2.0 m/s 的十二个 Plant-Known
场景，并为每个场景保存原始 MAT、Controller 时序、MHE 参数/诊断、终止记录和
摘要；`"plan"` 调用只返回清单，不写结果。2026-08-25 的已封存记录位于
`results/mhe_anmpc_path_speed_matrix/run_20260825_175651_321`：十二个场景记录完整，
十一个到达路径终点，左转 2.0 m/s 因 `REFERENCE_INVALID` 只完成 93.584%；MHE
有效拍比例为 96.31%–98.23%，但各场景 MHE 求解时间 p95 均超过 80 ms。该结果仅为
`EXPLORATORY_NOT_OFFICIAL`、`DIAGNOSTIC_ONLY`，不能证明估计精度、代价函数质量、
相对 Fixed-MPC 的收益、联合实时性或论文结论。

上述封存记录的只读绘图入口为 `plot_mhe_anmpc_path_speed_matrix`；`"plan"` 仅返回
二十张图的预声明，`"run"` 从原始 MAT 重建 Analysis 指标和对齐序列，不重新运行
控制仿真。最终图包位于
`results/mhe_anmpc_path_speed_matrix_plots/run_20260825_190027_460`，包含十二张单场景
综合图、四张同路径三速度对比图、跟踪/MHE运行/最终参数三张总览图以及一张左转
2.0 m/s 失败诊断图；10/10 检查通过并已封存。图表仍为
`EXPLORATORY_NOT_OFFICIAL`、`DIAGNOSTIC_ONLY`，不能作为正式论文结论。

按 Plant t=0 一次性复制并整场冻结的新参数口径，Fixed-MPC 的独立十二场景入口为
`run_fixed_mpc_path_speed_matrix`。2026-08-25 的封存结果位于
`results/fixed_mpc_path_speed_matrix/run_20260825_222731_778`：直线、左转、右转和
S 弯在 0.8、1.25、2.0 m/s 下共 12/12 场景均为 `SUCCESS`、到达终点且完成度
100%，真实横向误差 RMSE 为 0.079494–0.355477 m；MPC 核心耗时 p95 为
2.8316–3.5006 ms，累计 4647 个控制拍中 1 个超过 200 ms，求解成功率均为
100%、总回退为 0。十二个 Fixed 初始参数快照均与各自 Plant t=0 完全一致，哈希均为
`df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f`，运行时
Plant 参数读取、Truth 读取和参数更新均禁用。该入口支持从中断的 OPEN 目录只读恢复
已完成场景，并显式保存复用来源；本次前两个场景采用该方式恢复，其余十个场景各运行
一次，未为汇总而重复仿真。

对应只读绘图入口为 `plot_fixed_mpc_path_speed_matrix`，最终图包位于
`results/fixed_mpc_path_speed_matrix_plots/run_20260825_225432_041`，包含十二张单场景
综合图、四张同路径三速度对比图、跟踪运行总览、MPC 实时性总览、Fixed 初始参数总览
和结果/约束/失败诊断图，共二十张；10/10 图表检查通过并已封存。矩阵和图包均为
`EXPLORATORY_NOT_OFFICIAL`、`DIAGNOSTIC_ONLY`、`conclusion_allowed=false`。
现有 MHE-ANMPC 矩阵使用其独立 θ0，而该 Fixed-MPC 矩阵使用 Plant t=0 快照，二者
初值语义不对称，当前不能直接据此形成自适应收益或正式控制器比较结论。

该集成示例的模型为 `models/PathFollowingControlSystem18State.slx`，结果位于
`results/`；专项测试每次写入 `results/plant18_validation/run_*` 的独立
目录。原 16 状态烟雾模型只作为被 18 状态实现取代的隔离证据，不再是
当前入口。

已知车辆完整实现一致性检查的当前直观入口为
`verify_plant_known_implementation`；`run_plant18_validation` 保留为兼容
入口。该检查使用合成夹具，仅属于实现烟雾验证，
`conclusion_allowed=false`；通过不证明真实收获机参数、高保真或控制性能。

参考路径与预瞄验证的当前直观入口为 `verify_reference_path_and_preview`；
`run_g06_reference_audit` 保留为兼容入口。该入口只审计已声明的路径几何、
误差与预瞄语义，产物仍为 `UNVALIDATED_SMOKE_TEST_ONLY`、
`conclusion_allowed=false`，不验证控制性能。

传感器链与同步器验证的当前直观入口为
`verify_sensor_chain_and_synchronizer`；`run_g07_sensor_audit` 保留为兼容
入口。该入口只审计已声明的量测、噪声与量化、时延、同步、失效和总线语义；
产物仍为 `UNVALIDATED_SMOKE_TEST_ONLY`、`conclusion_allowed=false`，不验证
控制性能。噪声、时延和非 GNSS 采样率仍为未验证典型值。

固定模型预测控制器验证的当前直观入口为 `verify_fixed_mpc_controller`；
`run_g08_controller_audit` 保留为兼容入口。本次整理不改变冻结权重、求解器
配置、约束、热启动、失败回退或验证判据。控制器既有作用域内验证状态保持不变，
`conclusion_allowed=false`；该入口不能形成与自适应控制器的正式性能比较结论。

固定模型控制特征扫描的当前直观入口为
`run_fixed_mpc_characterization_sweep`；`run_fixed_mpc_characterization` 保留为
相同可选单输入、单输出的兼容入口。无输入调用可能启动长时探索矩阵，因此不列入
快速运行示例。新运行会从当前控制配置生成配置档案和四项指纹，并显式使用拆分
“性能评分窗”和“终点完成确认窗”的 327 字段 `PFCS_METRICS_V4`；旧策略仍可按
299 字段 `PFCS_METRICS_V3` 精确重算既有记录。只有配置、设计和指标版本完全一致的
运行中目录可以恢复。
已封存目录和未带生命周期标记的历史目录均为只读，旧指标不会在恢复时自动迁移或
覆盖。成功完成的结果目录会生成内容清单并封存。

固定模型终点完成口径的只读实现回归入口为
`verify_fixed_mpc_endpoint_completion_policy`。该入口不会运行 Simulink 或重新仿真；它
只读核对指定的封存扫描，验证旧 299 字段逐字段兼容、新 327 字段分类、故障优先和
禁止滚动宽限，并把派生证据写入
`results/fixed_mpc_endpoint_completion_policy_validation/run_*` 后独立封存。

固定模型控制性能绘图只读检查来源证据，并把图、对齐数据和说明写入新的时间戳目录，
完成后独立封存，不再写回历史扫描目录。当前 `FROZEN_AFTER_TUNING_SET` 权重下的
完整探索扫描已经验证并封存；终点策略回归没有改写该目录，也没有运行新的仿真。
结果继续属于
`EXPLORATORY_NOT_OFFICIAL`、`DIAGNOSTIC_ONLY`、`conclusion_allowed=false`，
不授权正式实验或论文比较结论。

</details>
