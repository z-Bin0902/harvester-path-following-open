# 程序命名与分类规范

> 文档标识：`AUTHORITATIVE_NEW_REBUILD`
> 状态：`LOCKED_REQUIREMENT`（新增程序立即生效）
> 版本：1.24
> 生效日期：2026-07-31
> 更新日期：2026-08-25

2026-12-02 文件索引见[项目总览](PROJECT_OVERVIEW.md#matlab-entries)。现行独立 RL 使用顶层策略加载函数。MHE-MPC 与 RL 的融合运行及接线核对使用专门的实验入口。§4 和 §5 记录命名整理当时的映射与清单。[独立 RL 加载入口](../load_final_rl_controller.m) · [融合实现与运行入口](FUSION_IMPLEMENTATION.md)

## 1. 为什么要有这份规范

现有顶层脚本大量使用门代号命名（`run_g01_*`、`run_g08_*`、`run_g09a_*`）。
代号只有读过 `THEORY_GATES.md` 的人才知道含义，而且同一个门下混着"只读审计"、
"跑仿真"、"只出图"三种完全不同性质的程序，从文件名看不出哪个会写数据、哪个
会跑几小时、哪个可以随便重跑。

本规范要求：**文件名一眼说明"做什么"和"会不会跑仿真"，门代号退到文件头部
和产物元数据里**。门代号本身不废除——它是 `PROJECT_CONTRACT.md` 锁定的治理
词汇，只是不再充当文件名。

## 2. 目录分类

| 位置 | 内容 | 判别标准 |
|---|---|---|
| `src/` | 共享实现库 | 被别的程序调用，自己不是用户入口；集中式结果生命周期服务可受入口委托执行受保护写入 |
| 顶层 `*.m` | 可执行入口 | 直接运行，产出 `results/` 下的证据目录 |
| `docs/` | 权威文档 | 门、契约、计划、矩阵、进展 |
| `results/<研究名>/run_<时间戳>/` | 受管结果 | 运行中目录仅允许配置完全匹配时恢复；成功后封存，封存后不可写 |

`src/` 内按**模块名前缀**分组，与契约的四大模块对应：

| 前缀 | 模块 | 示例 |
|---|---|---|
| `plant_known_*` | Plant（已知） | `plant_known_18state_sfun.m` |
| `plant_unknown_*` | Plant（未知，VDB） | `plant_unknown_params.m`、`plant_unknown_rear_steer_map.m` |
| `reference_*` | Reference | `reference_path_eval.m` |
| `sensor_*` | Sensor | `sensor_synchronizer.m` |
| `controller_*` | Controller（Fixed-MPC 独立栈） | `controller_core_step.m` |
| `anmpc_*` | Controller（MHE-ANMPC 独立栈） | `anmpc_core_step.m` |
| `mhe_*` | Estimator | `mhe_window_fim.m` |
| `pfcs_*` | Analysis 通用工具 | `pfcs_metrics.m` |

## 3. 顶层入口的动词前缀

只用五个动词，含义互斥：

| 前缀 | 含义 | 是否跑仿真 | 是否写 `results/` |
|---|---|---|---|
| `verify_` | 对实现、配置和既有证据只读的审计：逐条核对已声明方程/符号/语义；允许隔离小算例，并只向新的时间戳目录写入不可变证据，不得覆盖既有结果 | 否（或只跑隔离的小算例） | 是 |
| `run_` | 实验驱动：跑闭环仿真并产出 ledger 证据 | **是，可能很久** | 是 |
| `analyze_` | 只读后处理：从已有不可变记录算表、算统计、写报告 | 否 | 是 |
| `plot_` | 只读绘图：只出图，不产生新数值结论 | 否 | 是 |
| `build_` | 生成模型或数据资产 | 否 | 视情况 |

命名格式：`<动词>_<模块或对象>_<具体内容>.m`，全小写下划线，不含门代号、
不含日期、不含版本号。

**门代号的去处**：写在文件第一行帮助文本里，形如
`% Gate: G08. Status label: TUNING_SET.`，并写进产物的 `meta` 与 README。
`THEORY_GATES.md` 引用程序时用新文件名并在括号里标门。

## 4. 现有程序的改名映射（逐项批准）

改名会同时影响代码调用、文档引用和"可从干净会话复现"的声明。因此每一项都必须
单独批准，并在同一工作中完成新入口、旧兼容入口、相关当前文档和最小充分回归。
除表后“已实施项”明确记录的入口外，其余均未获批准，现有文件名保持不变；批准
一项不自动批准其他项。

| 现名 | 建议新名 | 类别 | 门 |
|---|---|---|---|
| `run_g01_sign_audit.m` | `verify_coordinate_and_force_signs.m` | verify | G01 |
| `run_g02_equation_audit.m` | `verify_plant_known_equations.m` | verify | G02 |
| `run_g03_dynamics_audit.m` | `verify_plant_known_tire_and_actuator.m` | verify | G03 |
| `run_plant18_validation.m` | `verify_plant_known_implementation.m` | verify | G02–G04 |
| `run_g04_actuator_id.m` | `identify_steering_actuator_from_test_data.m` | build | G04 |
| `run_g04b_parameter_check.m` | `verify_plant_known_parameter_consistency.m` | verify | G04-B |
| `run_g06_reference_audit.m` | `verify_reference_path_and_preview.m` | verify | G06 |
| `run_g07_sensor_audit.m` | `verify_sensor_chain_and_synchronizer.m` | verify | G07 |
| `run_g08_controller_audit.m` | `verify_fixed_mpc_controller.m` | verify | G08 |
| `run_g08_qp_replay_audit.m` | `analyze_qp_solver_replay.m` | analyze | G08 |
| `run_g08_qp_failure_ablation.m` | `analyze_qp_failure_ablation.m` | analyze | G08 |
| `run_g09a_identifiability.m` | `analyze_parameter_identifiability.m` | analyze | G09-A |
| `run_fixed_mpc_characterization.m` | `run_fixed_mpc_characterization_sweep.m` | run | — |
| `run_fixed_mpc_trajectory_review.m` | `analyze_fixed_mpc_trajectories.m` | analyze | — |
| `run_fixed_mpc_performance_plots.m` | `plot_fixed_mpc_performance.m` | plot | — |
| `run_fixed_mpc_mirror_initial_condition.m` | `run_initial_offset_sign_study.m` | run | — |
| `run_fixed_mpc_weight_tuning.m` | `run_controller_weight_tuning.m` | run | G08-W |
| `run_fixed_mpc_post_freeze_replay.m` | `run_frozen_weight_replay.m` | run | G08-W |
| `run_fixed_mpc_journal_figures.m` | `plot_publication_figures.m` | plot | — |
| `build_path_following_model_18state.m` | `build_plant_known_smoke_model.m` | build | — |
| `run_path_following_demo_18state.m` | 保留为隔离的历史 smoke/兼容入口；只有另行批准并完成依赖闭包、入口解析、外部调用核对和干净会话回归后才可退役 | run | 历史 fixture |

**已实施项（截至 2026-08-04）**：

- `analyze_qp_failure_ablation.m` 已成为 QP 失败离线分析的直观主入口；
  `run_g08_qp_failure_ablation.m` 保留为相同双输入、单输出的薄兼容入口。
- `analyze_qp_solver_replay.m` 已成为 QP 求解器重放离线分析的直观主入口；
  `run_g08_qp_replay_audit.m` 保留为相同可选单输入、单输出的薄兼容入口。
- `analyze_parameter_identifiability.m` 已成为参数可辨识性离线分析的直观主入口；
  `run_g09a_identifiability.m` 保留为相同零输入、单输出的薄兼容入口。
- `analyze_fixed_mpc_trajectories.m` 已成为固定模型控制轨迹离线分析的直观主脚本；
  `run_fixed_mpc_trajectory_review.m` 保留为薄兼容脚本，继续保持调用者工作区、当前
  目录依赖和输出行为。
- `plot_fixed_mpc_performance.m` 已成为固定模型控制性能图表的直观主脚本；
  `run_fixed_mpc_performance_plots.m` 保留为薄兼容脚本。当前主脚本只读检查来源证据，
  把图、对齐数据和说明写入独立时间戳目录并封存，不再写回来源扫描目录。
- `plot_publication_figures.m` 已成为固定模型控制论文图表的直观主入口；
  `run_fixed_mpc_journal_figures.m` 保留为相同零输入、单输出的薄兼容入口，继续保持
  输入证据选择、时间戳输出目录、返回结构和图形全局状态副作用。
- `verify_plant_known_parameter_consistency.m` 已成为已知车辆参数一致性验证的直观主入口；
  `run_g04b_parameter_check.m` 保留为相同零输入、单输出的薄兼容入口，继续保持
  参数来源、六组一致性检查、返回结构、控制台输出、路径副作用及隔离临时模型和
  工作区清理行为。
- `verify_coordinate_and_force_signs.m` 已成为已知车辆坐标、单位及力/角度符号验证的
  直观主入口；`run_g01_sign_audit.m` 保留为相同零输入、单输出的薄兼容入口，继续
  保持五类测试向量、镜像检查、首个连续测试窗口、全时域轮胎符号不变量、返回结构、
  控制台和路径副作用、隔离临时模型、图形清理及时间戳结果目录行为。静态反向还原
  和独立动态等价回归均已通过。
- `verify_plant_known_equations.m` 已成为已知车辆方程验证的直观主入口；
  `run_g02_equation_audit.m` 保留为相同零输入、单输出的薄兼容入口，继续保持力装配、
  几何与垂向恒等、质量属性比较、变质量方向、载荷转移、返回结构、控制台和路径
  副作用、隔离临时模型与图形清理、时间戳结果结构及原判定结果。静态反向还原和
  十个独立 MATLAB 场景的动态等价回归均已通过。
- `verify_plant_known_tire_and_actuator.m` 已成为已知车辆轮胎、载荷、执行器和数值闭合
  验证的直观主入口；`run_g03_dynamics_audit.m` 保留为相同零输入、单输出的薄兼容
  入口，继续保持纵向滑移、侧偏松弛、轮胎律与摩擦椭圆、失效锁存、转向死区五组
  原判定，以及返回结构、控制台、路径副作用、隔离临时模型、图形清理和时间戳结果
  目录行为。新主体反向还原后与整理前源码完全一致；原实现、新主入口和兼容入口
  各两种调用方式的六个独立 MATLAB 成功场景及签名错误回归均已通过。
- `verify_plant_known_implementation.m` 已成为已知车辆完整实现一致性烟雾验证的直观
  主入口；`run_plant18_validation.m` 保留为相同零输入、单输出的薄兼容入口，继续保持
  S00–S04 五类验证场景、返回结构、控制台、路径副作用、内存模型构建与清理、图形
  状态及 `results/plant18_validation/run_*` 时间戳结果目录行为。新主体反向还原后与
  整理前源码完全一致；原实现、新主入口和兼容入口各两种调用方式的六个独立 MATLAB
  成功场景及签名错误回归均已通过。该入口仍为 `UNVALIDATED_SMOKE_TEST_ONLY`、
  `conclusion_allowed=false`；本次整理只改变入口导航。
- `identify_steering_actuator_from_test_data.m` 已成为基于实测数据辨识转向执行器的
  直观主入口；`run_g04_actuator_id.m` 保留为相同零输入、单输出的薄兼容入口，继续
  保持实测试验数据、辨识流程、参数结果、返回结构、控制台、路径和图形副作用，
  以及 `results/g04_actuator_id/` 证据产物语义。新主体反向还原后与整理前源码完全
  一致；原实现、新主入口和兼容入口各两种调用方式的六个独立 MATLAB 成功场景及
  签名错误回归均已通过。本次整理只改变入口导航，不重新辨识参数，也不改变既有
  结果或科学状态。
- `verify_reference_path_and_preview.m` 已成为参考路径、误差与预瞄验证的直观主入口；
  `run_g06_reference_audit.m` 保留为相同零输入、单输出的薄兼容入口，继续保持五类
  检查、返回结构、控制台、路径与图形副作用，以及
  `results/g06_reference_audit/run_*` 时间戳证据目录行为。新主体反向还原后与整理前
  源码完全一致；原实现、新主入口和兼容入口各两种调用方式的六个独立 MATLAB 成功
  场景及签名错误回归均已通过。本次整理只改变入口导航，不改变路径几何、符号、
  阈值、算法常数、结果结构或科学状态。
- `verify_sensor_chain_and_synchronizer.m` 已成为传感器量测链与同步器验证的直观主入口；
  `run_g07_sensor_audit.m` 保留为相同零输入、单输出的薄兼容入口，继续保持 SV1–SV5
  五类检查、随机种子与配对语义、返回结构、控制台、路径与图形副作用，以及
  `results/g07_sensor_audit/run_*` 时间戳证据目录行为。新主体反向还原后与整理前源码
  完全一致；原实现、新主入口和兼容入口各两种调用方式的六个独立 MATLAB 成功场景
  及签名错误回归均已通过，六次运行的 348,273 个数值元素、摘要和解码图像完全一致。
  本次整理只改变入口导航，不改变量测、噪声、量化、时延、同步、失效、总线字段、
  结果结构或科学状态。
- `verify_fixed_mpc_controller.m` 已成为固定模型预测控制器验证的直观主入口；
  `run_g08_controller_audit.m` 保留为相同零输入、单输出的薄兼容入口，继续保持 CV1–CV5
  五类验证、冻结配置与权重、求解器及约束、热启动与失败回退、返回结构、控制台、
  路径、隔离模型和 `results/g08_controller_audit/run_*` 时间戳证据目录行为。新主体
  反向还原后与整理前源码完全一致；原实现、新主入口和兼容入口各两种调用方式的六个
  独立 MATLAB/Simulink 成功场景及签名错误回归均已通过。六轮 25,906 个稳定数值元素
  精确一致，10,137 个墙钟耗时元素全部符合预声明动态口径，归一摘要和解码图像一致。
  本次整理只改变入口导航，不改变控制算法、参数、随机种子、冻结权重、求解器、阈值、
  结果结构或科学状态。
- `run_fixed_mpc_characterization_sweep.m` 已成为固定模型控制探索性特征扫描的直观
  主入口；`run_fixed_mpc_characterization.m` 保留为相同可选单输入、单输出的薄兼容
  入口，继续保持场景清单、随机种子、预声明跳过、可选恢复目录、执行账本、返回结构、
  控制台、路径、图形及结果目录行为。新主体反向还原三处名称后与整理前源码 SHA-256
  `837BCD747C2DD78CB7EC3A72C4DC9CC8E1E2A6CA0B1CEE583D2E08DA96F38E3E`
  完全一致；干净 MATLAB 会话中新旧入口解析、可选单输入/单输出签名和代码检查通过，
  完整动态依赖面仍为 30 个项目文件。本次没有运行完整矩阵；只读回放确认 219 个执行键、
  175 个成功、8 个保守端点失败和 36 个预声明跳过保持不变。该次命名整理发现：183 份
  旧指标与当时重算的 288 个公共字段精确相等，但同名 V2 已出现 288/299 两种形状，
  且恢复模式会更新原目录；这些是保护实施前的事实。历史证据仍对应
  `PROPOSED_INITIAL`，结果状态保持 `EXPLORATORY_NOT_OFFICIAL`、
  `DIAGNOSTIC_ONLY`、`conclusion_allowed=false`。

  2026-08-04 已实施配置感知与封存保护：历史 288 字段 V2 和过渡 299 字段 V2 只读，
  新写入仅允许 299 字段 `PFCS_METRICS_V3`；新目录冻结当前控制配置、四项指纹、设计和
  指标版本，只有身份完全一致的运行中目录可恢复，成功后封存。历史未标记目录和已封存
  目录不可写，旧指标不自动迁移；性能绘图写入独立封存目录。本次没有运行完整扫描、
  整定、镜像研究、冻结后回放或正式实验；截至该工作包完成时，当前冻结权重下的完整
  扫描尚未验证，后续状态见当前进度表。

  2026-08-11 已实施终点完成分类：`src/pfcs_classify_endpoint_completion.m` 是终点完成
  分类库函数；`verify_fixed_mpc_endpoint_completion_policy.m` 是不运行仿真的只读验证
  入口；`tests/pfcsEndpointCompletionPolicyTest.m` 是对应的类测试。特征扫描主入口现在
  显式写入 327 字段 `PFCS_METRICS_V4`，把性能评分窗与最多一个实际控制拍的 Truth 完成
  确认窗分开；299 字段 `PFCS_METRICS_V3` 继续作为旧策略兼容结构。验证产物只写入
  `results/fixed_mpc_endpoint_completion_policy_validation/run_*` 并独立封存，不写回来源
  扫描目录。全量回归为 181 条当拍完成、2 条下一拍完成、0 条未完成；旧 183 份指标和
  性能字段逐字段保持不变。该实现不改变正式实验状态或结论资格。

以上命名整理不授权其他改名。生命周期保护只增加配置来源、指标版本、写锁、内容清单
和封存标记，并把只读绘图输出移到独立结果目录；不改变算法、参数、求解器、场景、
历史证据或科学状态。

`init_pfcs18_params.m` 后续可迁移为 `src/plant_known_params.m`，与 `src/` 的模块
前缀规则一致；首次迁移必须保留原顶层名称和调用签名的薄兼容入口。迁移与兼容入口
退役必须分属不同的批准工作，不得在普通整理中直接删除旧入口。

## 5. 获批的新程序立即适用本命名规范

程序是否创建、运行仍须先获用户批准；一旦获批，G09-B 的新程序直接按本
规范命名，不再另设命名批准。预定清单：

**标准对照组（G08 重定位，2026-08-22 整理包）**

| 文件 | 类别 | 当前状态 | 作用 |
|---|---|---|---|
| `src/fixed_baseline_nominal_model.m` | 库 | 已更新 | 从调用者提供的场景 t=0 Plant 构造 Fixed-MPC 可表达的降阶物理模型；无输入兼容入口仍返回基础名义模型 |
| `src/fixed_mpc_initial_parameter_snapshot.m` | 库 | 已创建 | 一次性复制 Plant t=0 参数，生成独立数值快照与 SHA-256；显式声明运行时禁止读取 Plant/Truth 和更新参数 |
| `src/fixed_mpc_scenario_runner.m` | run | 已更新 | 先完成载荷和 Plant 覆盖，再为 Fixed-MPC 构造快照；MHE-ANMPC 继续使用独立 θ0；Fixed 运行档案升级并记录快照哈希 |
| `src/controller_sfun.m` | sfun | 已更新 | 通过第五个不可调对话参数接收快照；运行时仍只有一个 Sensor 输入，不含 Plant 参数或 Truth 入口 |
| `tests/fixedMpcInitialParameterSnapshotTest.m` | test | 已创建 | 类测试；验证质量/几何/侧偏刚度映射、场景缩放、快照冻结、策略标志、依赖闭包和不可调接口 |
| `verify_fixed_mpc_controller.m`、`run_sensor_provenance_single_scenario.m` | verify/run | 接口整理 | nom 构造同步切换 |
| `src/controller_theta_nominal.m` | 库 | 定位收窄 | θ0 接口仅为 MHE（M0 冻结参数与可辨识性分析）保留，不再进入对照组 |
| `run_fixed_mpc_path_speed_matrix.m` | run | 已创建 | 按 Plant t=0 一次复制后冻结的口径串行运行四路径×三速度探索矩阵；逐场景保存原始记录、Controller 时序、Fixed 初始快照、终止和摘要并封存；不调用 MHE/ANMPC；可从中断 OPEN 结果只读恢复已完成场景且保存来源追踪 |
| `tests/fixedMpcPathSpeedMatrixTest.m` | test | 已创建 | 类测试；验证十二场景唯一覆盖、批准配置、独立 Fixed 来源、初始参数相等/冻结以及封存结果完整性 |
| `plot_fixed_mpc_path_speed_matrix.m` | plot | 已创建 | 只读已封存 Fixed 十二场景结果，重建 Analysis 对齐序列，生成十二张场景综合图、四张同路径速度对比图和四张总览/诊断图；不运行仿真，不产生 MHE 输出，图包独立封存 |
| `tests/fixedMpcPathSpeedMatrixPlotTest.m` | test | 已创建 | 类测试；验证封存源、十二场景、二十张唯一预声明图、Fixed 独立来源、探索性标签和无仿真约束 |

**MHE-ANMPC 独立控制栈（2026-08-24 功能包）**

| 文件 | 类别 | 当前状态 | 作用 |
|---|---|---|---|
| `src/anmpc_config.m`、`src/anmpc_nominal_model.m` | 库 | 已创建 | ANMPC 自有配置与 θ0 名义模型；不跟随 Fixed-MPC 的 Plant t=0 快照新规则，运行时不调用 Fixed 配置或模型 |
| `src/anmpc_preprocess.m`、`src/anmpc_nl_dynamics.m`、`src/anmpc_linearize.m`、`src/anmpc_discretize.m` | 库 | 已创建 | ANMPC 自有测量预处理和预测模型链 |
| `src/anmpc_qp.m`、`src/anmpc_warm_start.m`、`src/anmpc_terminal_weight.m`、`src/anmpc_qp_snapshot_log.m` | 库 | 已创建 | ANMPC 自有优化、热启动、终端权重和诊断记录 |
| `src/anmpc_core_step.m`、`src/anmpc_sfun.m` | 库/S-Function | 已创建 | 独立 ANMPC 控制核心与两输入运行时封装 |
| `src/anmpc_parameter_input.m` | 库 | 已创建 | 有限且约束内的当前 MHE 参数直用；否则保持最近有效参数，首次前使用 θ0 |
| `src/mhe_mpc_scenario_runner.m` | run | 已更新 | 默认 M4；通过内部双输入接线把 MHE 状态和参数送入独立 ANMPC |
| `run_mhe_anmpc_path_speed_matrix.m` | run | 已创建 | 串行运行四路径×三速度的探索矩阵；逐场景保留原始记录、控制器/MHE 时序、终止和摘要，完成后封存；失败不删除 |
| `tests/mheAnmpcPathSpeedMatrixTest.m` | test | 已创建 | 类测试；验证十二场景唯一覆盖、非正式标签、批准配置和“路径长度/速度+30 s”持续时间规则 |
| `plot_mhe_anmpc_path_speed_matrix.m` | plot | 已创建 | 只读已封存十二场景结果，重建 Analysis 指标和对齐序列，生成十二张场景综合图、四张同路径速度对比图、三张矩阵总览图及一张失败诊断图；不运行仿真，图包独立封存 |
| `tests/mheAnmpcPathSpeedMatrixPlotTest.m` | test | 已创建 | 类测试；验证封存源、十二场景、二十张唯一预声明图、探索性标签和无仿真约束 |

`anmpc_*` 运行时依赖不得包含 `controller_*` 或 `fixed_mpc_*` 控制实现。相同
权重、约束、时域、求解器和回退数值规则用于公平性，不代表允许共享实现文件。

**Plant-Unknown（G05，原拟命名清单，2026-08-21 已归档）**

| 文件 | 类别 | 当前状态 | 作用 |
|---|---|---|---|
| `src/plant_unknown_params.m` | 库 | 已存在；已实现但未验证 | PU 独立参数命名空间和当前 14DOF 架构声明 |
| `src/plant_unknown_rear_steer_map.m` | 库 | 已存在；已实现但未验证 | 后轮转向命令→左右后轮角映射 |
| `src/plant_unknown_bus_definition.m` | 库 | 尚未创建 | PU 的 Sensor/Truth 字段契约 |
| `build_plant_unknown_vdb_model.m` | build | 尚未创建 | 生成 VDB 14DOF 后轮转向模型 |
| `verify_plant_unknown_implementation.m` | verify | 已存在；当前仅为基础审计 | 审计参数命名空间、DOF 声明、Ackermann 映射和轮胎默认值分类；模型建成后再扩展完整结构/接口审计 |
| `run_plant_unknown_openloop_acceptance.m` | run | 尚未创建 | 独立开环验收工况（E0） |
| `analyze_plant_known_vs_unknown_openloop.m` | analyze | 尚未创建 | 两 Plant 开环对照（**不涉及控制器**）|

**Estimator（G09-B）**

| 文件 | 类别 | 作用 |
|---|---|---|
| `src/mhe_state_estimator.m` | 库 | M0 状态 MHE（参数冻结）|
| `run_mhe_window_feasibility_study.m` | run | 可行性尖刺（离线，见 G09-B 草案）|
| `verify_mhe_state_estimator.m` | verify | Truth 隔离/因果性/失效回退审计 |
| `run_mhe_closed_loop_experiment.m` | run | MHE 状态 + 冻结 θ0 的闭环实验 |
| `analyze_fixed_vs_mhe_state_chain.m` | analyze | A vs B 配对分析 |

## 6. 反例（不要这样命名）

- `run_g10.m` — 代号，看不出做什么。
- `test1.m`、`tmp_run.m`、`final_v2.m` — 无信息，且暗示存在未归档的版本。
- `run_mhe.m` — 看不出是跑仿真、审计还是出图。
- `plot_results.m` — 哪个结果？
- 在文件名里写日期或运行编号 —— 那是 `results/run_<时间戳>/` 的职责。
