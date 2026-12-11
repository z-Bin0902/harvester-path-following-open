# 项目总体计划

> 文档标识：`AUTHORITATIVE_NEW_REBUILD`  
> 版本：1.5  
> 更新日期：2026-12-02  
> 总状态：`IN_PROGRESS`

2026-12-02 所处阶段为**核心系统补齐**。Fixed-MPC、MHE-MPC 和十三点预瞄、四档车速共用权重的独立 RL 已定版并完成 708 个工况的同场复验。当前开发重点是 MHE-MPC 与 RL 的转向命令融合。正式门状态列在 §4，融合试验范围与待验证项列在 §9。[三控制器复验](../results/final_three_matrix_20261201/结果报告.md) · [项目状态](CURRENT_STATUS.md)

## 1. 总目标

建立可复现的 Simulink 研究平台，在同一个作用域受限验证的 Plant-Known 上，比较 Fixed-MPC 与 MHE-ANMPC 在模型失配和外界扰动下的路径跟踪性能。

最终结论必须同时回答：

1. Fixed-MPC 在受控模型失配和外扰下如何退化；
2. MHE 状态重构能改善哪些问题；
3. 在线参数自适应能进一步改善哪些问题；
4. MHE 状态重构与参数自适应的收益能否在同一 Plant 的预注册失配与外扰场景中稳定保持。

## 2. 正式 MPC 对照架构

```text
Reference -> Error/Preview -----------------------------------┐
Sensor -> Synchronizer -> Fixed-MPC(θ0) ----------------------┤
Sensor -> Synchronizer/history -> MHE -> ANMPC(θhat) ---------┤
                                                              ├-> select one δcmd
Scenario/Environment -> vx_ref, disturbances -----------------┘
                                  │
                                  v
                       {Plant-Known：唯一正式控制对象}
                                  │
                                  ├-> Sensor bus -> controllers
                                  └-> Truth bus -> analysis only
```

每次实验使用 Plant-Known 和一个控制链。横向控制器提供 \(\delta_{\mathrm{cmd}}\)，Scenario 提供 \(v_{x,\mathrm{ref}}\)；两种控制链必须在同一 Plant-Known、同一场景、同一随机实现下成对运行。

## 3. 交付物

### Plant

- 18 状态 Plant-Known 正式模型；
- Plant-Known 的参数、初始化和验证程序；
- 同一套低层纵向驱动与速度环；
- 统一但仅限外部语义的 Command/Sensor/Environment/Truth 接口。

### Controller

- 最终动态 Fixed-MPC；
- MHE；
- 与 Fixed-MPC 运行时独立的 ANMPC 控制栈；
- 工程对照使用定版独立 RL 与 MHE-MPC/RL 融合分支。[独立 RL 配置](RL_FINAL_ADOPTED_RESULT.md) · [融合实现](FUSION_IMPLEMENTATION.md)
- 求解状态、实时耗时和失败回退记录。

### Reference

- 因果最近点/Frenet 误差；
- 预测时域曲率和速度预瞄；
- 可版本化路径任务库。

### Analysis

- 场景生成与成对运行器；
- 完整元数据和日志；
- 指标、统计和图表；
- 可复现实验入口和最终归档。

## 4. 阶段计划

下表记录正式理论门与阶段退出条件。12 月工程对照中的配置、工况和冻结范围可查[定版控制器清单](../results/final_three_matrix_20261201/frozen_mpc_configurations.csv)与[理论门总览](THEORY_GATES.md)。

| 阶段 | 内容 | 理论门 | 当前状态 | 主要退出条件 |
|---|---|---|---|---|
| P0 | 契约、术语、接口和理论门 | G00-G01 | `LOCKED_REQUIREMENT`（G00/G01 已锁定） | 契约落盘；符号/接口确认 |
| P1 | Plant-Known 18 状态理论、实现和验证 | G02-G04 | `VERIFIED`（作用域受限，2026-07-24；2026-07-25 执行器勘误） | 18 状态实现并通过物理验证 |
| P2 | Plant-Unknown VDB 14DOF 独立实现 | G05 | `RETIRED_BY_USER_DECISION`（2026-08-21；已有代码与证据只读保留） | 无；不再推进 |
| P3 | Reference、误差和预瞄 | G06 | `VERIFIED`（2026-07-24，RV1–RV5 5/5） | 路径/误差/预瞄确认并验证 |
| P4 | 动态 Fixed-MPC | G08 | `VERIFIED`（5 Hz，Np=Nc=13，104 行 QP，2026-08-23 权重 W02） | G08 模块核验已通过，正式冻结哈希归 G12A |
| P5 | MHE 可观测性与实现 | G07、G09 | G09-A 条件性分析已验证，G09-B 的 5 Hz M0 模块验收已通过。11 月冻结了 MPG 工程配置 | 联合 MHE 的估计精度、可辨识性及联合实时性仍需相应验收 |
| P6 | ANMPC 在线更新与保护 | G10 | `IMPLEMENTED_UNVERIFIED`，已与 Fixed 运行时分离，工程对照采用冻结 MHE-MPC | 完成 G10 的多场景正式验收 |
| P7 | 场景、日志、指标和统计 | G11 | `IN_PROGRESS`（已有历史 smoke/探索性日志和部分指标；正式实验理论仍为 `DRAFT_THEORY`，完整数据管线未验证） | 正式数据管线验证通过 |
| P8 | Plant-Known 正式失配/外扰实验 | G11、G12A | `NOT_STARTED` | 预注册 PK 矩阵全部完成 |
| P9 | Plant-Unknown 一次性留出盲测 | — | `RETIRED_BY_USER_DECISION` | 无；不再进入研究计划 |
| P10 | 结果审计、论文图表与可复现归档 | G12B | `NOT_STARTED` | 干净环境可复现全部正式结果 |

## 5. 详细工作分解与历史阶段记录

> 以下分解保留原计划和当时的阶段记录。其中的 M0 影子链、复用控制核心、旧采样周期和实时预算描述适用于相应历史阶段。采用的控制器与正式门状态分别见 §9、§4。

### P0：治理与接口

工作：

- 冻结契约和状态词汇；
- 完成坐标、单位和符号审计；
- 定义 Command、Sensor、Environment、Truth、Reference 接口；
- 建立配置版本和变更记录。

当前已完成：

- 五份权威文档框架；
- 18 状态 Plant-Known 与 VDB 14DOF Plant-Unknown 路线锁定。

下一退出项：

- 通过 G01；
- 冻结外部接口字段的物理语义。

### P1：Plant-Known

顺序：

1. 通过 G02 的 18 状态连续方程；
2. 通过 G03 的轮胎、载荷、执行器和数值方法；
3. 审计已完成的 18 状态 `IMPLEMENTED_UNVERIFIED` 代码；
4. 完成独立单元测试和开环验证；
5. 通过 G04 的参数/有效域/物理验证；
6. 冻结 Plant-Known 版本。

\(\xi_v\) 属于 Plant-Known 低层纵向驱动封装；横向比较控制器不拥有该状态。Plant-Unknown 使用相同 \(v_{x,\mathrm{ref}}\) 输入语义，但必须独立实现其低层纵向控制。

必须保留的隔离：

- 当前 `UNVALIDATED` 参数不自动进入正式配置；
- 当前 smoke 指标不进入正式结果；
- 任何新增物理必须先通过对应 Gate。

### P2：已归档的 Plant-Unknown

用户于 2026-08-21 决定停止该路线。既有模型、源代码与封存/开放证据保持只读，不删除、不再验证、不接入控制器，也不形成论文或正式实验结论。本节其余内容仅保留历史背景。

归档前的设计架构为 `Vehicle Body 6DOF` + 4×`Combined Slip Wheel 2DOF`，不设置
悬架块；四个垂向自由度来自四个轮块，后桥中央枢轴不增加自由度，初始最大步长为
0.005 s。下面是当时的实施顺序，归档时已有的模型与短时烟测见[历史 Unknown Plant 记录](UNKNOWN_PLANT_CONTRACT.md)。

1. 按该架构构建并固化 VDB Passenger Vehicle 14DOF 模型；
2. 将已有独立后轮 Ackermann 映射接入模型，并独立实现前轮驱动；
3. 独立完成参数映射、传感器和 Truth 输出；
4. 完成开环/稳态/动态验收；
5. 冻结为 holdout Plant；
6. 开环 Plant 验收数据不得用于针对 PU 的控制器定向调参；
7. Plant-Unknown 已于 2026-08-21 归档；本节后续历史限制不再构成执行任务。

Multibody 只用于后轮机构、几何或可视化辅助，不形成第三个正式 Plant。

### P3：Reference

顺序：

1. 决定正式控制点；
2. 推导最近点/Frenet 误差；
3. 定义曲率和速度预瞄；
4. 建立直线、圆弧、S 弯和实测路径接口；
5. 验证路径连续性、符号和最近点稳定性。

当前正弦路径只保留为 smoke fixture。

### P4：Fixed-MPC 的 10 Hz 历史方案

顺序：

1. 推导最终动态后轮转向预测模型；
2. 与 Reference 控制点和误差方程统一；
3. 冻结 \(\theta_0\)、离散化、代价、约束、时域和求解器；
4. 建立执行器状态/延迟和失败回退；
5. 在 Plant-Known 标称及轻微失配下验证；
6. 冻结共享 MPC 核心的 Fixed 配置。

G08 的结构与 solver profile 已通过 CV1–CV5：完整 200 行
`quadprog/active-set`、共享可行 warm start、严格解接受/触顶/fallback
均已验证。**该一次性整定已于 2026-07-30 执行完毕**：在 Plant-Known 名义
场景（3 路径 × 3 速度 × `SENS-IDEAL-SYNC` × empty × rho=1 × 首个主种子）
上比较 6 个事前声明的候选，按事前声明的可行性门 + 字典序目标选中 W03
（`qEpsi` 15→30、`qR` 2→4），随后冻结为 `FROZEN_AFTER_TUNING_SET`。
不按测试场景分别调参的规则继续有效；冻结后的九个 `SENS-DELAYED` 重放只
作报告，不得反向用于再次改权重。

### P5：MHE 的 8 月中旬实施记录

当前已完成 Sensor 语义冻结、条件性参数可辨识性分析，以及单一共享 MHE 模块的
`IMPLEMENTED_UNVERIFIED` 实现。`mhe_offline_replay` 与 `mhe_sfun` 并非两套估计器：
二者都经 `mhe_runtime_step` 调用同一个 `mhe_core_solve`。模块已包含实际到达测量、
严格因果窗口、确定性初始化、到达代价、约束、热启动、求解状态、参数门控、失败回退
与耗时诊断；在线链仅为与 Fixed-MPC 并行的 Analysis-only 影子，不具控制权。

默认 M0 不含参数决策并发布冻结 θ0。M1/M2/M4 只有在数据可辨识性、质量/质心
准静态证据、边界和连续窗口门均通过后才允许发布，否则由同一核心回退 M0。现有九条
封存回放没有逐通道原始 `sampleId/tSample/tAvail` 身份与到达序列，不具备当前 MHE
原始因果输入资格；这些目录保持只读，不得补标或推测时间。

2026-08-13 开放模块验收为 `RESCOPE_MODEL_AND_REALTIME`：因果/隔离、同核一致性和
全项目 122/122 测试通过，但 Plant-Known 1.3 s 多速率探索场景的 4 个完整窗口均为
`OPTIMALITY_REJECTED`、有效解 0/4，且求解耗时 493.1888–1470.0586 ms，4/4 超过
20 ms。该结果不推进 G09，也不证明状态重构或参数自适应收益。

后续顺序：

1. ✅ 保持 M0 默认、Truth 仅进入 Analysis、0.001 最优性门与 20 ms 判据不变（2026-08-16 验收维持）；
2. ✅ 修订因果转向执行器输入模型：改为 6 状态车体 + 校准实测转角因果输入，未建模 `z_h` 机械游隙不再进入估计器（2026-08-16 验收 4/4 有效解）；
3. ✅ 求解器适配完成：前向敏感度解析 Jacobian 取代跨非光滑投影的有限差分，容差 1e-10、`MaxIterations=40`、dt=0.02、初始化热身；
4. ⏳ 实时预算 `RESCOPE_REALTIME_BUDGET`（稳定求解 22–32 ms 超 20 ms）：端到端 100 ms 拆分须与 G08 的 70 ms 门在 G09-B 内一并重开，之后用新捕获的合规原始因果批次重新验收有效解、状态重构、门控和失败回退；
5. 只有 G09-B 通过后，才允许 P6 把有效 MHE 输出接入 ANMPC。

### P6：ANMPC 的早期设想（后由 8 月 24 日独立控制栈决定取代）

当时拟定的顺序：

1. 复用 P4 的 MPC 核心；
2. 只替换允许的状态和参数来源；
3. 增加可信域、变化率、激励门控和回退；
4. 验证 MHE 失败时恢复冻结参数；
5. 记录 MHE 与 ANMPC 各自计算时间。

### P7：Analysis

顺序：

1. 建立场景 schema 和配对运行器；
2. 保存版本、参数、随机种子和配置哈希；
3. 实现跟踪、控制、安全、估计和实时性指标；
4. 实现失败分类和最坏场景报告；
5. 建立配对统计、置信区间和效应量；
6. 隔离 smoke 与 official results。

### P8-P10：正式实验与归档

- G12A 先冻结全部正式版本、配置和场景；
- P8 按冻结矩阵运行 Plant-Known 受控失配/外扰；
- 不运行 Plant-Unknown holdout；所有正式成对运行只在 Plant-Known 上进行；
- P10 完成结果审计，通过 G12B 后生成最终归档。

## 6. 阶段依赖

```text
G00 -> G01
G01 -> G02 -> G03 -> G04 -> Plant-Known FROZEN
G01 -> G06 -> Reference VERIFIED
G06 + G07 -> G08 -> Fixed-MPC VERIFIED
G07 + G08 -> G09 -> MHE VERIFIED
G08 + G09 -> G10 -> MHE-ANMPC VERIFIED
G04 + G06 + G10 -> G11
G11 -> G12A -> P8 official runs -> G12B -> final archive
```

Plant-Unknown 已归档，不再是任何计划依赖；后续控制器开发、验证与正式实验均使用 Plant-Known。

## 7. 风险与控制

| 风险 | 影响 | 控制措施 |
|---|---|---|
| 缺少真实车辆/轮胎/执行器参数 | 无法宣称高保真 | 参数分级、来源记录、`UNVALIDATED` 隔离、后续标定 |
| Plant-Known 数值闭合不稳定 | 仿真缓慢或失效 | 明确残差、锁存失效、单元测试、求解器审计 |
| Fixed 获得不可测 Truth 状态 | 对比失真 | Sensor/Truth 物理隔离和自动泄漏测试 |
| MHE 参数不可辨识、执行器输入失配或计算超期 | 估计与闭环表现受影响 | 记录估计质量、可辨识性、实例回退和耗时，按项目契约使用有效参数并检查联合实时性 |
| 两控制器比较口径不一致 | 失去公平性 | 两套独立 MPC 栈分别冻结配置，按预先约定的场景、输入、约束与调参预算核对 |
| 场景数量失控或事后挑选 | 统计结论不可信 | 预注册矩阵、配对 ID、固定种子和失败全记录 |
| 当前 smoke 被误用 | 错误论文结论 | 单独目录和标签，正式汇总程序明确排除 |

## 8. 总体完成定义

项目只有同时满足以下条件才算完成：

- Plant-Known 在其作用域内达到 `VERIFIED`；
- Fixed-MPC、MHE 和 ANMPC 均达到 `VERIFIED`；
- 所有仍适用的正式确认门通过，G05 已随 Plant-Unknown 归档；
- 两种控制器在同一 Plant-Known 的冻结场景上成对运行；
- 模型失配和外扰实验按预注册矩阵完成；
- 失败、超时和最坏场景全部报告；
- 所有正式结果可从干净 MATLAB 会话复现；
- 结论明确限定为 Plant-Known 的已声明适用范围。

<a id="work-in-progress"></a>

## 9. 当前工作与待验证项

| 工作 | 已有证据 | 待解决的问题 |
|---|---|---|
| 三个独立控制器 | 12 月 1 日冻结版本复验涵盖 708 个工况。Fixed-MPC、MHE-MPC、独立 RL 分别有 684、705、701 次到达终点。[完整结果](../results/final_three_matrix_20261201/结果报告.md) | 按工况和阶段解释误差、回退和提前终止，并保留各指标分母 |
| MHE-MPC 与 RL 全程融合 | 12 月 2 日，最近三拍误差加权在 4 条新双 Ω 路径、每条两种车速条件下从起点连续驶至终点，8/8 完成。[逐条完成记录](../results/fusion_handoff_20261202/baseline_runs.csv) | 比较三种权重分配方法的适用阶段。首轮两条高速转向响应失配工况都发生参考投影失效。[首轮开发结果](../results/fusion13_pilot_20261202/结果报告.md) |
| 提前交接候选 | 16 个入弯前状态各自试验四种交接时刻。目标 2.0 m/s、参数匹配时，提前 2 秒分给 RL 80% 后，完整掉头误差在 8 个工况均低于到入口才交接。[同状态试验与逐出口结果](../results/fusion_handoff_20261202/结果报告.md) | 在新路径上从起点连续完成两次掉头，检验出弯时交回 MHE-MPC 对回到 ±5 cm 的作用 |
| 正式终验 | 正式矩阵处于草案阶段，G12A/G12B 尚未开启。[实验矩阵](EXPERIMENT_MATRIX.md) · [理论确认门](THEORY_GATES.md) | 在相应门确定工况、阈值和统计判据后按预注册计划执行 |
