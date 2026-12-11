# 正式实验矩阵

> 文档标识：`AUTHORITATIVE_NEW_REBUILD`  
> 版本：1.1  
> 更新日期：2026-08-21  
> 当前状态：`DRAFT_THEORY`  
> 数值状态：全部 `TBD_BY_GATE`

**2026-12-02 的矩阵范围**　本文是 G11 待定稿的正式实验设计。12 月 1 日的 708 个工况属于三种定版独立控制器的工程复验。12 月 2 日高速双 Ω 对照中，三拍误差加权融合在 8 个工况上跑完全程。提前交接方案从各自共同的入弯前状态复验，每个工况有两个独立的掉头观察窗。这些结果按对应工程批次引用。G12A 正式冻结和 G12B 归档资格见理论门总览。[三控制器场景清单](../results/final_three_matrix_20261201/scenario_index.csv) · [融合试验登记](../results/fusion_handoff_20261202/protocol.json) · [理论确认门](THEORY_GATES.md)

另有按当期 Actor 冻结的 10 月四算法测试。复现时使用当时的协议、实现与权重。[2026-10-23 冻结协议](UNIFIED_FOUR_ALGORITHM_TEST_PROTOCOL.md) · [当期四算法结果](../results/unified_four_algorithm_20261023/REPORT.md)

## 1. 研究问题

主实验比较：

- `C0: Fixed-MPC（标准对照组，名义模型直书）+ 同步测量 + 冻结名义参数`；
- `C1: MHE-ANMPC + MHE重构 + 在线参数 θhat`。

目标是在同一 Plant-Known、同一场景和同一随机实现下，比较两套完整闭环系统在模型失配和外界扰动下的：

- 路径跟踪；
- 控制平顺性和约束；
- 安全状态；
- 求解可靠性和实时性；
- MHE 状态/参数估计表现。

正式假设、效果阈值和统计判据须在 G11 确认后预注册。

## 2. 控制链

### C0：Fixed-MPC

```text
Sensor -> Synchronizer -> measured state preprocessing -> Fixed-MPC(θ0)
```

约束：

- 不经过 MHE 或观测器；
- 不读取 Truth；
- 不使用真实失配参数；
- 参数在正式实验前冻结。

### C1：MHE-ANMPC

```text
Sensor -> Synchronizer/history -> MHE -> ANMPC(θhat)
```

约束：

- 只使用规定的因果测量及其历史；
- 不读取 Truth、真实参数或真实扰动；
- 估计对象必须先通过可观测性/可辨识性论证；
- MHE 或自适应失效时执行预先确认的回退。

### 可选消融

以下组别只作为 `PROPOSED`，尚未获准进入正式矩阵：

- `A0`: ANMPC + 同步测量 + 在线参数更新，但无 MHE 状态重构；
- `A1`: 固定参数 MPC + MHE 状态重构；
- `A2`: MHE-ANMPC 冻结参数更新；
- `A3`: Truth 状态上界，仅作诊断，绝不与主方法同列。

是否实施由 G11 确认。

## 3. Plant 维度

### 唯一正式 Plant：Plant-Known

- 18 状态手写透明 Plant；
- 用于控制器开发、受控参数失配、外扰和估计误差评分；
- 允许在同一代码内配置不同真值参数，但这些只是预注册的 Plant-Known 场景，不计作第二个 Plant；
- Plant-Unknown 已于 2026-08-21 按用户决定归档，既有代码和证据只读保留，不进入本矩阵。

### 配对原则

两种控制器必须在同一 Plant-Known、同一场景和同一随机实现下运行。横向控制器只输出 \(\delta_{\mathrm{cmd}}\)，Scenario 向同一 Plant 栈提供 \(v_{x,\mathrm{ref}}\)。

## 4. 分阶段矩阵

| 阶段 | Plant | Controller | 模型失配 | 外扰 | 目的 | 正式比较 |
|---|---|---|---|---|---|---|
| E0 | PK | 开环/规定输入 | 不适用 | 可用验收输入 | Plant-Known 基础与信号链验收；不构成控制器性能结果 | 否 |
| E1 | PK | C0、C1 | 基准配置 | 无 | 闭环基准、符号和公平性核对 | 是 |
| E2 | PK | C0、C1 | 单因素 | 无 | 模型失配灵敏度 | 是 |
| E3 | PK | C0、C1 | 基准配置 | 单一扰动 | 外扰抑制能力 | 是 |
| E4 | PK | C0、C1 | 预注册组合 | 预注册组合 | 核心模型失配+外扰 | 核心 |
| E5 | 不适用 | — | — | — | Plant-Unknown 路线已归档 | 否 |
| E6 | PK | 待确认消融 | 与E4一致 | 与E4一致 | 分解 MHE 与 adaptation 贡献 | 单独报告 |

E4 不进行未经物理筛选的全笛卡尔积。代表性组合必须在看正式结果前冻结，避免事后选择。

## 5. 模型失配维度

候选维度如下，具体方向、等级和时序全部由 G11 确认：

| 失配 ID 类别 | 物理量 | 必须记录 |
|---|---|---|
| `MIS-MASS-*` | 质量/载荷 | 名义值、真值、调度、触发 |
| `MIS-CG-*` | 质心、轴荷分配 | 位置、方向、时间变化 |
| `MIS-IZ-*` | 横摆惯量 | 名义值、真值、变化率 |
| `MIS-CA-F-*` | 前轮 \(C_\alpha<0\) | 有符号值和幅值比 |
| `MIS-CA-R-*` | 后轮 \(C_\alpha<0\) | 有符号值和幅值比 |
| `MIS-CK-*` | 纵向轮胎刚度 | 名义值、真值、有效域 |
| `MIS-MU-*` | 附着能力 | 纵/横向值、路段或时序 |
| `MIS-RELAX-*` | 松弛长度 | 每轮/每轴真值 |
| `MIS-ACT-*` | 转向带宽、时延、死区、迟滞 | 结构和参数 |
| `MIS-LOAD-*` | 载荷转移/高阶车身自由度 | 控制器是否忽略 |
| `MIS-COMB-*` | 物理相关组合 | 组合依据、全部真值 |

侧偏刚度失配统一使用：

\[
\rho_{C_\alpha}
=\frac{|C_{\alpha,\mathrm{Plant}}|}
{|C_{\alpha,\mathrm{Controller}}|},
\qquad C_{\alpha,\mathrm{Plant}}<0,\quad
C_{\alpha,\mathrm{Controller}}<0.
\]

每个失配场景必须保存：

- 控制器名义值；
- Plant 真值；
- 失配比率；
- 生效时刻或路径位置；
- 是否时变；
- MHE 是否允许估计；
- 参数来源和版本。

## 6. 外界扰动维度

候选类别：

| 扰动 ID 类别 | 物理定义要求 |
|---|---|
| `DIST-FX-*` | 纵向力、坐标系、作用点和高度 |
| `DIST-FY-*` | 横向力、坐标系、作用点和高度 |
| `DIST-MZ-*` | 附加横摆力矩和方向 |
| `DIST-STEER-*` | 转向执行器端扰动 |
| `DIST-MU-*` | 附着突变或左右不对称 |
| `DIST-SLOPE-*` | 坡度/侧坡及重力分量 |
| `DIST-COMB-*` | 具有物理依据的组合扰动 |

同一 Plant-Known 的全部配对运行共享扰动的物理语义与实现。每个扰动必须冻结：

- 波形；
- 幅值；
- 持续时间；
- 作用点和作用高度；
- 车体系或惯性系；
- 时间触发或路径里程触发；
- 随机性和随机种子；
- 平滑/带宽限制。

## 7. Sensor 维度

候选配置：

- `SENS-IDEAL-SYNC`：仅用于基准和通道核对；
- `SENS-NOISY-SYNC`：同步后含确认的噪声/量化；
- `SENS-DELAYED`：含确认的通道时延与同步；
- `SENS-MULTIRATE`：正式多速率/异步传感器。

正式传感器集合由 G07 冻结。成对实验中：

- C0 与 C1 必须使用同一物理测量实现；
- 噪声、丢包、时延和随机种子必须一致；
- C0 只取同步当前值；
- C1 可以使用同一数据的历史窗口；
- Truth 不得进入任一控制器。

## 8. 路径、速度与初值

正式维度由 G06/G11 冻结，至少预留：

- 直线；
- 恒曲率圆弧；
- 曲率连续 S 弯；
- 具有物理来源的作业路径；
- 多个曲率等级；
- 多个目标速度；
- 多个初始横向误差和航向误差；
- 多个载荷/附着状态。

当前正弦 smoke 路径不自动进入正式矩阵。

### 8.1 来自 Fixed-MPC 刻画/诊断的输入（2026-07-30，`DIAGNOSTIC_ONLY`）

以下是 G11 定稿时**必须处理的已知事实**，全部来自
`EXPLORATORY_NOT_OFFICIAL` 证据，**不是**已确认的矩阵数值：

1. **转弯方向不是独立物理因子。** 镜像初值研究（`results/fixed_mpc_mirror_
   initial_condition_exploratory/run_20260730_185022_814`）在 turn_right_R52
   @2.0 m/s、SENS-DELAYED、empty、rho=1 下把 `ey0` 由 +0.4 m 改为 −0.4 m，
   其余（含三个主种子）逐项不变，Truth e_y RMSE 由 0.6465–0.6480 m 降到
   0.2957–0.3827 m，与 turn_left@+0.4 的 0.2835–0.3257 m 同量级。按事前落盘
   的闭区间判据（三个种子均须落入左转区间）判定为 **`MIRROR_NOT_CONFIRMED`**
   （0.3827 越界），但"存在 0.64 量级未识别不对称机制"这一分支被**明确排除**。
   结论：方向因子不作为独立维度，残差按种子离散度处理。
2. **2.0 m/s 需要显著更多种子。** 同配置换种子 RMSE 可差 1.8–2.6 倍；按
   2.0 m/s 失配轴反算约需**每配置 12 个种子**，0.8 m/s 处 1 个即够。种子数
   应按速度分层设定，不能全矩阵用同一个数。
3. **中间速度档不可分辨。** 0.8→1.25 m/s 的 RMSE 变化小于 1.25 m/s 处的最大
   种子标准差，该步长在现种子数下无分辨力。
4. **绑定约束是速率限而非预瞄长度。** 2.0 m/s 下 58–68% 的控制拍激活
   16°/s 速率限，角度限 32° 仅 6–9%；且速率饱和主要发生在**直线段**
   （直线段内占比 67–76%，弧段仅 35–55%），属阻尼不足而非操纵需求。
   R=5.2 m 弧段在各速度下都会触及 32° 命令限，是刻意的近极限工况。
5. **失配量值不可引用。** 2.0 m/s 处 |Δ|=0.0514 m 小于种子标准差 0.0888 m，
   11 个配对中仅 2 个 |t|>2；趋势方向可信，量值不可写入结论。

## 9. 场景标识与元数据

成对场景 ID 不包含控制器 ID：

```text
PAIR-[PLANT]-[PATH]-[SPEED]-[INIT]-[MIS]-[DIST]-[SENSOR]-S[SEED]
```

每次运行另加：

```text
controller_id
controller_revision
run_id
```

每个正式结果至少保存：

```text
paired_scenario_id
plant_id
plant_revision
plant_config_hash
controller_id
controller_revision
controller_config_hash
reference_id
target_speed_id
initial_condition_id
mismatch_id
disturbance_id
sensor_profile_id
random_seed
warmup_policy_id
scoring_window_id
solver_profile_id
solver_profile_hash
matlab_release
toolbox_versions
run_start_time
run_status
termination_reason
```

`solver_profile_id` 必须可解析并与 `controller_config_hash` 一起保存：

- 求解器与算法；
- 所有实际生效的容差、迭代上限及其算法语义；
- QP 决策变量、完整约束行结构和 slack 语义；
- cold/warm-start 规则、时域移位、投影顺序和当前 QP slack 重算；
- 解接受条件、deadline、iteration-limit 和 fallback 规则。

G12A 将上述规范序列化为 `solver_profile_hash`；Fixed-MPC 与 MHE-ANMPC
必须具有相同 ID/hash，且 `controller_config_hash` 必须覆盖该 profile。

## 10. 公平性规则

同一 paired scenario 中保持相同：

- Plant 版本和参数；
- 初始物理状态；
- 路径、速度和任务终点；
- 失配和扰动；
- Sensor 数据源、采样、噪声、时延和随机种子；
- 执行器物理限制；
- 仿真求解器和容差；
- 评分时间窗；
- 失败和终止判据。

每次运行必须重新初始化：

- Plant；
- Sensor/同步器；
- Controller；
- MHE；
- 优化器 warm start（首拍规则、移位、投影、slack 重算均一致）；
- 随机数状态。

正式调参规则：

- 使用相同 MPC 核心、权重、时域、约束和求解器；
- 使用相同 solver profile、cold/warm-start、解接受条件和 fallback；
- 不允许按单个测试场景分别重新整定；
- 调参数据与正式评分场景分离；
- 所有失败和超时进入统计，不得删除。

**该一次性整定已于 2026-07-30 执行完毕并冻结**（`TUNING_SET`
`FIXED_MPC_PK_NOMINAL_WEIGHT_TUNING_V1`，证据
`results/fixed_mpc_weight_tuning/run_20260730_213838_536`）。整定集为
Plant-Known 名义场景 3 路径 × 3 速度 × `SENS-IDEAL-SYNC` × empty ×
rho=1 × 首个主种子，与本矩阵的任何评分场景不重叠；选中候选 W03
（`qEpsi` 15→30、`qR` 2→4），`weight_status=FROZEN_AFTER_TUNING_SET`。
**调参集数据 `conclusion_allowed=false`，不得进入任何正式汇总**；冻结后
的九个 SENS-DELAYED 重放（`results/fixed_mpc_post_freeze_replay/`）标
`POST_FREEZE_VERIFICATION_NOT_SELECTION_INPUT`，只作报告，不得反向用于
再次改权重。

## 11. 指标

### 11.1 跟踪

- \(e_y\)：RMSE、峰值、95%分位、IAE、稳态统计；
- \(e_\psi\)：RMSE、峰值、95%分位；
- 扰动后峰值偏差；
- 恢复时间和恢复距离；
- 路径完成率。

### 11.2 控制与安全

- 转向角/转向速率峰值和 RMS；
- 控制总变差；
- 执行器饱和持续时间；
- 状态/输入约束违反次数、幅值和持续时间；
- 侧偏角、横摆率、横向加速度；
- 轮胎利用率和最小轮载；
- 数值发散、Plant 无效和提前终止。

### 11.3 求解性能

- MPC 求解成功率；
- MHE 求解成功率；
- 平均、95%分位和最大求解时间；
- 优化器迭代数的中位、95%分位和最大值；
- iteration-limit 触发次数及距上限余量；
- fallback 次数、类型和比例；
- 实时期限违反次数；
- Fixed-MPC 总耗时；
- MHE 和 ANMPC 分项及合计耗时。

### 11.4 MHE 辅助指标

- 状态估计误差；
- 参数估计偏差；
- 收敛时间；
- 触碰参数边界次数；
- 创新/残差一致性；
- 激励不足或参数冻结比例。

Fixed-MPC 的 MHE 指标标记为 `N/A`，不能伪造对称数据。

## 12. 统计原则

- 使用相同 Plant、场景和随机种子的配对差值；
- 报告均值、中位数、95%置信区间和预先确认的效应量；
- 单独报告失败率和最坏场景；
- 不只报告所有工况混合后的平均值；
- 随机种子数量、置信方法和多重比较处理由 G11 冻结；
- 种子数必须**按速度分层**：2.0 m/s 的离散度远大于 0.8 m/s（见 §8.1 第 2
  条），全矩阵统一种子数会在高速端得到不可分辨的结论；
- 不得删除不利结果或优化失败结果。

## 13. 正式结果纳入规则

结果只有同时满足以下条件才能进入正式汇总：

- 对应理论 Gate 已通过；
- G12A 已通过，Plant、Controller、Reference、Analysis 和场景版本已冻结；
- 场景在运行前已注册；
- 配置和版本哈希完整；
- Truth 泄漏检查通过；
- 成对运行完整；
- 终止原因已记录；
- 原始日志可重现。

全部正式结果通过 G12B 审计后，才允许进入最终论文图表和归档。

当前 smoke run 固定编号为 `SMOKE-001`，明确排除在所有正式汇总和论文比较之外。

## 14. 待用户在后续 Gate 确认

以下内容故意不填数：

1. 正式车辆、轮胎、执行器和传感器参数来源；
2. MHE 状态和集总参数集合；
3. 模型失配方向、等级和生效时序；
4. 外扰来源、波形、幅值、作用点和触发；
5. 正式路径、速度和初值集合；
6. 传感器采样、噪声、时延和量化；
7. warm-up 和评分时间窗；
8. 随机种子数量与统计置信要求；
9. 跟踪、安全、实时性和失败阈值；
10. 是否加入消融组；
11. “性能更好”的首要判定规则；
12. 仿真证据是否需要进一步扩展到 HIL 或实车数据。

这些问题分别在 G04、G06-G11 提交，不在本文件中擅自假定。
