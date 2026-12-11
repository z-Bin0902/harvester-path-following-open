# 项目进展

## 截至 2026-12-02

当前阶段为**核心系统补齐**。项目保留逐项证据和正式理论门的独立记录。以下是定版控制器和融合工作的最新里程碑，8 月各项基础验证的原始口径保存在文末快照。[当前进度表](CURRENT_STATUS.md) · [理论确认门](THEORY_GATES.md)

| 日期 | 已完成工作 | 证据及适用范围 |
|---|---|---|
| 12 月 1 日 | Fixed-MPC、MHE-MPC 和最终独立 RL 在 708 个去重工况上分别运行。到达终点的场数依次为 684、705、701。 | [全场景复验](../results/final_three_matrix_20261201/结果报告.md) · [RL 权重采用记录](RL_FINAL_ADOPTED_RESULT.md) |
| 12 月 2 日 | 首轮 MPC 与 RL 融合开发试验比较三种权重规则。在随后四条新的 2.0 m/s 双 Ω 路径上，三拍误差加权融合在无附加外力与车速波动两类条件下均到达终点，共 8/8 场。 | [首轮融合开发试验](../results/fusion13_pilot_20261202/结果报告.md) · [新路径全程记录](../results/fusion_handoff_20261202/baseline_runs.csv) |
| 12 月 2 日 | 从 16 个共同入弯前状态复验交接时机。与到长圆弧入口才交接相比，预计提前 2 秒的两次掉头合并横向 RMS 从 42.18 降至 34.34 cm。 | [分阶段误差与逐出口恢复](../results/fusion_handoff_20261202/结果报告.md)。该指标先在同一工况内合并两次独立掉头的采样，再对 8 个工况等权平均。 |

连续完整路径上采用提前 2 秒规则、以及出弯时交回 MHE-MPC 的效果仍待验证。现有结果属于探索性对照，正式实验矩阵处于草案阶段。[实验矩阵](EXPERIMENT_MATRIX.md)

<details>
<summary>基础模型、参考路径、测量及控制器进展快照（截至 2026-08-16）</summary>

> 文档标识：`AUTHORITATIVE_NEW_REBUILD`  
> 版本：1.9  
> 截止日期：2026-08-16  
> 当前正式对比结论资格：不允许（`conclusion_allowed=false`；尚未完成正式冻结和正式实验）

## 1. 总体状态

项目治理和总体架构已经锁定。Plant-Known、Reference、Sensor 语义和动态
Fixed-MPC 已在各自声明范围内验证，Fixed-MPC 权重已按一次性协议整定并冻结。
Plant-Unknown 的架构已按当前代码确认，基础参数和后轮转向映射已实现但未验证，
完整 VDB 模型本体已建成并编译通过，独立开环验收尚未开始。MHE 已完成条件性
可辨识性分析；共享运行时 MHE（实测转角因果输入模型 + 前向敏感度解析 Jacobian）
已实现，2026-08-16 开放验收模型有效性通过（4/4 有效解）但实时预算分类
`RESCOPE_REALTIME_BUDGET`（稳定求解 22–32 ms 超 20 ms），G09 未通过；ANMPC
和正式实验尚未开始。因此当前不能形成正式的控制器性能比较，也不能把探索性
结果写入论文结论。

当前 18 状态 Plant 已接回从零创建的 Simulink 路径跟踪烟雾测试。
它证明完整状态接口、变质量调度、执行器状态、数值闭合、QP 求解和
数据保存能够运行，不证明参数代表真实收获机，也不证明 Fixed-MPC
或 MHE-ANMPC 的性能优劣。

## 2. 核心模块进展

| 模块 | 当前状态 | 已有内容 | 距正式版本的主要差距 |
|---|---|---|---|
| Plant-Known | `VERIFIED`（作用域受限，G01–G04） | 18 状态双轨、四轮转动、松弛、Fiala、摩擦椭圆、隐式载荷、Ackermann、变质量/CG/惯量、外力高度、\(z_h\)、内部速度 PI；结构+几何/质量/执行器已实测验证（2026-07-25 勘误：δmax=33° 虚拟轮物理限、δ̇max=16°/s 辨识值） | 轮胎/λf/Iz/速度环增益保持 `UNVALIDATED`（不得宣称高保真轮胎）；正式冻结留 G12A |
| Plant-Unknown | 理论口径已确认；基础工件 `IMPLEMENTED_UNVERIFIED`；完整模型 `NOT_STARTED` | 独立参数命名空间、后轮 Ackermann 映射和基础审计；当前架构为 `Vehicle Body 6DOF` + 4×`Combined Slip Wheel 2DOF`，无悬架块，后桥中央枢轴不增加自由度，初始 `MaxStep=0.005 s`；最新基础审计 7/7 检查和 7/7 反向检查通过，`conclusion_allowed=false` | 完整 VDB 模型、前驱、外部接口、独立 Sensor/Truth、失效锁存及开环/稳态/动态验收均未完成；154 个无量纲轮胎形状系数仍沿用乘用车默认值，不得宣称为已标定农机轮胎或已验证整车 |
| Fixed-MPC | `VERIFIED`（G08，2026-07-27；权重冻结 2026-07-30） | 共享 6 状态动态核心、冻结 θ0、正式 G06/G07 闭环、Np=Nc=25、严格 16°/s、LTV↔NL 切换、完整 200 行 QP、active-set solver profile、共享可行 warm start 和 fail-loud 回退；CV1–CV5 全通过。**权重 `FROZEN_AFTER_TUNING_SET`（W03：`qEpsi` 15→30、`qR` 2→4），54/54 TUNING_SET 执行 + TUN-01–15 与全部反向检查通过，`nonweight_config_hash`/`solver_profile_hash` 整定前后不变** | 仅剩 G12A 正式冻结哈希；调参集与冻结后重放均 `conclusion_allowed=false`，不得进入正式汇总 |
| MHE | 可辨识性分析 `VERIFIED`（条件性分析口径，2026-07-29）；运行时共享模块 `IMPLEMENTED_UNVERIFIED`（2026-08-16 二次验收 `RESCOPE_REALTIME_BUDGET`） | 可辨识性分析库 `src/mhe_*.m`（8 状态结构点模型、因果窗口、白化投影 FIM、M4→M0 嵌套映射）+ `run_g09a_identifiability`（IV1a–IV7 全过）。**定量结论**：`1e-6` 下数值有效秩 直线0/稳态弯3/S弯4；M4/M2/M1 在所有窗口均未达 MES 门（最佳 M1 理论 MDE 0.1447 vs 目标 0.075，差 1.93×）。**运行时**：单一共享核心、离线回放、在线 Analysis-only 影子、M0 默认、参数门控、失败回退；2026-08-16 修订为实测转角因果输入模型（6 状态车体、转向通道退出测量集改为因果输入）与前向敏感度解析 Jacobian，模块验收 A01–A09 通过（4/4 有效解、最优性 8.5e-6–2.0e-4、残差约 1σ），全测试 151/151 | 实时预算未过：稳定求解 22–32 ms、4/4 超 20 ms；端到端 100 ms 拆分须与 G08 的 70 ms 门在 G09-B 内一并重开；基线为参数冻结的状态 MHE，参数更新仅作受激励门控的诊断功能 |
| ANMPC | `NOT_STARTED` | 无正式实现 | 共享核心、参数更新、可信域、门控、回退和实时调度 |
| Reference | `VERIFIED`（G06，2026-07-24） | 正式模块：割台控制点 \(x_c=4.0\)、G¹ 线弧路径库（\(R\in[5.2,5.8]\) m）、窗口化最近点/Frenet 误差、10 Hz 曲率预瞄、fail-loud 失效锁存（`src/reference_*.m`，RV1–RV5 5/5）；已接入 G08 Plant-Known 闭环 | 正式路径/速度集合（G11）、实测作业路径数据导入、Plant-Unknown 闭环接入 |
| Sensor | `VERIFIED`（G07 语义口径，2026-07-24） | 正式语义模块：双天线 RTK@10Hz（杆臂预置驾驶室中心）、6 轴 IMU、转向角 0.01°/+9% 增益基线已标定、电机转速通道、\(v_y^m\)=地速+杆臂@1.40 m、10 Hz 同步器+使能门、SENS-* 四档、种子子流可复现、SensorBus/Truth 字段契约（`src/sensor_*.m`，SV1–SV5 5/5）；已接入 G08 且 Truth 接线隔离通过 | 噪声/时延/非 GNSS 采样率为 `UNVALIDATED` 典型值；Plant-Unknown 侧必须独立实现（G05/P2） |
| Analysis | `IN_PROGRESS`；正式实验理论仍为 `DRAFT_THEORY` | 历史 smoke/探索性日志、部分指标、结果图和若干模块级配置哈希 | 统一正式 schema、配对运行、统计、失败分类、跨模块哈希及正式/探索结果隔离尚未完成验证 |

## 3. 历史烟雾测试快照（2026-07-23）

> 本节至第 9 节为 `SUPERSEDED_HISTORICAL_SNAPSHOT`，仅保留用于追溯；其中
> “当前”和“尚未完成”均指 2026-07-23，不代表项目现状，不得用于当前状态判断或
> 正式结论。

```text
空间正弦路径
      ↓
理想同步测量 -> 运动学 Fixed-MPC -> 后轮转角命令
      ↑                                   ↓
      └----------- 18 状态 Plant-Known
                         ↑
                  目标速度和环境输入
```

### Plant-Known 当前实现

18 个连续状态：

\[
[X,Y,\psi,v_x,v_y,r,\omega_{1:4},\alpha_{e,1:4},
\delta_r,\dot\delta_r,z_h,\xi_v]^T .
\]

已包含：

- 平面双轨四接地点；
- 前轮驱动、后轮 Ackermann 转向；
- 四轮转动；
- 侧偏角松弛；
- 负 \(C_\alpha\) 下的 Fiala 横向力；
- 纵向候选力和摩擦椭圆缩放；
- 同一 RHS 的准静态载荷/加速度隐式闭合；
- 空机加物料载荷生成的 \(m,l_f,l_r,h_G,I_z\) 准静态调度；
- 外力作用高度进入纵向和横向载荷转移；
- dynamic play-like 转向回差、二阶转向和角度/速率投影；
- Plant 内部连续速度 PI、转矩限幅和反计算抗饱和。

尚未完成：

- G01-G04 全部理论和验证门；
- 真实传感器与具名 Sensor/Truth bus；
- 故障锁存和唯一失效码；
- 全有效域开环、镜像、联合滑移和作用高度成对试验；
- 已验证的车辆、轮胎和执行器参数。

### Fixed-MPC 原型

输入接口为：

\[
[e_y,e_\psi,v_y,r,v_x,\kappa_{\mathrm{ref}}].
\]

实际预测模型为：

\[
\dot e_y=v_xe_\psi,\qquad
\dot e_\psi=-\frac{v_x}{L}\delta_r-v_x\kappa_{\mathrm{ref}},
\]

\[
\dot v_y=-4v_y,\qquad \dot r=-4r.
\]

由于 \(Q=\operatorname{diag}(210,130,0,0)\)，\(v_y,r\) 不参与优化。因此它实质是两状态运动学 MPC，不是最终动态 Fixed-MPC。

### 测量原型

当前链路为：

```text
Plant 43维输出 -> Causal Memory -> 0.1 s ZOH -> Reference/Fixed-MPC
```

它没有噪声、量化、独立传感器延迟或物理 Sensor bus。Memory 只是求解器因果处理，不代表正式传感器延迟。

### Reference 原型

\[
y_{\mathrm{ref}}=0.9\sin\left(\frac{2\pi X}{32}\right).
\]

误差在前轴中心控制点计算，采用相同 \(X\) 截面的路径法向投影，不是最近点/Frenet 正交投影。MPC 只获得当前位置曲率，没有预测时域曲率预瞄。

## 4. 烟雾测试配置

- 仿真时长：42 s；
- 目标速度：1.25 m/s；
- 初始横向偏移：0.55 m；
- \(\mu_x=\mu_y=0.64\)；
- \(F_{d,x}=F_{d,y}=M_d=0\)；
- MATLAB/Simulink：R2023b；
- 求解器：`ode23t`；
- 最大连续步长：0.01 s；
- MPC 采样：0.10 s；
- MPC 预测步数：24；
- MPC 转角限制：\(\pm20^\circ\)；
- MPC 转角速率限制：\(\pm12^\circ/\mathrm{s}\)。

当前 18 状态配置还包含从 9300 kg 到 10500 kg 的线性装载 smoke
调度。以上全部是新建合成配置并标记为 `UNVALIDATED`，不是正式实验参数。

## 5. 18 状态闭环集成 smoke 结果

| 指标 | 数值 |
|---|---:|
| 横向误差 RMSE | 0.208451781 m |
| 最大绝对横向误差 | 0.567867271 m |
| 末端绝对横向误差 | 0.036339123 m |
| 航向误差 RMSE | 2.940947183° |
| 最大转向命令 | 20.000000000° |
| 速度 RMSE | 0.035299921 m/s |
| Plant 内部有效标志比例 | 1.000000000 |
| QP 成功标志比例 | 1.000000000 |
| 最大隐式残差 | \(1.998994057\times10^{-7}\) |
| 垂向载荷和误差最大值 | \(2.910383046\times10^{-11}\) N |
| 最小原始轮载 | 19241.376763972 N |
| 总质量/物料质量增量 | 1200 / 1200 kg |
| CG 前移/升高 | 0.057142857 / 0.091428571 m |
| 横摆惯量增量 | 1645.714285714 kg·m² |
| 烟雾阈值 `pass` | 1 |

### Plant 专项实现一致性测试

独立 harness 的 S00-S04 全部通过：

| 测试 | 结果 |
|---|---:|
| S00 状态/输入通道/输出维数 | 18 / 9 / 43（2 个输入端口：1+8） |
| S01 调度最大相对误差 | 0 |
| S01 重量闭合最大相对误差 | \(3.191144922\times10^{-16}\) |
| S01 最大隐式残差 | \(1.602051825\times10^{-13}\) |
| S02 外力高度解析/实测轴荷差 | 988.0199875 / 988.0199875 N |
| S03 迟滞状态方程 NRMSE | \(4.488625202\times10^{-4}\) |
| S04 速度 PI 代数最大相对误差 | \(1.139224848\times10^{-14}\) |
| S04 转矩饱和占比 | 0.134422577 |
| S04 恢复误差比 | 0.006287266 |
| 专项测试总体 `pass` | 1 |

解释限制：

- `pass=1` 只表示通过人工设置的 smoke 阈值；
- `plant_valid_fraction=1` 只表示内部数值有效门未触发；
- `mpc_success_fraction=1` 只表示 QP 返回成功；
- 上述三项均不构成物理或控制性能验证。
- 质量、CG 和惯量变化只证明合成调度按定义执行，不证明真实收获过程；
- 当前控制器仍是运动学 smoke fixture，不能作为 Fixed-MPC 正式结果。
- 专项测试证明代码符合当前方程定义，不等于真实收获机参数或高保真验证。

## 6. 已完成的技术检查

- 生成并保存 `PathFollowingControlSystem18State.slx`；
- 完成 42 s 的 18 状态闭环仿真；
- 18 状态 Plant、参数、建模和运行入口 `checkcode` 总问题数为 0；
- Simulink 模型更新成功；
- 保存 PNG、MAT 和文本指标；
- 独立执行 S00-S04 结构、调度/轮载、外力高度、迟滞和速度 PI 测试；
- Plant 有效标志与隐式残差已记录；
- MPC 求解状态已记录。

## 7. 当前工件

- [18 状态 Simulink 模型](../models/PathFollowingControlSystem18State.slx)
- [18 状态运行入口](../run_path_following_demo_18state.m)
- [18 状态建模入口](../build_path_following_model_18state.m)
- [18 状态参数入口](../init_pfcs18_params.m)
- [18 状态 Plant-Known](../src/plant_known_18state_sfun.m)
- [Fixed-MPC 原型](../src/fixed_mpc_sfun.m)
- [Reference 原型](../src/path_reference_sfun.m)
- [Plant 专项验证入口](../run_plant18_validation.m)
- [G06 Reference 配置](../src/reference_config.m)
- [G06 路径构建器](../src/reference_path_builder.m)
- [G06 路径独立复核](../src/reference_path_validate.m)
- [G06 路径求值](../src/reference_path_eval.m)
- [G06 路径库](../src/reference_path_library.m)
- [G06 最近点误差](../src/reference_error.m)
- [G06 曲率预瞄](../src/reference_preview.m)
- [G06 只读审计入口](../run_g06_reference_audit.m)
- [G07 Sensor 配置](../src/sensor_config.m)
- [G07 量测模型](../src/sensor_measurement_model.m)
- [G07 采样流生成](../src/sensor_stream_generate.m)
- [G07 同步器](../src/sensor_synchronizer.m)
- [G07 MHE 历史窗口](../src/sensor_history.m)
- [G07 总线字段契约](../src/sensor_bus_definition.m)
- [G07 只读审计入口](../run_g07_sensor_audit.m)
- [程序命名与分类规范](PROGRAM_NAMING_AND_CLASSIFICATION.md)
- [Fixed-MPC 轨迹可视化诊断（只读）](../run_fixed_mpc_trajectory_review.m)
- [镜像初值验证](../run_fixed_mpc_mirror_initial_condition.m)
- [权重整定（TUNING_SET）](../run_fixed_mpc_weight_tuning.m)
- [冻结后九配置重放对比](../run_fixed_mpc_post_freeze_replay.m)
- [控制器配置指纹/哈希](../src/pfcs_controller_config_fingerprint.m)
- [运行工件标签校验](../src/pfcs_run_artifact_policy.m)
- [闭环性能时序重建](../src/pfcs_performance_series.m)

2026-12-02 复核时，下列五项在快照注明的位置未找到对应文件，保留名称与相对工程根目录的原路径供追溯。

- 18 状态 smoke 指标（`results/metrics_18state.txt`）
- 18 状态闭环图（`results/path_following_18state_result.png`）
- 18 状态诊断图（`results/plant18_diagnostics.png`）
- 18 状态 smoke 数据（`results/path_following_18state_results.mat`）
- 本次专项验证摘要（`results/plant18_validation/run_20260723_224551_982/plant18_validation_summary.txt`）

## 8. 本次结果能证明什么

- 18 状态 Plant 接口和新信号链能够独立运行；
- 后轮转向的基本方向和闭环负反馈能够工作；
- 变质量/CG/惯量、\(z_h\)、\(\xi_v\) 和外力高度已进入 Plant 代码；
- 四轮、轮胎和隐式闭合能在该单一温和工况下数值运行；
- `quadprog` 能持续求解当前运动学 QP；
- 数据和指标能够自动保存。

## 9. 本次结果不能证明什么

- 不能证明 Plant 高保真；
- 不能证明参数代表真实收获机；
- 不能证明当前载荷转移、轮胎或执行器在全工况正确；
- 不能证明 Fixed-MPC 是最终控制器；
- 不能比较 Fixed-MPC 与 MHE-ANMPC；
- 不能证明模型失配或外扰下的鲁棒性；
- 不能代表 Plant-Unknown；
- 不能进入论文正式对比。

## 10. 已知技术限制

- Plant-Known 为作用域受限 `VERIFIED`；轮胎/λf/Iz 等未标定项仍不得宣称高保真；
- 参数为**部分实测 + 部分 `UNVALIDATED`**（`parameter_status=PARTIALLY_VALIDATED`）：几何/质量/CG/轮径/驱动/执行器为实测或实测辨识；轮胎整组、`λf`、`Iz_ch`、速度环增益仍 `UNVALIDATED`；
- 当前变质量是准静态参数调度，不包含物料动量通量；质量属性已由 `pfcs_mass_properties` 单一真相源按平行轴律现算（G02 已消除节点间 Iz 不一致与外部不自洽风险）；
- 外扰只提供纵/横力作用高度与 CG 横摆力矩，尚无完整三维作用点和自由力矩；
- 失效策略已改为**锁存**（G03 选项 A）：无效即用 DWork 锁存 `valid=0`+冻结导数，由 Analysis 终止归为失败；唯一故障码输出留 G07/Analysis 总线重构；
- 当前轮胎是独立纵/横候选力加摩擦椭圆缩放（非完整 combined-Fiala，G03 已声明有效域）；转向迟滞已如实改名为率限成形/游隙滞后（非率无关回差），保真留 G04；
- 当前有效域检查尚未冻结；
- 旧 smoke 模型仍保留理想 `Memory+ZOH` 和正弦 Reference，仅作历史集成 fixture；G08 正式候选闭环已接 `sensor_sfun` 与 G06 Reference，并通过接线级 Truth 隔离；
- G08 动态 MPC 已验证 active-set 完整约束 profile；旧 IP 的 10 拍触顶仅保留为诊断历史，当前 1104/1104 求解成功、零超期/零 fallback；
- 尚无可运行的完整 Plant-Unknown、运行时 MHE、ANMPC、正式噪声/时延配置及失配或外扰实验；已有 Plant-Unknown 基础工件和离线可辨识性分析不等于这些完整功能已经实现。

## 11. 当前阻塞与下一步

不存在工具性阻塞。下一步按理论门执行：

1. G01–G04 已完成（Plant-Known 作用域受限 `VERIFIED`，2026-07-24）；
2. G06 Reference 已完成（`VERIFIED`，RV1–RV5 5/5，2026-07-24）；
3. G07 Sensor 已完成（语义 `VERIFIED`，SV1–SV5 5/5，2026-07-24；噪声/时延为 `UNVALIDATED` 典型值，闭环封装与接线级泄漏审计留 G08/G12A）；
4. G08 Fixed-MPC 已完成（`VERIFIED`，CV1–CV5 全通过；**权重已于 2026-07-30
   按协议一次整定并冻结为 `FROZEN_AFTER_TUNING_SET`（W03），2026-07-31 全量
   回归在新权重下通过**）；
5. 下一关键路径首先是申请并执行 **MHE 离线可行性尖刺**：基线为参数冻结的状态
   MHE，先检查状态重构改善和 20 ms 指示性预算；只有得到 `GO`，才进入运行时
   窗口/到达代价/正则化/边界/激励门控/失效回退/实时门实现；
6. **G11 定稿必须处理** `EXPERIMENT_MATRIX.md` §8.1 登记的四条诊断输入：
   方向不作独立因子、种子数按速度分层（2.0 m/s 约需每配置 12 个）、
   0.8→1.25 m/s 步长不可分辨、失配量值不可引用；
7. Plant-Unknown 架构已按当前代码确认，下一项为完整 VDB 14DOF 模型构建和独立
   开环验收；可与 MHE 离线尖刺并行，闭环留 G12A 后一次性盲测；
8. 遗留：G08 的 70 ms 墙钟门仍 `IMPLEMENTED_UNVERIFIED`（整定集 54 次中 4 拍
   超期、最大 0.363 s，且最大一次出现在最容易的 straight@0.8，与
   `H_RT_LOG_PRESSURE` 一致但未获验证）。

在对应 Gate 通过前，不继续用 smoke 指标调最终控制器。权重已冻结，任何
后续改动都必须重新走调参协议并重新冻结。

## 12. 进展变更记录

| 日期 | 变更 |
|---|---|
| 2026-08-16 | **G09-B 因果转向执行器输入模型修订与实时预算重审（`EXPLORATORY_NOT_OFFICIAL`）**。阶段一只读调查定位 2026-08-13 验收失败的三个叠加根因（未建模游隙 `z_h` 结构失配 20–40σ、非光滑投影下有限差分梯度爆炸、求解结构昂贵），形成设计备忘录 `docs/MHE_CAUSAL_ACTUATOR_INPUT_DESIGN_MEMO.md`。经用户批准方案一·B：估计模型改为 6 状态车体 + 校准实测转角因果输入（ZOH、50 Hz、逐通道溯源），转向通道退出测量集；求解侧以前向敏感度方程解析 Jacobian 取代有限差分（单循环积分、内联导数、M0 仅 9 列敏感度）、容差 1e-10、`MaxIterations=40`、dt=0.02（与 dt=0.005 参考轨迹逐位一致）、S-Function 初始化热身；输出架构升级为状态数参数化 V2；G09-A 入口经构造参数锁定旧执行器模型（行为不变）。全测试 151/151；二次开放验收 A01–A09 通过（4/4 有效解、最优性 8.5e-6–2.0e-4、残差约 1σ）、A10 `RESCOPE_REALTIME_BUDGET`（稳定求解 22–32 ms、首窗约 64 ms，4/4 超 20 ms）。证据 `results/mhe_module_acceptance/run_20260816_224316_843` 保持 OPEN；G09 不晋级，端到端预算拆分待与 G08 的 70 ms 门一并重开 |
| 2026-08-04 | 完成已知车辆方程量化证据口径同步（只读核对、未运行新仿真）：13 次不可变方程审计结果按参数精确分为三组。早期 9300 kg/1200 kg/0.5 m 快照的旧式节点惯量线性插值反事实偏差为 8.0593532555 kg·m²（`results/g02_equation_audit/run_20260724_163928_008/`）；当前 7800 kg/2300 kg/0.7 m 快照的保存离散值为 56.1494690838 kg·m²、连续解析最大值为 56.1494771330 kg·m²（`results/g02_equation_audit/run_20260731_015437_126/`）。所有 13 次 Plant 惯量相对平行轴律误差均为 0；两个数都不是车辆方程误差。历史记录保留，当前值并列登记；Plant-Known 仍为作用域受限 `VERIFIED`，惯量参数仍 `UNVALIDATED`，`conclusion_allowed=false` |
| 2026-08-01 | 用户确认 Plant-Unknown 权威文档按当前基础代码架构同步：`Vehicle Body 6DOF` + 4×`Combined Slip Wheel 2DOF`，不设置悬架块；后桥中央枢轴不增加自由度，两个后轮保留独立轮跳近似；初始 `MaxStep=0.005 s`。最新基础审计 7/7 检查和 7/7 反向检查通过，但证据只覆盖参数命名空间、后轮转向几何和轮胎默认值分类，不覆盖完整 VDB 模型或车辆物理验证，`conclusion_allowed=false` |
| 2026-07-23 | 创建全新 Simulink 路径跟踪烟雾测试 |
| 2026-07-23 | 完成 42 s 仿真、日志、指标和图 |
| 2026-07-23 | 锁定 Plant-Known 18 状态目标和 VDB 14DOF Plant-Unknown 路线 |
| 2026-07-23 | 建立新的契约、计划、理论门、进展和实验矩阵文档 |
| 2026-07-23 | 实现 18 状态 Plant-Known、内部速度环、回差、变质量调度和外力作用高度 |
| 2026-07-23 | 完成 42 s 18 状态闭环集成 smoke，更新模型、日志、指标和诊断图 |
| 2026-07-24 | G01 坐标/单位/力与角度符号只读审计通过（TV1–TV5 6/6，`checkcode` 0），坐标与符号约定锁定 |
| 2026-07-24 | G02 方程审计通过（MV1–MV4 4/4）；采纳质量属性单一真相源改造（新增 `pfcs_mass_properties`，`schedule`→`massModel`，RHS 内平行轴现算 + Plant 侧硬校验）；在当日早期 9300 kg/1200 kg/0.5 m 参数快照下，量化旧式节点惯量线性插值的反事实偏差为 8.0593532555 kg·m²；G01、`run_plant18_validation` 回归通过；`checkcode` 全 0 |
| 2026-07-24 | G03 轮胎/载荷/执行器/闭合审计通过（TG1–TG6 5/5）；失效策略改为锁存（DWork + `applyFaultLatch`，18 连续状态不变），迟滞如实改名（无方程改动）；轮胎律离线重构误差 Fx=Fy=0、Fiala C¹、失效锁存不闪回；G01/G02/plant18 回归通过；`checkcode` 全 0 |
| 2026-07-24 | G04 部分：落盘用户实测参数（几何 L=2.95/车宽2.50、质量 m_ch=7800/m_g,max=2300、CG x_ch=1.40/h_ch=1.70/loadX=2.10、轮径 0.60/0.35、驱动 电机×40=±15200/−14000、δ̇max=22°/s、装载 7 kg/m）；执行器由实测 PID 转向试验辨识（`run_g04_actuator_id`：ωn=2.67 rad/s、ζ=0.50、9% 传感器增益归 G07）；轮胎/λf/Iz 仍 UNVALIDATED；G01–G03+plant18 全回归通过、`checkcode` 全 0 |
| 2026-07-24 | G04 决定：用户不追加车辆动态实测数据（低速轮胎不可观）；Plant-Known 收尾为**作用域受限 VERIFIED**（结构+几何+质量+执行器已验证，轮胎/λf/Iz 保持 UNVALIDATED）。Plant-Known 阶段完成，转下一任务（G05/G06/G07/G08）|
| 2026-07-24 | G06 Reference 理论确认并实现：割台控制点 \(x_c=4.0\) m（实测 3.5+0.5，y=0 平面投影）、\(e_y\) 左正/\(e_\psi\) wrap、G¹ 线弧路径库 \(R\in[5.2,5.8]\) m（曲率可跳变、S 弯插 ≥10 m）、10 Hz 当前速度曲率预瞄、\(e_{y,\max}=2.0\) m + 置疑计数 fail-loud 锁存、末段切线延伸。新增 `src/reference_*.m` 七件与 `run_g06_reference_audit`（RV1–RV5 5/5，逆投影/追踪误差 ~3.6e-15）；G01/G02/G03/plant18 全回归通过、`checkcode` 全 0。近极限 \(R_{\min}=5.2\)（稳态 ≈29.6° vs 物理 31°）经用户知情确认，作为 G08 约束设计输入 |
| 2026-07-24 | G07 Sensor 理论确认并实现：双天线 RTK@10 Hz（杆臂预置驾驶室中心 x_a=3.2）、6 轴 IMU、转向角 0.1°/+9% 增益（基线已标定、未标定留 G11）、电机转速通道（减速比 UNVALIDATED）、\(v_y^m\)=地速旋转+杆臂@x_ref=1.40、10 Hz 最新有效同步器+启动/缺样使能门、SENS-* 四档、threefry 种子子流、SensorBus/Truth-only 字段契约。新增 `src/sensor_*.m` 六件与 `run_g07_sensor_audit`（SV1–SV5 5/5：通道重构 0、Fixed 向量 3.6e-15、σ 相对误差 ≤1.85%、增益斜率 1.0901、窗口计数 [10,100,50,50]、断流 5.3 s 拍失效）；G01/G02/G03/G06/plant18 全回归通过、`checkcode` 全 0。接线级泄漏审计留 G08/G12A |
| 2026-07-25 | G08 开工前跨 Gate 复核与勘误：核实 9% 增益链条自洽、offset=0.012° 可忽略、G06/G07 几何单一来源一致。发现并修正：①试验 ±31° 是命令饱和非物理限（实测左后轮真实角 ±36.3°），用户定虚拟轮物理限 δmax=33°、31° 归 G08 命令限；②δ̇max 口头 22°/s 被辨识值取代，用户定 16°/s（辨识 16.7°/s，原始斜率统计被 3.3° RMSE 噪声污染）；③R∈[5.2,5.8] 参考点先答"前轴"，经量化两种口径差异后用户改定为 **A：参考路径（割台控制点轨迹）半径**，G06 实现与 RV1–RV5 不变、仅改述口径（δ_ss≈30.1°，余量：命令限 32° 下 1.9°/物理限 33° 下 2.9°）。`init_pfcs18_params` 已改，G01/G02/G03/G06/G07/plant18 回归 6/6 通过、`checkcode` 0；同步修正 THEORY_GATES G04 状态不一致与错误归因、PROJECT_PLAN 过期阶段状态 |
| 2026-07-27 | G08 审计再审计（仍为 `IMPLEMENTED_UNVERIFIED`）：用户发现并修正初值控制点力臂、命令漏记、CV3 乘子、Sensor 同拍重复采样和绘图问题；独立复核后又修正 Controller/诊断端口错误接线、Controller 与 Sensor 的 `Outputs` 非幂等状态推进（current/pending + `Update`）、失能恢复的转角差分、完整且尺度化的 KKT（含原始/对偶可行性、互补性、Hessian 半正定及失败守卫）、命令幅值/实际变化率、Sensor/Reference 连续有效性、严格 `exitflag==1` 与 applied-command 日志。相关 5 个核心文件 `checkcode` 均为 0。16:45 启动的中间回归（不含 16:52 后最新审计判据）显示 CV1–CV4 通过、CV5 真实失败：四算例均出现 `exitflag=0`/fallback，峰值控制步耗时 0.1327–0.1690 s，高于 0.100 s 预算，故不得把旧 `pass` 当 G08 证据。最终全量重跑等待两个理论口径确认：move-blocking 的 16°/s 是逐拍 ZOH 硬限还是块间平均限；命令因果元件是明确 100 ms 一拍延迟还是仅数值断环。 |
| 2026-07-27 | 用户确认 G08 两项口径并完成重构：取消 move blocking（Np=Nc=25，逐拍严格 1.6°，时域行程 40°）；Plant-Known 拆为 `delta_cmd` 非直通端口 + 8 路直通端口，取消人为 Memory 延迟。同步六处调用、重生成正式 SLX；G01/G02/G03/Plant18 全回归通过，12 文件 `checkcode` 0。修复原单槽/不完整键缓存（完整 Ad/Bd/Q/R + 64 槽 LRU、每 case 冷启动）并补分阶段计时。最新 G08：CV1–CV4 通过、CV5 失败；缓存 1084/1104=98.19%，DARE miss 最大 2.37 ms，10 拍 `quadprog` 达 201 次迭代（exitflag=0），QP 峰值 248.69 ms/控制步 250.56 ms。证据 `results/g08_controller_audit/run_20260727_175111_418/`；G08 保持 `IMPLEMENTED_UNVERIFIED`。 |
| 2026-07-27 | G08 求解器诊断：24 个失败/慢 QP 精确重放否定 \(H_{UU}\)/Gu 病态、共享 slack 同时贴边和模式切换三项假设；消融定位为 IP+3 shared slack+150 epigraph 行组合。IP1000 仍触顶；Jacobi 虽 `exitflag=1` 但物理 KKT \(1.37\times10^{-3}\) 而拒绝；active-set 完整 200 行 24/24 通过。用户批准只改算法+共享可行 warm start，不做子采样/尺度化。 |
| 2026-07-27 | G08 完成并升 `VERIFIED`：profile `G08_AS_FULL200_MI200_OT1E-8_CT1E-8_WS_SHIFT_PROJECT_SLACK_V1`；仅 `exitflag=1` 且未触顶可接受，fallback 原样。CV1–CV5 全通过；1104/1104 求解成功，最大迭代 84（余量 116），`quadprog` 最大 11.52 ms、控制步最大 58.91 ms，零触顶/超期/fallback；四工况各一次全零冷启动，全部 seed 最大违背 \(3.82\times10^{-17}\)。G01/G02/G03/G06/G07/Plant18 回归全过；证据 `results/g08_controller_audit/run_20260727_200519_817/`。权重仍 `PROPOSED_INITIAL`。 |
| 2026-07-27 | **G04-B 未标定参数物理补全**：用户说明试验车零件非标、轮胎小厂配套、参数不可获得或不可信——此即 MHE 参数估计的现实动机。新增类别 `PHYSICS_DERIVED_UNVALIDATED`（与实测项严格分离，**验证状态不变**）。`Fz0` 计算前移，轮胎刚度改为 `归一化系数×Fz0` 现算；`Calpha0`→−4.0/−3.2·Fz0、`loadExponent`→0.80、`Ckappa`→5.0·Fz0、`sigmaAlpha`→0.55/0.32、**`cRr` 0.017→0.07**（旧值为沥青路面值）、`wheelInertia` 52/24→130/9（前含 40:1 反射惯量）、`λf`→0.85（摆动后桥假设）、`speedKp`→5.4e3（τ=1 s 反推）、`loadIzPerMass`→0.92；μ 不动（归 G11）。新增只读核查 `run_g04b_parameter_check.m`（PC1–PC5）。**并修正一处既有不自洽**：旧参数下前轮 Fiala 滑移角 33.3° 越出 `alphaValidMax=32°`，新值 25.6°/31.0° 均在域内。 |
| 2026-07-27 | G07 更正：后轮转角传感器分辨率 **0.1° → 0.01°**（用户 2026-07-27），量化已远小于 0.05° 噪声；`sensor_config.m` 与 G07 文档、审计声明同步。 |
| 2026-07-31 | **G05 开工：Plant-Unknown 参数命名空间与后轮转向映射（`EXPLORATORY_NOT_OFFICIAL`）**。按 `PROGRAM_NAMING_AND_CLASSIFICATION.md` 新建 `src/plant_unknown_params.m`、`src/plant_unknown_rear_steer_map.m`、`verify_plant_unknown_implementation.m`；`checkcode` 全 0，PUV-01–06 六项检查 + 六项故意破坏反向检查全过。**独立性实测**：两个 PU 源文件的静态依赖闭包共 2 个文件，不含任何 Plant-Known 实现（`requiredFilesAndProducts`，非栈快照）。**自洽性实测**：惯量箱体精确复现 PK 的 \(k_z=1.72\) m（Ixx/Iyy/Izz = 11576.5 / 26527.0 / 23075.5 kg·m²）；Magic Formula 在参考载荷处的归一化侧偏刚度精确等于 4.0 / 3.2 rad⁻¹。**Ackermann 几何旁证**：虚拟轮 31°（试验命令饱和值）时内轮 37.320°，与实测记录的 36.3° 差 1.020°，在事前声明的 2° 容差内——实际连杆非精确 Ackermann，故此为合理性旁证而非验证。**架构自我更正（同日）**：探查 VDB 块接口后发现 `Combined Slip Wheel 2DOF` 的 "2DOF" = 车轮自转 + **垂向**（块内含 `vertType`、`VERTICAL_STIFFNESS/DAMPING`、`zo/zdoto` 状态），即**垂向柔度原生位于轮胎块**。因此原计划的"把柔度放进悬架槽位、轮胎垂向设刚性"是错的——加悬架块会**增加自由度反而打破 14**。已撤回，改用 VDB 原生架构：`Vehicle Body 6DOF` + 4×`Combined Slip Wheel 2DOF`、**不含任何悬架块**，4 个垂向自由度即四条轮胎的径向变形。后桥中央枢轴**不作为自由度**，而实现为"两个后轮垂向力的合力作用在中轴线枢轴点"的力路由（不增状态，保住 14 DOF），其唯一力学后果——后桥不向机架传递侧倾力矩、λf→1——被精确捕获；已声明的近似是每个后轮保留各自的跳动自由度（后桥梁按轻质处理）。**最快模态因此由"后桥摆动"改判为"后轮跳动"**：轻的后非簧载质量装在刚度更高的小轮胎上 ⇒ **10.786 Hz**，仍几乎正对 10 Hz 控制拍，故 `max_step = 0.005 s` 的结论不变（四模态采样 18.5–470.5 点/周期，高于 15 点门限），代价仍是 PU 约为 PK 两倍慢。**新增 PUV-07（轮胎默认值残留）**：`Combined Slip Wheel 2DOF` 默认挂乘用车参数集 `vdynPassCar.mat`（`FNOMIN=14000`、`UNLOADED_RADIUS=0.5132`、`WIDTH=0.295` 等），若不逐项替换会悄悄跑成一台乘用车。因 MF 系数共 **154 个**、无法从第一性原理全部导出，故做**三类显式切分**并由审计双向断言：`MUST_OVERRIDE`（量纲/车辆特定量，断言**必须**不同于默认）、`DECLARED_SAME_AS_DEFAULT`（数值保护量，断言**必须仍等于**默认，使声明不能当遮羞布）、`DECLARED_INHERITED`（无量纲形状系数，如实声明沿用乘用车值）。两张清单须互斥且合并覆盖全部量纲量。**该检查首次运行即抓到真实问题**：`FZMIN=100` 与默认相同——经判断它是垂向载荷数值下限而非车辆属性，故改**分类**（移入 `DECLARED_SAME_AS_DEFAULT` 并记理由），而非改数值去凑过检查。**必须报告的限制**：PU 轮胎是"MF 结构 + 收获机标度的主系数 + 沿用的乘用车形状系数"，**不是**经标定的农机轮胎模型。另更正一处措辞：MF 并非无松弛，而是以胎体柔度（`LATERAL_STIFFNESS`）实现，与 PK 的显式一阶 \(\alpha_e\) 滞后**结构不同而非缺失**。证据 `results/plant_unknown_base_audit/run_20260801_113847_608`（7/7 检查 + 7/7 反向破坏检查，`checkcode` 全 0；`run_20260731_221145_399` 为架构更正前版本，保留但不得引用其模态数值）|
| 2026-07-30 | **Fixed-MPC 轨迹可视化诊断（`EXPLORATORY_NOT_OFFICIAL`）**。新增 `run_fixed_mpc_trajectory_review.m`（只读，不重跑任何仿真，源 MAT 逐字节未变；TRJ-01–06 六项检查 + 六项故意破坏反向检查全过）。修复实质缺陷：`buildReport` 用 char 格式串调用 `compose`，MATLAB 此时返回 **cell** 而非 string，导致 `lines(end+1)` 抛异常——此前三次运行只出图出表、无报告。**结论**：① 误差按等配置平均 RMSE 排序为 出弯 0.327 > 直线/初始 0.241 > 弧中 0.226 > 入弯 0.091 m；② 十个弧段**全部提前起转**（提前 0.86–1.96 s，占 1.88 s 的 46%–104%），"起转过晚"不成立；③ 2.0 m/s 的速率饱和主要在**直线段**（段内 67–76% vs 弧段 35–55%），是阻尼不足；④ 峰值 1.425 m（turn_right_R52/2.0/full/DELAYED）因果链为 进弯直线振荡 → 入弯时执行器停在错误一侧 → 速率限追不上 → e_y 涨到 1.42 m → 撞 32° 命令限 → 航向误差 −23° → 出弯反向超调，QP 成功率 1、fallback 0、完成率 100%，非求解失败。证据 `results/fixed_mpc_trajectory_review_exploratory/run_20260730_212715_102` |
| 2026-07-30 | **镜像初值验证（`EXPLORATORY_NOT_OFFICIAL`）**。`run_fixed_mpc_mirror_initial_condition.m`，唯一干预 `ey0 +0.4 → −0.4 m`，其余（含三个主种子）逐项不变；MIR-01–10 十项检查 + 十项故意破坏反向检查全过。turn_right_R52@2.0/DELAYED/empty/rho=1 的 Truth e_y RMSE 由 0.6465–0.6480 m 降到 0.2957/0.3182/0.3827 m。按事前落盘的闭区间判据（三个种子须全部落入 turn_left 的 0.2835–0.3257 m）判为 **`MIRROR_NOT_CONFIRMED`**（0.3827 越界），但"存在 0.64 量级未识别不对称机制"分支被明确排除，左右差距由 2.17× 塌到 ≈1.11×。**G11 处理方式**：方向不作为独立因子，残差按种子离散度处理（2.0 m/s 每配置约需 12 个种子）。已声明限制：来源记录未保存完整代码哈希，历史代码逐字节同一性不可证明；噪声实现未镜像 |
| 2026-07-30 | **G08 权重一次性整定并冻结（`TUNING_SET`）**。6 候选 × 9 Plant-Known 名义场景 = 54 次执行，54/54 COMPLETED、0 失败、全部 `run_feasible`；TUN-01–15 十五项检查 + 十五项故意破坏反向检查全过。按事前声明的字典序规则选中 **W03（`qEpsi` 15→30、`qR` 2→4）**，worst RMSE 0.3639→0.2650 m、worst peak 0.8093→0.5594 m、平均命令总变差 4.022→3.886（最平顺）。**被数据否定的假设**：`rDu` 单调降低更好（W01 25 优于 W02 12.5）、`rTerminalInput` 降低改善出弯（W05 最差）。冻结写入 `src/controller_config.m`（`FROZEN_AFTER_TUNING_SET` + 四个溯源哈希 + 证据目录），四哈希与冻结请求逐位一致，`nonweight_config_hash`/`solver_profile_hash` 整定前后不变；反向验证 `qR+1e-9` 立即改变哈希。冻结后九个 `SENS-DELAYED` 重放 9/9 通过（RPL-01–07 + 反向 7/7）：worst RMSE 0.6480→0.5214 m、worst peak 1.3104→1.0604 m，9 例中 5 例改善；**每配置仅一个种子，高速端 −20% 属单种子观测，不作定量收益声明**。证据 `results/fixed_mpc_weight_tuning/run_20260730_213838_536`、`results/fixed_mpc_post_freeze_replay/run_20260731_003800_152` |
| 2026-07-30 | **作废一次无效整定执行**。同一整定集曾有两个 MATLAB 进程（19:03 与 21:26）并发写入同一输出目录，单条记录的产生进程不可证明。按"证据必须可追溯"整目录作废并保留（`results/fixed_mpc_weight_tuning/DISCARDED_concurrent_write_run_20260730_190250_248` + `DISCARDED_REASON.txt`），完整 54 次执行由单进程从零重跑。该目录不得被引用、恢复或用于任何权重论证 |
| 2026-07-31 | **冻结后全量回归通过**：G01 6/6、G02 4/4、G03 5/5、plant18 S00–S04、G06 5/5、G07 5/5、G09-A IV1a–IV7、**G08 CV1–CV5 在新权重下 `pass=1`**（1104 拍、零 deadline miss、零 fallback、最大迭代 92/200、Truth 隔离通过）；`checkcode` 全 0。回归中修正一处**证据自相矛盾**：G08 摘要解释段硬编码 "weights are PROPOSED_INITIAL"，与同文件按实读出的 `FROZEN_AFTER_TUNING_SET` 冲突，已改为实读 `meta.weight_status` 并重跑确认（`results/g08_controller_audit/run_20260731_020751_848`）|
| 2026-07-29 | **G09-A 可辨识性分析通过（条件性口径）**。新增 `src/mhe_config/mhe_model_rhs/mhe_window_build/mhe_window_measurements/mhe_window_fim/mhe_reduction_maps.m` 与 `run_g09a_identifiability.m`（IV1a–IV7 全过、`checkcode` 0）。迭代中修复的实质缺陷：先验污染 `I_data`（自由 nuisance 秩 3 加先验后变秩 4）、非多速率档误用栅格筛选替代真实同步快照、RK4 `k4` 越过 ZOH 断点、case ID 碰撞、`is_psd` 截断后自证其真、IV1c 恒真自检与两侧步长不一致、Truth 检查由栈快照改为静态依赖闭包。**结论**：`1e-6` 下数值有效秩 直线0/稳态弯3/S弯4（圆弯在 `1e-7` 下为 4，故为阈值相关的数值有效秩）；已检查端点上载荷未改变正式秩（满载 θ 最大分量相对变化 11.15%），激励为主要关联因素但秩与载荷独立性未获证明；**M4/M2/M1 在所有窗口均未达 MES 门**（理论 MDE 最佳：M1 0.1447 / M2 后轴 0.2008 / M4 0.279）；按 `1/√T` 的诊断性外推所需窗口 22.3–53 s 期间 CG 漂移 10.7–24.6%，突破 5% 准静态冻结门。**G09-B 基线定为 M0（参数冻结）**。证据 `results/g09a_identifiability/run_20260729_161819_887/`；全部 CRLB 条件于 `PHYSICS_DERIVED_UNVALIDATED` 轮胎参数与 `UNVALIDATED` 噪声典型值，`conclusion_allowed=false` 维持。 |

</details>
