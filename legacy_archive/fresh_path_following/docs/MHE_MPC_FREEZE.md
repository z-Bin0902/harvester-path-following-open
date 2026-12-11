# MHE-MPC 冻结记录（2026-11-04）

**状态**：已冻结，属于“MHE 自适应控制系统／核心系统补齐”阶段的冻结。冻结不推进正式验证门，`conclusion_allowed=false`，也不修改 src 默认值。

**批准**：用户 2026-11-04 批准 J1（“批准 J1”），并同意对 C1 判据 2 的处理（见第 3 节）。执行记录见 [J1 协议](MHE_MPC_FREEZE_J1_PROTOCOL.md)与 [J1 结果](../results/mhe_mpc_freeze_j1_20261104/REPORT.md)。

## 1. 冻结的配置（MPG）

调用 `fixed_mpc_scenario_runner` 时，`shadowOptions` 与 `runContext` 取下表的值。这些值从 C1 的 140 份 MHE 声明中提取，去掉失配等级字段后完全一致，见 `results/mhe_mpc_freeze_j1_20261104/extract/frozen_config.json`。

| 项 | 值 |
|---|---|
| 控制权 | `enabled=true`、`mode="M4"`、`controller_authority="MHE_MPC"` |
| MHE | `estimator_profile="JOINT_PAPER"`、`arrival_penalty_mode="joint"`、`stop_at_path_end=true` |
| MHE 输入语义 | `input_reconstruction="linear_measured"`、`curvature_reconstruction="path_station"`、`published_state="estimate"` |
| 执行器 | `mpc_actuator_model="second"`、`actuator_identification=true`、`mpc_actuator_source="mhe"`、`actuator_identification_gate="burst_hybrid"` |
| 参考模型 | `mpc_reference_model="steady_state_blend"` |
| 低速调硬 | 车速 ≤ 1.25 m/s：`mpc_weight_schedule = struct('mode',"constant",'gain',2)`；更高车速不加此字段（即 MP5H） |
| 权重（`runContext`） | `tuning_set_id="UNIFIED_FOUR_ALGORITHM_TEST_20261023"`、`candidate_id="gentle_tracking"`、`phase="NOMINAL_CANDIDATE"`；qEy 6.25、qEpsi 7.5、qVy 0.5、qR 4、qDelta 0.001、qDeltaDot 0.001、rDu 200、rTerminalInput 50、slackWeight 1e5 |

- **失配等级字段属于实验条件，不在冻结范围内**：`mpc_actuator_parameters`（执行器的标称 wn、zeta、offset）和 `controller_calpha_scale`。
- **不纳入冻结的选项**（全部默认关闭；冻结配置中不得出现）：
  - `mpc_rate_soft_retry`（E1）、`actuator_identification_max_fit_rms_deg`（F1）；
  - `capture_qp_snapshots`（D2）、`mpc_actuator_hold`（E2）、`plant_solver`（H1）。

## 2. 依据

- **C1**（16 个新场景 × F/FG/MP5H/MPG × K0–K4，共 280 条，另有 2 条回归）：[报告](../results/mpc_confirm_c1_20261028/REPORT.md)。
- **D2、E1、E2、F1**：对唯一失败运行 `mp5h_k3_s16` 的诊断与两次修正尝试。两次修正都无效，E2 的归因已被推翻。
- **G1**：该运行 47.35 s 的转向停顿不符合 Plant 自身的转向方程，归类为求解器或截断造成的数值现象。
- **H1**：换用 ode15s（最大步长 1 ms）或 ode45 后，停顿消失，`mp5h_k3_s16` 为 SUCCESS：
  - MHE-MPC 全程 RMS 5.83 cm、反向峰值 21.8 cm；
  - 同求解器下固定 MPC 为 10.17 cm、39.9 cm。
- **I1**：C1 全部 280 条中，只有这一条出现转向方程实质偏离。
- **J1**：用冻结时的 src 回归 `mp5h_k4_s16`、`mpg_k3_s01`，五组记录与 C1 最大差均为 0。

## 3. 冻结判据（C1 第 4 节，不放宽）与判据 2 的处理

- **判据 2 的处理**（用户同意）：`mp5h_k3_s16` 记为“求解器数值个例”，以 H1 `mp5h_ode15s_1ms` 的结果代替。在 C1 规则下，MPG 在 2.0 m/s 时以 MP5H 为别名，所以同一结果也代替 MPG 的这一项。
- **结果**：

| 判据 | 结果 |
|---|---|
| 1. 回归 | 通过（C1 的 2 条与 J1 的 2 条） |
| 2. 280 条全部安全 | 通过（280/280） |
| 3. MPG 相对 MP5H 每级 ≤ 0 | 通过（K0–K4：−5.3%、−5.4%、−6.1%、−5.5%、−5.8%） |

- **代替后的对比**（只报告，16 个新场景，全程 RMS 逐场景比值平均）：

| 对比 | K0 | K1 | K2 | K3 | K4 |
|---|---|---|---|---|---|
| MPG 相对 FG | −0.5% | +0.7% | −14.6% | −20.2% | −23.2% |
| MP5H 相对 F | −1.6% | −0.7% | −19.0% | −24.6% | −29.4% |

- **披露**：
  - K3 这一级的平均中有一条结果是用 ode15s 1 ms 算的，其余都是 ode15s 0.01 s；
  - 同一条运行下，固定 MPC 在两种设置下几乎不变（RMS 10.19 / 10.17 cm）。

## 4. 评估条件与已知限制

- **评估所用求解器**：ode15s，最大步长 0.01 s，RelTol 1e-6，AbsTol 1e-8。这一设置在转向限速处有已知的数值个例（G1、I1）。以后的实验是否改用 ode45 或更小步长，另行决定。
- **低速调硬的范围**：只在 0.8、1.0、1.25 m/s 验证过；1.25–2.0 m/s 之间的调硬规则未验证。
- **场景范围**：新场景仍属于原有路径类别（单弯、S 弯、双 Ω），只变化了几何和起始条件。
- **0.2 s 求解时间的结论范围**：C1 最大单拍 0.19 s，不据此宣称实时性。
- **证据性质**：所有结果都在当前仿真平台上得到，`conclusion_allowed=false`。

## 5. 冻结时的源码哈希

- 范围：`src/` 全部文件与 `init_pfcs18_params.m`，共 229 个文件。
- 聚合 SHA-256：`d9f5fdb6a27190f7efaee9f7fbb2988965c158749067c35338e799b038892d81`。
- 逐文件清单：`results/mhe_mpc_freeze_j1_20261104/src_hashes.json`。
- 之后若 src 有改动，需要证明冻结配置下的行为不变（回归逐点相同），或者重新申请冻结。

## 6. 后续（各自需单独批准）

1. 先修 RL 价值网络（Critic），再以冻结的 MPG 为老师重训 RL。
2. 是否改用新的默认求解器，并在新求解器下重新确认。
