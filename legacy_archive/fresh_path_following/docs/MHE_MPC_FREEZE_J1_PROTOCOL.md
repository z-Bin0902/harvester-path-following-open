# J1 协议：冻结 MHE-MPC（C1 的 MPG 配置）

**依据**：用户 2026-11-04 批准 J1（“批准 J1”），同时同意对 C1 判据 2 的处理：`mp5h_k3_s16` 记为“求解器数值个例”，以 H1 的 ode15s 最大步长 1 ms 结果（SUCCESS，ode45 结果相同）代替。

**所属**：MHE 自适应控制系统／核心系统补齐。`conclusion_allowed=false`。

## 1. 步骤

| 步骤 | 内容 | 通过条件 |
|---|---|---|
| 0 JVM | 同前 | 通过 |
| 1 提取配置 | 读 C1 全部 `mp5h_*`（80）与 `mpg_*`（60）的 `predeclared.mat` | 去掉失配等级字段（`mpc_actuator_parameters`、`controller_calpha_scale`）后，140 份 shadow 一致（MPG 只多 `mpc_weight_schedule`，且全部相同）；`run_context` 全部相同 |
| 2 回归 | 用当前 src 重跑 `mp5h_k4_s16`、`mpg_k3_s01`，C1 声明原样，不加任何新开关 | 五组记录（truth、controller 不含耗时列、applied、MHE estimate、MHE actuator）与 C1 最大差 ≤ 1e-9 |
| 3 判据 | 用 `c1_metrics.py` 的同一规则；`mp5h_k3_s16`（及其 MPG 2.0 m/s 别名）换成 H1 `mp5h_ode15s_1ms` | 回归通过；280/280 安全；MPG 相对 MP5H 每级 ≤ 0 |
| 4 冻结 | 以上全过才写 `docs/MHE_MPC_FREEZE.md` 与哈希清单 | — |

任一步不通过即停止，不冻结，不重跑。MATLAB ≤ 600 s，单条 ≤ 600 s。

## 2. 冻结内容

- C1 的 MP5H 全部控制器选项（第 1 步提取）；
- 车速 ≤ 1.25 m/s 时恒定 g = 2（`mpc_weight_schedule`），更高车速不调硬；
- C1 统一权重（`run_context`）；
- 冻结时 `src` 全部文件与 `init_pfcs18_params.m` 的哈希。

**不纳入**：

- `mpc_rate_soft_retry`、`actuator_identification_max_fit_rms_deg`；
- `capture_qp_snapshots`、`mpc_actuator_hold`、`plant_solver`；
- 失配等级字段。

评估所用求解器（ode15s，最大步长 0.01 s）与已知数值个例写入冻结记录。冻结不改 src 默认值，不改 Plant 或求解器默认值，不推进正式验证门，不训练。

## 3. 产物

- `results/mhe_mpc_freeze_j1_20261104/`：`frozen_config.json`、`criteria.json`、`src_hashes.json`、回归记录、报告；
- `docs/MHE_MPC_FREEZE.md`（通过时新建）；
- CURRENT_STATUS 顶部追加一条。
