# E1 协议：MHE-MPC 转速约束修正（硬约束失败后放开转速松弛重解）

**依据**：用户 2026-11-04 批准 E1（“批准 E1”）。批准的工作包要点：

> 只在硬约束二次规划失败（不可行或迭代上限）时，打开现有转速松弛变量（上限 0 → 不限，沿用线性惩罚 1e5）再解一次；正常求解的拍完全不变，指令增量 ≤ 3.2°/拍与 ±32° 仍为硬约束。改 `src/anmpc_qp.m`（默认关闭）与 `src/fixed_mpc_scenario_runner.m`（shadow 选项 `mpc_rate_soft_retry`，只在 MHE-MPC 下接受）；F/FG 的 `controller_qp` 不碰。先离线用 D2 的 4 个失败快照验证，再读 C1 确认其余 139 条 MHE 运行每拍正常求解；回归 `mpg_k3_s01`（开关关）与 `mp5h_k4_s16`（开关开），须与 C1 逐点相同；开关开重跑 `mp5h_k3_s16`（同时开快照）。MATLAB ≤ 30 分钟、单条 600 s、不重跑。沿用 C1 冻结判据不放宽；重解成功的拍不算 fallback、单独计数；判据全过则写 `docs/MHE_MPC_FREEZE.md`（不改 src 默认值）。不动 Plant、参数、权重、默认值、F/FG，不训练，不推进正式验证门。峰值只报告。

**所属**：MHE 自适应控制系统／核心系统补齐。`conclusion_allowed=false`。

## 1. src 改动（仅两处）

### 1.1 `src/anmpc_qp.m`

新增默认关闭的 `ccfg.rateSoftRetry`。字段不存在或为 false 时，代码路径与改动前完全相同，`sol` 也不新增字段。

为 true 时：

- 每拍在 `sol` 中记录 `rateSoftRetry` 结构；
- 只有当硬约束求解未被接受（`sol.success == false`，即 exitflag ≠ 1、迭代上限或解非有限）时，才重解一次：
  - `ub(Nc+2)`（转速松弛）由 0 改为 `inf`，其余 H、f、Aineq、bineq、lb、ub 不变；
  - 初值用同一规则 `anmpc_warm_start` 对放开后的上下界重算；
  - 求解设置不变；
  - 接受条件与原来相同：exitflag == 1、未到迭代上限、解有限。
- 重解被接受时，指令取自重解；`sol.exitflag` 与 `sol.iterations` 仍记录硬约束求解的值。因此日志第 7 列 ≤ 0、第 30 列 = 0 的拍就是“重解成功”的拍，不改日志格式。
- 重解也失败时，照旧进入原 fallback。

### 1.2 `src/fixed_mpc_scenario_runner.m`

新增 shadow 选项 `mpc_rate_soft_retry`（标量逻辑值），只在 enabled M4 MHE_MPC 下接受，为 true 时设 `anmpcCfg.rateSoftRetry = true`。不提供时行为不变。

改动前副本保存在 `tests/mhe_mpc_fix_e1/source_before/`。

## 2. 步骤与停止规则

按顺序执行，任一步不通过即停止，不重跑。

| 步骤 | 内容 | 通过条件 |
|---|---|---|
| 0 JVM | 检查 MATLAB Java 运行环境 | 版本与 SHA 自检同 D2 |
| 1 离线门（改 src 之前） | D2 `run_on/snapshots.mat` 中 exitflag ≤ 0 的 4 拍：按原样重解、再按 1.1 放开转速松弛重解 | 原样重解复现原退出标志；4 拍放开后全部 exitflag == 1 且迭代 < 200 |
| 2 C1 前提 | 读 C1 其余 139 条 MHE 运行（mp5h、mpg，除 `mp5h_k3_s16`）的控制器日志 | 每条每拍 fallbackCode == 0、fault == 0、迭代上限标志 == 0（即每个二次规划都被接受，重解不会触发） |
| 3 改 src | 按第 1 节 | 只改两个文件 |
| 4 `reg_off` | `mpg_k3_s01`，C1 声明原样 | 与 C1 五组记录最大差 ≤ 1e-9 |
| 5 `reg_on` | `mp5h_k4_s16`，C1 声明加 `mpc_rate_soft_retry=true` | 同上，且重解次数 0 |
| 6 `target` | `mp5h_k3_s16`，C1 声明加 `mpc_rate_soft_retry=true` 与 `capture_qp_snapshots=true` | 跑完并完成与 C1 相同的分析（`unified_analyze`，语义 D） |
| 7 分析 | 重解拍明细、与 C1 和固定 MPC 的对比图 | 跑完 |

五组记录：truth、controller（不含耗时列 8 14 15 16 19 20 21 24）、applied、MHE estimate、MHE actuator。

声明来源同 D2：读取 C1 的 `predeclared.mat`，场景取 `c1_scenes`，必须与声明中的场景行一致。

预算：MATLAB 账本 ≤ 1800 s，单条 ≤ 600 s，每步单独进程，不重跑；在 `caffeinate` 下运行。

## 3. 冻结判据（沿用 C1 第 4 节，不放宽）

用 `target` 的结果替换 C1 的 `mp5h_k3_s16`，其余 279 条沿用 C1 记录：

1. C1 的 2 条回归通过；本次 `reg_off`、`reg_on` 通过；
2. 280 条全部 SUCCESS，fault、fallback、转角与转角速率违反均为 0（按 C1 的 `c1_metrics.py` 同一规则）；
3. MPG 相对 MP5H 每级 ≤ 0。`mp5h_k3_s16` 在 2.0 m/s，按 C1 规则该场景项为 0，因此本项沿用 C1 结果。

**计数规则（事先声明）**：重解成功的拍，指令来自求解出的计划，不算 fallback；但单独计数，在报告中逐拍列出。若重解也失败，照旧算 fallback。

**通过后**，写 `docs/MHE_MPC_FREEZE.md`，冻结：

- MP5H 的全部控制器运行选项，加 `mpc_rate_soft_retry=true`；
- 车速 ≤ 1.25 m/s 时恒定 g = 2，更高车速不调硬；
- 当时 `src` 全部文件的哈希。

冻结不修改 `src` 默认值，不推进正式验证门。失配等级设置（`mpc_actuator_parameters`、`controller_calpha_scale`）属于实验条件，不属于冻结的控制器选项。

**未通过**：不冻结，只报告。

## 4. 只报告、不作判据

- `target` 的峰值、全程 RMS、前 10 s 与 15 s 后 RMS，对比 C1 的 MP5H（74.4 cm）与固定 MPC `f_k3_s16`（40.2 cm）。
- 重解拍：时刻、硬约束退出标志、重解退出标志与迭代、转速松弛量（°/s）、指令。
- 转向角、wn 随时间的对比图。

## 5. 预先披露

- 重解只保证二次规划有解，不保证误差下降。D1 显示 74 cm 误差主要在求解恢复之后形成。
- `target` 同时打开快照记录。D2 已证明快照记录不改变控制。
- 其余 139 条 MHE 运行“逐点不变”依据第 2 步的代码路径论证与 2 条回归，不全部重跑。
