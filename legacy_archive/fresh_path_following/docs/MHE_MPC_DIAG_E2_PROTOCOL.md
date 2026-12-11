# E2 协议：诊断 2.0 m/s 双 Ω、K3 下 MHE-MPC 的反向超调

**依据**：用户 2026-11-04 批准 E2（“批准 E2”）。批准的工作包要点：

> 第一部分只读：用 MATLAB 读 C1 的 `mp5h_k2/k3/k4_s16`、`f_k3_s16`、D2 快照与 E1 目标运行，分析辨识参数随时间变化及更新窗口是否含速率饱和、MPC 13 步预测与真值、MHE 状态估计与真值、MHE-MPC 与固定 MPC 的指令差别。第二部分 3 条新仿真：src 加默认关闭的诊断开关 `mpc_actuator_hold`（`src/anmpc_sfun.m` 约 15 行、`src/fixed_mpc_scenario_runner.m` 约 15 行，只在 MHE-MPC 下接受），时间段内 MPC 沿用起点的辨识值，MHE 辨识照常；以 E1 目标运行为基准（开重解，峰值 75.9 cm）：回归（同设置不加新开关，须与 E1 逐点相同）、46–62 s 只固定 wn、同段固定 wn/zeta/offset。判读按 36 cm 峰值差距：消除 ⅔ 以上为主因，不到 ⅓ 不是主因，其间为部分原因。MATLAB ≤ 20 分钟、单条 600 s、不重跑。不修正、不冻结、不改辨识算法/参数/权重/默认值，不动 Plant、F/FG，不训练。

**所属**：MHE 自适应控制系统／核心系统补齐（冻结前诊断）。`conclusion_allowed=false`。

## 1. 第一部分：只读分析（不仿真，src 改动之前完成）

数据：

- C1：`mp5h_k2_s16`、`mp5h_k3_s16`、`mp5h_k4_s16`、`f_k3_s16`；
- D2 `run_on/snapshots.mat`（与 C1 的 `mp5h_k3_s16` 逐点相同，664 拍）；
- E1 `target`。

| 项 | 内容 |
|---|---|
| a 辨识 | K2/K3/K4 三条中 wn、zeta、offset 随时间的变化；40–64 s 每次更新的时刻、数值、窗口长度，以及窗口内真实转速 \|δ̇\| ≥ 15.9°/s 的样本比例 |
| b 预测 | 44–56 s 每个正常求解的拍，由快照重建 13 步预测 `X = c0 + Gu·U`，第 1、5、13 步的预测转角与 e_y 对比该时刻的真值 |
| c 估计 | 40–64 s MHE 估计的 e_y、e_psi、vy、r 与真值之差（K2/K3/K4） |
| d 指令 | 反向期间 MHE-MPC（C1 K3）与固定 MPC（`f_k3_s16`）的转向指令 |

真值只用于分析。分析脚本出错时可修正后重做（只读、不仿真），在报告中披露。

## 2. src 改动（第二部分之前）

新增默认关闭的 shadow 选项 `mpc_actuator_hold = struct('t_start',s,'t_end',s,'fields',"wn"|"all")`：

- 只在 enabled M4 MHE_MPC、`mpc_actuator_model="second"`、`mpc_actuator_source="mhe"` 时接受；
- `src/fixed_mpc_scenario_runner.m`：校验后设 `anmpcCfg.actuatorHold`；
- `src/anmpc_sfun.m`：在 `t_start ≤ t < t_end` 的拍，MPC 使用的执行器参数取上一拍已提交的值（`fields="wn"` 只取 wn，`"all"` 取 wn、zeta、offset），并作为本拍的提交值，所以整段保持起点前一拍（`t_start − 0.2 s`）的值；
- MHE 的辨识及其输出不受影响；
- 字段不存在时代码路径不变。

改动前副本保存在 `tests/mhe_mpc_diag_e2/source_before/`。

## 3. 第二部分：3 条新仿真

声明来源：C1 的 `mp5h_k3_s16/predeclared.mat`，加 `mpc_rate_soft_retry=true`（与 E1 目标运行相同）。基准为 E1 `target`。

| 运行 | 新增 shadow 字段 | 通过条件 |
|---|---|---|
| `reg` | 无 | 五组记录与 E1 `target` 最大差 ≤ 1e-9 |
| `hold_wn` | `mpc_actuator_hold = (46.0, 62.0, "wn")` | 跑完；46.0 s 以前的控制器记录与 `reg` 相同 |
| `hold_all` | `mpc_actuator_hold = (46.0, 62.0, "all")` | 同上 |

五组记录：truth、controller（不含耗时列 8 14 15 16 19 20 21 24）、applied、MHE estimate、MHE actuator。

**停止规则**：JVM 检查失败、第一部分分析失败（修正后重做仍失败）、`reg` 不相同，任一发生即停止，不重跑仿真。

**预算**：MATLAB 账本 ≤ 1200 s，单条 ≤ 600 s，`caffeinate` 下运行。

## 4. 判读（事先声明，只作诊断）

- 差距：G = 基准峰值 − 固定 MPC 峰值（75.9 − 40.2 ≈ 35.7 cm）。
- 消除比例：r = (基准峰值 − 对照峰值) / G。

| r | 判读 |
|---|---|
| r ≥ ⅔ | 主因 |
| r ≤ ⅓ | 不是主因 |
| 其间 | 部分原因 |

- 主判读用 `hold_wn`，回答“MPC 用的 wn 偏低是不是超调原因”；`hold_all` 作补充。
- 同时报告全程 RMS、分段 RMS、峰值时刻、fallback 与重解次数。
- 判读不作为修正方案或冻结依据。

## 5. 预先披露

- 46–62 s 的时间段是看过 C1/E1 的 wn 曲线后选定的，属于事后选择的诊断窗口。
- MPC 实际使用的执行器参数不进日志。保持是否生效，靠“46.0 s 以前与 `reg` 相同、之后出现差异”间接核对。
- 只诊断这一条运行。
