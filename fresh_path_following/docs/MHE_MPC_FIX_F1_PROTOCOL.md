# F1 协议：MHE 执行器辨识的拟合误差上限（修正 K3 反向超调）

**依据**：用户 2026-11-04 批准 F1（“批准 F1”）。批准的工作包要点：

> 全参数辨识结果拟合误差超过 0.5° 就不用，沿用上一组参数（现有上限 1.0°，只改这一个分支）。改 `src/mhe_actuator_identify.m`（默认关闭，约 8 行）与 `src/fixed_mpc_scenario_runner.m`（开关 `actuator_identification_max_fit_rms_deg`，只在 MHE-MPC 打开辨识时接受，约 15 行）。待冻结配置 = C1 的 MP5H/MPG + 0.5° 上限 + E1 重解开关。先只读扫描 C1 全部 140 条 MHE 运行，找出被接受的更新拟合误差超过 0.5° 的“受影响”运行（超过 15 条即停下重新申请）；改 src；回归 2 条（一条不受影响的 MP5H、一条 MPG，都开新开关）须与 C1 逐点相同；重跑全部受影响运行（必含 `mp5h_k3_s16`）；按 C1 冻结判据评估（不放宽，重解拍按现有指标算求解失败）；全过则写 `docs/MHE_MPC_FREEZE.md`。MATLAB ≤ 60 分钟、单条 600 s、不重跑。不动 Plant、F/FG、默认值、权重与其他辨识参数，不训练，不推进正式验证门。

**所属**：MHE 自适应控制系统／核心系统补齐。`conclusion_allowed=false`。

## 1. src 改动

### 1.1 `src/mhe_actuator_identify.m`

`configure` 读取可选的 `nominal.maxFullFitRms`，存为 `cfg.maxFullFitRms`。

`burst_hybrid` 的全参数分支（指令速率 RMS ≥ 6°/s 时的完整拟合）原来的接受条件是 `ok`（含拟合误差 ≤ 1.0°）。字段存在时改为：

```
ok && fitRms <= cfg.maxFullFitRms
```

- 不满足时不更新参数，与原来 `ok=false` 的处理相同；`s.fitRms` 照原样记录本次拟合误差。
- 字段不存在时代码路径不变。
- 其他分支（`burst_robust` 候选、静态 offset 等）不变。

### 1.2 `src/fixed_mpc_scenario_runner.m`

新增 shadow 选项 `actuator_identification_max_fit_rms_deg`（标量，0 < 值 ≤ 1.0）：

- 只在 enabled M4 MHE_MPC、`actuator_identification=true`、`actuator_identification_gate="burst_hybrid"` 时接受；
- 换算为弧度后作为 `identificationNominal.maxFullFitRms` 传入。

改动前副本保存在 `tests/mhe_mpc_fix_f1/source_before/`。

## 2. 受影响运行的判定（第 1 步，改 src 之前）

读取 C1 每条 MHE 运行（`mp5h_*`、`mpg_*`，共 140 条）的执行器辨识日志：

- 某一拍更新计数增加，且该拍记录的拟合误差 > 0.5°，则该运行“受影响”。这是保守判定，静态和 robust 分支的发布也计入。
- 不受影响的运行：所有被接受的全参数拟合误差都 ≤ 0.5°，新上限不会改变任何一次决定；加上重解只在求解失败时起作用（C1 中除 `mp5h_k3_s16` 外没有失败），所以结果必然逐点不变，不重跑。
- 受影响运行多于 15 条：停止，报告扫描结果，重新申请。

## 3. 步骤与停止规则

按顺序执行，任一步不通过即停止，不重跑仿真。

| 步骤 | 内容 | 通过条件 |
|---|---|---|
| 0 JVM | 检查 MATLAB Java 运行环境 | 同 D2 |
| 1 扫描 | 按第 2 节判定受影响运行 | 跑完，且受影响 ≤ 15 条 |
| 2 改 src | 按第 1 节 | 只改两个文件 |
| 3 回归 | 从不受影响的运行中，取 `mp5h_k4_s16` 与 `mpg_k3_s01`（若受影响，则按名称顺序取第一条不受影响的同臂运行）；加 `actuator_identification_max_fit_rms_deg=0.5` 与 `mpc_rate_soft_retry=true` | 五组记录与 C1 最大差 ≤ 1e-9，且重解 0 次 |
| 4 重跑 | 全部受影响运行，同样加两个开关 | 跑完并完成与 C1 相同的分析 |
| 5 判据 | 用重跑结果替换 C1 中的对应记录，按 C1 第 4 节评估 | 见第 4 节 |

声明来源：各运行的 C1 `predeclared.mat`，场景取 `c1_scenes`，必须与声明中的场景行一致。

五组记录：truth、controller（不含耗时列 8 14 15 16 19 20 21 24）、applied、MHE estimate、MHE actuator。

预算：MATLAB 账本 ≤ 3600 s，单条 ≤ 600 s，每条单独进程，`caffeinate` 下运行。剩余预算不足 600 s 时不再启动新运行。

## 4. 冻结判据（沿用 C1，不放宽）

1. C1 的 2 条回归通过，本次 2 条回归通过；
2. 280 条全部 SUCCESS，fault、fallback、转角与转角速率违反均为 0，按 C1 `c1_metrics.py` 的同一规则；重解拍的硬约束退出标志 ≠ 1，按现有指标计为求解失败；
3. MPG 相对 MP5H，K0–K4 每一级都 ≤ 0。

**通过后**，写 `docs/MHE_MPC_FREEZE.md`，冻结：

- MP5H 的全部控制器运行选项；
- `actuator_identification_max_fit_rms_deg = 0.5`；
- `mpc_rate_soft_retry = true`；
- 车速 ≤ 1.25 m/s 时恒定 g = 2；
- 当时 `src` 全部文件的哈希。

冻结不修改 `src` 默认值，不推进正式验证门。诊断选项 `mpc_actuator_hold`、`capture_qp_snapshots` 不属于冻结配置。

**未通过**：不冻结，只报告。

## 5. 只报告、不作判据

- 受影响运行相对 C1 的峰值与三类误差（起步、直线、弯道）；
- 被新上限拒绝的更新次数；
- MHE-MPC 相对固定 MPC 的各级变化，并与 C1 对照。

## 6. 预先披露

- 0.5° 是看过 `mp5h_k3_s16`（K3 失准更新 0.63–1.00°，K2/K4 ≤ 0.28°）后定的。
- 不受影响运行的“逐点不变”依据第 2 节的代码路径论证与 2 条回归。
- 转向在曲率过零处停顿的原因不在本包范围内。
