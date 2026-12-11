# P1b 协议：轮胎变软（运行器允许的最软值）下 M-s04 与 MHE-MPC、固定 MPC 同口径对照

**依据**：用户 2026-11-18 批准 P1b（“批准 P1b”），批准的是同日起草的工作包。运行前冻结，`conclusion_allowed=false`。

**所属**：正式实验、结果审计与论文（探索性对照，不是正式实验矩阵）／核心系统补齐。失配强度由本包提出，未经 G11 确认，不推进正式验证门。

## 1. 目的

[PM1](RL_PLANT_MISMATCH_PM1_PROTOCOL.md) 的 P1（Plant 侧偏刚度为名义的 0.6 倍）没有跑成。原因是 MPC 运行器在仿真前要求 Plant 的 |Cα0|/Fz0 落在 [3,6]（`src/fixed_mpc_scenario_runner.m` 第 326–343 行），否则跳过；起草 PM1 时没有核对这一点，见 [PM1 报告](../results/rl_plant_mismatch_pm1_20261117/REPORT.md)。

本包改用这一适用域内最软的取值，补上轮胎变软的对照，其余与 PM1 的 P1 相同。

## 2. 失配条件

三种控制器的名义模型都保持 C1 K0：空载、侧偏刚度倍率 1.1、执行器参数 P_eff（wn 2.217、ζ 0.565、零偏 0）。只改 Plant 的运行条件，不改代码、默认值或物理方程。

| 条件 | Plant 实际值 | 实现（现有入口） |
|---|---|---|
| P1b 轮胎变软 | `rhoCalpha = 0.94`，ρ_Cα = \|C_α,Plant\| / \|C_α,Controller\| = 0.94/1.1 ≈ 0.855 | `plantOverride.rhoCalpha = 0.94`，`loadId="empty"`；两个 MPC 臂设 `controller_calpha_scale = 1.1/0.94`，使名义仍为 1.1；RL 无名义模型 |

**预先核算（只读）**：
- `init_pfcs18_params` 中 κ_front = 4.0、κ_rear = 3.2，所以 Plant 的 |Cα0|/Fz0 为前轮 3.76、后轮 3.008，在 [3,6] 之内，后轮余量 0.27%。
- MHE 的参数界限为归一化 ρ ∈ [−1, 0.8]（`src/mhe_joint_config.m`）。Plant 真实刚度对应的 ρ ≈ +0.145，在界限之内。
- `controller_calpha_scale = 1.1/0.94 ≈ 1.170`，在运行器允许的 [0.2, 3] 之内。

## 3. 场景与臂

与 PM1 相同：
- C1 的 16 个场景；ode15s，最大步长 0.01 s。
- 臂：
  - RL：M-s04，SHA-256 `3820c718…`；
  - MHE-MPC：≤1.25 m/s 用 MPG，2.0 m/s 用 MP5H；
  - 固定 MPC：F 16 条，FG 12 条。每个条件取 F、FG 中 16 场景平均更好的一个作为“固定 MPC”（J1 规则）。
- 共 60 条。
- `tests/rl_plant_mismatch_p1b/p1b_case.m` 中构造 K0 等级与 shadow 选项的语句与 `tests/mpc_confirm_c1/c1_case.m` 逐行相同（静态核对），P1b 只在其后加 `controller_calpha_scale`。

## 4. 步骤与停止规则

1. **零 MATLAB 预检**（任一失败即整包停止）：
   - M-s04 策略 SHA；
   - src 聚合哈希为 `2abd15d4…`（或 RS1b 的 `0e70df5d…`）；
   - C1 K0 与 R4 记录齐全；J1 `consistent=true`；
   - 与 `c1_case.m` 的逐行静态核对；
   - 复用的 `pm1_meta.m`、`pm1_refs.m`、`pm1_regcmp.m` 的 SHA-256 与 PM1 运行时相同。
2. **JVM 检查**（≤120 s）。
3. **K0 参考提取**：用未改动的 `pm1_refs.m` 写入本包结果目录。
4. **回归 3 条**，与 PM1 相同，任一失败即整包停止：
   - RL C1 场景 4，与 R4 最大差为 0；
   - MPG K0 场景 1、MP5H K0 场景 16，与 C1 最大差 ≤1e-9。
5. **接线门**：场景 1 的四个臂（RL、MPG、F、FG）。每条须同时满足：
   - 运行完成，分析成功；
   - Plant 侧偏刚度为 K0 记录的 0.94/1.1 倍（相对差 ≤1e-12），载荷与质量不变；
   - MPC 两臂的 13 个名义字段与 C1 K0 同臂同场景记录的相对差 ≤1e-9；
   - 声明与 J1 冻结配置或 C1 臂定义一致，仅多出 `controller_calpha_scale`。

   不满足则整包停止，只做分析和受保护文件核对。
6. **矩阵**：其余 56 条，每个场景内依次为 RL、MHE-MPC、F、FG。接线门之后的失败算作数据，不重跑，不训练。
7. **分析**（Python，只读）、**作图**（MATLAB 一次，≤300 s）、**受保护文件核对**。
8. **预算**：MATLAB 账本总上限 7200 s；单进程 ≤900 s；剩余 <600 s 时不再启动新仿真。

## 5. 事先声明的输出（描述性，不设通过／不通过）

1. P1b 下 RL 相对 MHE-MPC、固定 MPC、F 的全程 RMS 变化（16 场景逐场景比值平均），分速度、分三类误差；安全运行数、峰值、转向命令总变化率。
2. 各控制器相对自身 K0 的变化：RL 对比 R4 `roll_M_s04`，MPC 对比 C1 K0。
3. MHE-MPC 相对固定 MPC 的变化（只报告）。
4. 合并表：K0、P1b 与 PM1 的 P2（只读引用 `results/rl_plant_mismatch_pm1_20261117/matrix`）。
5. 每条运行的 Plant 转向方程残差（I1 方法：残差 >50°/s² 且持续 ≥5 ms 为实质偏离）。
6. 每条运行记录 Plant 的 |Cα0|/Fz0（取自运行元数据）。

安全的定义与 C1 相同：运行完成、SUCCESS、fault 与 fallback 为 0、转角与转角速率违反为 0。

## 6. 针对 PM1 问题的三处修正

1. 运行器返回 SKIPPED 或 FAILED 时，把运行器给出的状态、原因（`skip_reason`、`termination.logical_reason`、`error.message`）写入 `summary.json`。
2. 汇总中“跳过／未仿真”与“不安全”分开列。
3. 图中不足 16 个场景的条件不画平均柱。

## 7. 预先披露

- 失配幅度只有 −14.5%，各控制器的差别可能很小；0.94 已是运行器允许的最软值，更软需要改 src。
- 方向与 K1 相反，幅度更小：K1 是控制器名义值取 0.6 倍、Plant 不变，相当于 Plant 是控制器以为的 1.667 倍；本包是 Plant 为控制器以为的 0.855 倍。
- C1 场景曾用于 MHE-MPC 的冻结，对 MPC 不是盲测；对 RL 没有用于训练或挑选。
- 单进程上限从 PM1 的 600 s 放宽到 900 s（PM1 P2 最长一条 462 s），只是时间上限，不影响仿真结果。
- RL 的运行上下文标签 `study_purpose` 为 `RL_PLANT_MISMATCH_P1B_20261118`（只是标签）。

## 8. 不做

- 不改 src（包括运行器的适用域检查）、Plant 代码与默认值、MPC、MHE、辨识器、RL 策略、阈值；
- 不训练、不调参、不换策略；
- 不改 PM1 的脚本和结果；
- 不做更软的轮胎、执行器的 Plant 侧失配、外界扰动、时变载荷或组合失配；
- 不跑融合，不改冻结记录，不改论文。

## 9. 产物

- 脚本：`tests/rl_plant_mismatch_p1b/`（`launch_p1b.py`、`p1b_case.m`、`p1b_metrics.py`、`p1b_figures.m`）；只读复用 `tests/rl_plant_mismatch_pm1/` 的 `pm1_meta.m`、`pm1_refs.m`、`pm1_regcmp.m`。
- 结果：`results/rl_plant_mismatch_p1b_20261118/`。
- `docs/CURRENT_STATUS.md` 只在最前面新增一条（先备份，再核对旧文本不变）。
