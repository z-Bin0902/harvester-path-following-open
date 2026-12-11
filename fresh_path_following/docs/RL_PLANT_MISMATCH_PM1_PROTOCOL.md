# PM1 协议：Plant 侧失配下 M-s04 与 MHE-MPC、固定 MPC 同口径对照

**依据**：用户 2026-11-17 批准 PM1（“批准 PM1”），批准的是 2026-11-17 起草的工作包。运行前冻结，`conclusion_allowed=false`。

**所属**：正式实验、结果审计与论文（探索性对照，不是正式实验矩阵）／核心系统补齐。失配强度由本包提出，未经 G11 确认，不推进正式验证门。

## 1. 目的

C1 的 K1–K4 只改 MPC 内部的名义参数，Plant 不变；RL 没有内部模型，所以 K 等级对它不起作用。本包第一次让 **Plant 与训练时不同**，三种控制器面对同一个变化了的 Plant：

- RL：M-s04（SHA-256 `3820c718…`），在 K0 的 Plant 上用 MPG 老师的示范训练；
- MHE-MPC：J1 冻结配置；
- 固定 MPC：C1 的 F 和 FG。

## 2. 失配条件

三种控制器的名义模型都保持 C1 K0：空载、侧偏刚度倍率 1.1、执行器参数 P_eff（wn 2.217、ζ 0.565、零偏 0）。只改 Plant 的运行条件，不改代码、默认值或物理方程。

| 条件 | Plant 实际值 | 实现（现有入口） |
|---|---|---|
| P1 轮胎变软 | 侧偏刚度为名义的 0.6 倍：ρ_Cα = \|C_α,Plant\| / \|C_α,Controller\| = 0.6 | `plantOverride.rhoCalpha = 1.1×0.6`；两个 MPC 臂设 `controller_calpha_scale = 1/0.6`，使名义仍为 1.1；RL 无名义模型 |
| P2 满载 | 恒定载荷 2300 kg（`init_pfcs18_params` 记录的实测满粮质量） | `plant_fixed_parameter_mismatch(nominalPFCS,2300)`，`loadId="variant"`；`nominalPFCS` 按 `docs/MISMATCH_PLANTS.md` 准备（倍率 1.1，快照 SHA-256 `df5c341a…`） |

- P1 的强度与 K1 相同（0.6），方向相反：K1 是控制器以为轮胎偏软，P1 是 Plant 真的偏软。
- P2 中轮胎的有效侧偏刚度随垂向载荷按现有轮胎模型变化，这是 Plant 原有行为。

## 3. 场景与臂

- **场景**：C1 的 16 个场景（左弯、右弯、S 弯、双 Ω，各 0.8/1.0/1.25/2.0 m/s；起点 s = 2 m、ey −0.3 m、+5°）。ode15s，最大步长 0.01 s，与 RF1、J1 相同。
- **RL**：与 R4/RF1 相同的调用（`rl_td3_scenario_runner`，ORIGINAL 接口，墙钟参数 560 s，无探索），16 条。
- **MHE-MPC**：≤1.25 m/s 用 MPG，2.0 m/s 用 MP5H（冻结规则），16 条。
- **固定 MPC**：F 16 条；FG 12 条（2.0 m/s 时 FG 等同 F）。每个条件取 F、FG 中 16 场景全程 RMS 平均更好的一个作为“固定 MPC”（J1 规则）。
- **MPC 两臂的选项**：`tests/rl_plant_mismatch_pm1/pm1_case.m` 中构造 K0 等级与 shadow 选项的语句，与 `tests/mpc_confirm_c1/c1_case.m` 逐行相同（静态核对，去掉行首缩进后比较），P1 只在其后加 `controller_calpha_scale`。
- 每个条件 60 条，共 120 条。每条单独一个 MATLAB 进程，≤600 s。

## 4. 步骤与停止规则

1. **零 MATLAB 预检**（任一失败即整包停止）：
   - M-s04 策略文件 SHA-256；
   - src 聚合哈希为 `2abd15d4…`，或 RS1b 通过后记录的 `0e70df5d…`，其他值停止；
   - C1 K0（F、FG、MPG、MP5H）与 R4 `roll_M_s04` 的 16 个场景记录齐全，J1 `frozen_config.json` 存在且 `consistent=true`；
   - 上述 `pm1_case.m` 与 `c1_case.m` 的逐行静态核对。
2. **JVM 检查**（≤120 s）。
3. **K0 参考提取**（一个进程，≤600 s）：从 C1 K0 和 R4 记录中读出各臂各场景的 Plant 实际参数和控制器名义参数，供接线核对。
4. **回归 3 条**（任一失败即整包停止）：
   - RL：`r4_case` 重跑 C1 场景 4，`truth.csv`、`series.csv` 与 R4 记录最大差为 0；
   - MPG K0 场景 1、MP5H K0 场景 16：`c1_case` 重跑，`logs` 中 truth、controller（去掉计时列，与 C1 回归相同）、applied、MHE 估计、执行器辨识与 C1 记录最大差 ≤1e-9。
5. **接线门**：先跑 P1、P2 各自场景 1 的四个臂（RL、MPG、F、FG）。每条须同时满足：
   - 运行完成，分析成功；
   - Plant 确实按声明改变（`meta.plant_summary`，只在 Analysis 中读）：P1 侧偏刚度为 K0 记录的 0.6 倍（相对差 ≤1e-12）、载荷和质量不变；P2 载荷 2300 kg、质量比 K0 记录多 2300 kg、侧偏刚度不变；
   - MPC 两臂实际使用的名义参数（模型增益、质量、横摆惯量、轴距、侧偏刚度、MHE 初值 θ0 与几何、执行器名义参数）与 C1 K0 同臂同场景记录一致，相对差 ≤1e-9；
   - MPC 两臂的声明（shadow 选项与运行上下文）与 J1 冻结配置或 C1 臂定义一致，仅多出本条件声明的字段。

   某个条件不满足时，该条件停止，其余 56 条不跑；另一个条件照常。
6. **矩阵**：P1 其余 56 条，然后 P2 其余 56 条。每个场景内依次为 RL、MHE-MPC、F、FG。接线门之后的失败算作数据，继续运行。不重跑，不训练。
7. **分析**（Python，只读）、**作图**（MATLAB 一次，≤300 s）、**受保护文件核对**。
8. **预算**：MATLAB 账本总上限 14400 s（4 h）；剩余 <600 s 时不再启动新仿真。

## 5. 事先声明的输出（描述性，不设通过／不通过）

1. 每个条件下 RL 相对 MHE-MPC、固定 MPC 的全程 RMS 变化（16 场景逐场景比值平均），分速度、分三类误差（窗口定义与阶段 5H、C1 相同）；安全运行数、峰值、转向命令总变化率。
2. 每个控制器相对自己 K0 结果的变化：RL 对 R4 `roll_M_s04`，MPC 对 C1 K0（同臂同场景）。
3. 附带：Plant 侧失配下 MHE-MPC 相对固定 MPC 的变化（只报告）。
4. 每条运行都按 I1 的方法计算 Plant 转向方程残差（实质偏离：残差 >50°/s² 且持续 ≥5 ms），用于排除仿真数值问题；对不安全运行逐条列出。

安全的定义与 C1 相同：运行完成、SUCCESS、fault 与 fallback 为 0、转角与转角速率违反为 0。

## 6. 预先披露

- C1 场景曾用于 MHE-MPC 的冻结，对 MPC 不是盲测；对 RL 没有用于训练或挑选。
- MPC 和 MHE-MPC 此前从未在 Plant 侧失配下运行；FG、MPG 的调硬规则是在 K 失配下确定的。
- P2 的 RL 与 MPC 都用失配入口；该入口 2026-09-15 只做过 3 s 接口检查（旧 RL），本包第一次完整使用，由接线门把关。
- P1 中 MPC 的名义值按 (1.1×0.6)×(1/0.6) 计算，浮点上可能与 1.1 差一个最低位，在 1e-9 的容差内。
- RL 的运行上下文标签 `study_purpose` 为 `RL_PLANT_MISMATCH_PM1_20261117`（只是标签）；回归调用未修改的 `r4_case.m`、`c1_case.m`，沿用其原有标签。
- 满载或轮胎变软下各控制器都可能出现不安全运行，如实记为数据。

## 7. 不做

- 不改 src、Plant 代码与默认值、MPC、MHE、辨识器、RL 策略、阈值；
- 不训练、不调参、不换策略；
- 不做执行器 wn、ζ、零偏的 Plant 侧失配（RL 运行器只接受 `rhoCalpha`，需要改 src），不做外界扰动、时变载荷或组合失配；
- 不跑融合，不改已有脚本和结果，不改冻结记录，不改论文。

## 8. 产物

- 脚本：`tests/rl_plant_mismatch_pm1/`（`launch_pm1.py`、`pm1_case.m`、`pm1_meta.m`、`pm1_refs.m`、`pm1_regcmp.m`、`pm1_metrics.py`、`pm1_figures.m`）。
- 结果：`results/rl_plant_mismatch_pm1_20261117/`（授权、预检、账本、参考、回归、矩阵、分析、图、受保护核对、报告）。
- `docs/CURRENT_STATUS.md` 只在最前面新增一条（先备份，再核对旧文本不变）。
