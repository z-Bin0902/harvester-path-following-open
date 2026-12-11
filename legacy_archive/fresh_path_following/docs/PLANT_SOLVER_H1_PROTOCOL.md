# H1 协议：换求解器重跑 `mp5h_k3_s16` 与 `f_k3_s16`

**依据**：用户 2026-11-04 批准 H1（“好，那你直接换求解器重新跑”）。用户同意在 runner 中加诊断用的求解器开关；Plant 方程和参数不变。批准的工作包要点：

> 在 `src/fixed_mpc_scenario_runner.m` 加默认关闭的诊断开关指定求解器设置（约 15 行）。回归：`f_k3_s16` 不开开关，须与 C1 逐点相同。`mp5h_k3_s16` 与 `f_k3_s16` 各跑两种设置：ode15s 最大步长 1 ms；ode45 同容差。报告有无卡顿（G1 方法）、峰值与三类误差、同求解器下 MHE-MPC 与固定 MPC 的对比。MATLAB ≤ 30 分钟、单条 600 s、不重跑。不修正控制器、不冻结、不改默认值、不动 Plant 方程或参数、不训练。

**所属**：MHE 自适应控制系统／核心系统补齐（冻结前诊断）。`conclusion_allowed=false`。

## 1. src 改动

`src/fixed_mpc_scenario_runner.m` 新增 shadow 选项 `plant_solver = struct('solver',"ode15s"|"ode45",'max_step_s',值)`：

- `0 < max_step_s ≤ 0.01`；
- 任何控制器臂都可用；
- 只在本次仿真的 `Simulink.SimulationInput` 上覆盖 `Solver` 与 `MaxStep`，RelTol 1e-6、AbsTol 1e-8 不变，并在 `meta.harness` 中如实记录；
- 不提供该字段时行为不变；
- Plant 文件、参数与方程不变。

改动前副本保存在 `tests/plant_solver_h1/source_before/`。

## 2. 运行

声明来源：C1 各运行的 `predeclared.mat`，场景取 `c1_scenes`，必须与声明中的场景行一致。控制器设置与 C1 完全相同，不加 E1 或 F1 的开关。

| 运行 | 案例 | 求解器 | 最大步长 | 通过条件 |
|---|---|---|---|---|
| `reg` | `f_k3_s16` | 不加开关（ode15s） | 0.01 s | 五组记录与 C1 最大差 ≤ 1e-9 |
| `mp5h_ode15s_1ms` | `mp5h_k3_s16` | ode15s | 0.001 s | 跑完 |
| `f_ode15s_1ms` | `f_k3_s16` | ode15s | 0.001 s | 跑完 |
| `mp5h_ode45` | `mp5h_k3_s16` | ode45 | 0.01 s | 跑完 |
| `f_ode45` | `f_k3_s16` | ode45 | 0.01 s | 跑完 |

- 五组记录：固定 MPC 臂比较 truth、applied 与控制器 e_y（同 C1 回归）。
- 停止规则：`reg` 不相同即停止。其余运行失败或超时如实记录，继续下一条，不重跑。
- 预算：MATLAB 账本 ≤ 1800 s，单条 ≤ 600 s，`caffeinate` 下运行。

## 3. 卡顿判定与报告（只报告）

- **转向方程残差**：在整条运行上计算记录的 Δδ̇/Δt 与 Plant 转向方程 δ̈ = wn²(z_h − δ) − 2ζwn·δ̇（含限速规则）之差。
  - 残差 > 50°/s² 的连续片段计为一次“偏离”；
  - 报告偏离的次数、最大残差及其时刻，以及 47.0–48.0 s 内的最低转速。
  - 参数取 `init_pfcs18_params().plant`，同 G1。
- **误差**：报告峰值、全程 RMS、三类误差（起步、直线、弯道，窗口同 C1），以及 C1 安全判据各项（结果、fault、fallback、违反）。
- **对比**：同一求解器下 MHE-MPC 与固定 MPC 对比，并与 C1（ode15s、0.01 s）对照。

## 4. 预先披露

- 只换求解器，不能证明哪种设置“正确”；结果只说明卡顿是否随积分方式变化，以及卡顿消失后两种控制器的表现。
- 只跑一个场景。
