# 项目交接导航与 7 月快照

2026-12-02 更新。接手当前项目请从[项目继续工作提示词](PROJECT_CONTINUATION_PROMPT.md)进入。三种定版独立控制器的全场景复验、MHE-MPC 与 RL 三拍误差加权的全程试验，以及提前交接的逐掉头复验，分别列在[当前进度表](CURRENT_STATUS.md)中。控制版本和结果边界见[项目总览](PROJECT_OVERVIEW.md)。

下面保留 2026-07-27 交接原文。其中的待办事项、文件位置和“首次回复要求”均对应当时工程。

<details>
<summary>2026-07-27 工程交接快照</summary>

## 0. 项目位置与首先读取

工作目录：`E:\Matlabpro\Paper\MHE+MPC+RL\00_一致性共识_保留\fresh_path_following`
所有 MATLAB 命令从该目录运行并加载 `src/`。

**开工前按顺序完整读取（这是唯一权威）：**
1. `docs/PROJECT_CONTRACT.md`（LOCKED 权威，冲突以它为准）
2. `docs/THEORY_GATES.md`（G00–G12B 门与确认记录）
3. `docs/PROJECT_PLAN.md`
4. `docs/PROGRESS.md`
5. `docs/EXPERIMENT_MATRIX.md`

**忽略**根目录 `PROJECT_AGENT_HANDOFF_PROMPT.md` 和 `PLAN.md`/`project/`/`论文/`——那是**旧项目**，本次重构零引用。

## 1. 研究目标

在**模型失配 + 外界扰动**下，端到端对比两套完整闭环控制栈的路径跟踪性能：
- **Fixed-MPC**：同步测量反馈 + 冻结名义 θ；
- **MHE-ANMPC**：同一 ANMPC 核心 + MHE 在线状态重构与因果参数更新。

正式矩阵为 2×2：`{Fixed, MHE} × {Plant-Known, Plant-Unknown}`。主结论是**整栈对整栈**，不得把全部收益归于参数自适应；用 A/B/C 消融分解：A(Fixed θ+同步测量)→B(Fixed θ+MHE 状态)→C(MHE 状态+在线 θ)，A→B=状态重构增益、B→C=参数适应增益。

## 2. 硬性契约（不可变，违反必须先改实现不改理论）

- **旧项目零引用**：不复制旧代码/参数/结果；新目录 `fresh_path_following/`。
- **两个物理实现完全独立的 Plant**：`Plant-Known`（手写透明平面双轨四轮，18 状态）与 `Plant-Unknown`（独立 VDB Passenger Vehicle 14DOF，`PassVeh14DOF.sltx`，重构为后轮转向同一标称车）。**不共享**动力学/轮胎/执行器/状态积分/传感器代码；只共享接口/坐标/单位/参考路径/场景/分析程序。
- **共享 controller_core**：Fixed 与 MHE 必须共用同一 ANMPC（目标/权重/时域/约束/求解器），唯一差别是反馈状态与 θ 来源。
- **侧偏刚度负号**：`Cα=∂Fy/∂α|0<0`，Fiala 内 `K=−Cα>0`；描述失配用幅值比 `ρ=|Cα,Plant|/|Cα,Ctrl|`。
- **MHE 估计对象**：仅可辨识的集总 `θ=[Cf/m, Cr/m, lf·Cf/Iz, lr·Cr/Iz]`（有界、保持仿射、不用指数重参数化）+ 强正则化 nuisance 扰动 `d_y,d_r`（**不前馈**给控制，仅防外扰污染 θ）；激励/FIM 门控，激励不足冻结对应 θ 方向。
- **每个正式模块先确认理论，再实现代码**（见 §7）。不得用 smoke 指标当性能结论。

## 3. 坐标与符号约定（G01 已锁定）

车体系原点在质心，x 前 y 左 z 上；ψ/r/κ **向左为正**；正车轮转角轮面朝 +y。**后轮转向：`δr>0` ⇒ 车右转**（低速 `r≈−vx·tanδr/L`）。`α=atan2(V_y,V_x)`。SI + rad。

## 4. 当前状态

### Plant-Known —— **已完成（G01–G04，作用域受限 VERIFIED）**
- 18 状态 Level-2 S-Function：`src/plant_known_18state_sfun.m`（含失效锁存 DWork）；质量律单一真相源 `src/pfcs_mass_properties.m`（平行轴现算）；参数入口 `init_pfcs18_params.m`。
- 只读审计全过、`checkcode` 0：`run_g01_sign_audit`(6/6)、`run_g02_equation_audit`(4/4)、`run_g03_dynamics_audit`(5/5)、`run_plant18_validation`(S00–S04)。
- **实测/已验证**：几何、质量/CG、轮径、驱动、执行器（见 §5）。
- **仍 `UNVALIDATED`**：轮胎整组（Cα、p、Cκ、σ、μ、cRr、轮惯量）、`λf`、`Iz_ch`（车体箱体估算）、速度环 `Kp/Ki`。用户已接受此口径（1–2 m/s 下轮胎影响小、不可观），**不追加车辆动态数据**；不得整体宣称"高保真轮胎"。正式冻结留 G12A。

### 其余模块
- **Plant-Unknown**：`DRAFT`（VDB 14DOF 路线已锁定，未实现）。
- **Reference**：G06 已 `VERIFIED`；割台控制点、最近点/Frenet 误差、路径库和曲率预瞄已实现并接入 G08。
- **Sensor**：G07 语义已 `VERIFIED`；正式 S-Function、噪声/时延/量化/同步使能门已接入 G08，Plant-Known 闭环 Truth 隔离通过。
- **Controller**：G08 动态 6 状态共享核心已 `VERIFIED`。Np=Nc=25、逐拍 16°/s、LTV↔NL 切换、完整 200 行 active-set profile、共享可行 warm start 和 fail-loud fallback 均通过 CV1–CV5；1104/1104 求解成功，最大迭代 84、控制步最大 58.91 ms。权重仍 `PROPOSED_INITIAL`。
- **MHE / ANMPC**：未开始。

## 5. 已落盘的真实参数（用户 2025 玉米收获/沃得试验，`parameter_status=PARTIALLY_VALIDATED`）

- 几何：`L=2.95, tf=2.28, tr=2.08, 车宽=2.50 m`。
- 质量/CG（后轴为 x=0）：`m_ch=7800 kg, x_ch=1.40, h_ch=1.70`；满载 `m_g,max=2300 kg, loadX=2.10, loadH=2.10`（→ 空载 `lr=1.40/lf=1.55`，满载 CG 前移 ~0.16 m、总质量 10100 kg）。
- 轮径**半径**：前 `0.60`、后 `0.35 m`。
- 驱动：前轴**单电机带两前轮**，`±(380/350 N·m)×40:1 = +15200/−14000 N·m`（轮端）。
- **执行器（实测辨识 `run_g04_actuator_id`；2026-07-25 勘误）**：`ωn=2.671 rad/s(0.43 Hz)、ζ=0.503、δ̇max=16°/s（辨识 16.7）、虚拟轮物理限 δmax=33°、G08 命令限 32°、拟合 RMSE=3.33°`。真机执行器**慢且欠阻尼**——对 G08 控制器设计影响大。试验 ±31° 是当次试验命令饱和；左后轮真实角实测达 ±36.3°（内轮>虚拟轮）。
- 装载 **7 kg/m**（`ṁ=7·vx`，作业里程正比）；正式按里程逐场景在 G11 生成，init 里的调度只是 smoke 默认。

## 6. 剩余 Gate 与推荐下一步

依赖：`G06+G07 → G08`；`G08+G09 → G10`；G05 可与之并行；`G04+G05+G06+G10 → G11 → G12A → 正式实验`。

**推荐下一步（先出理论待用户确认）：**
- **优先 G09 MHE**：可辨识性分析 → 窗口/到达代价/正则化 → 对接 G07 因果历史接口；不得绕过 `multirateAllowed`。
- **并行 G05 Plant-Unknown**：VDB 14DOF 后轮转向重构 + 独立开环验收；闭环留 G12A 后一次性盲测。

## 7. 工作流程（每个 Gate 严格照做）

1. 提交**理论推导**（完整方程/符号/接口/参数来源/有效域/待确认项）；
2. 用户**明确确认**（含所需数值）；
3. 实现正式代码；
4. 写**只读审计脚本**（预期在跑之前先声明，避免倒着写理论），实测对照，`pass` 明确；
5. `checkcode` = 0；**回归**跑全部已通过审计（G01/G02/G03/plant18…）确保未破坏；
6. 更新 `THEORY_GATES.md`（状态+证据+确认记录）与 `PROGRESS.md`。
- 命名沿用文档既有术语，不自造控制器代号；参数无实测标 `UNVALIDATED`；不改环境/权重/验收来凑结果，退化结果如实保留。

## 8. 首次回复要求

读完 §0 五份文档后，先向用户复述：
1. 你理解的两种控制器唯一区别与 A/B/C 消融口径；
2. Plant-Known 当前"作用域受限 VERIFIED"的含义（什么已验证、什么 UNVALIDATED）；
3. 你建议从哪个 Gate 开始（G06/G08/G05）及理由；
4. 该 Gate 需要用户先确认的问题。
未确认前不写正式代码、不跑正式矩阵、不改冻结项。

</details>
