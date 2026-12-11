# 四算法统一测试协议（A、D、冻结 RL、融合）

批准依据：2026-10-23 用户回复“批准执行四算法统一测试工作包：A、D、冻结 RL、融合，5 路径 × 3 速度 × 3 工况共 180 条加 3 条等价核对，总上限 5 小时、单条 900 秒、不重跑，不改生产代码，完成后审计、作图、写报告并更新 CURRENT_STATUS。”所属“MHE 自适应控制系统／核心系统补齐”。本协议在首次闭环仿真前冻结。

探索性统一测试，不是正式实验矩阵；理想同步测量、单一种子、确定性单次运行，`conclusion_allowed=false`，不推进正式验证门。

## 平台

统一使用 RL 与融合已验证的“矩阵平台”：`results/frozen_fusion_mhe_evidence_20261021/prepared.mat` 中的十二个封存场景与三类既有工况定义；侧偏刚度倍率 1.1、ode15s Plant、理想同步测量、种子 2026082501；起点 s=2 m、横向 +0.4 m、航向 0；gentle_tracking 权重；到达路径终点停止；控制器使用工况前的名义配置，真实载荷与外力只进入 Plant 与 Analysis。数值与上一包 S 弯平台（无 1.1 倍率）不可直接对照。

## 算法

| 代号 | 实现 | 说明 |
|---|---|---|
| A Fixed-MPC | `fixed_mpc_scenario_runner`，无 MHE | 原独立实现 |
| D MHE-MPC | `fixed_mpc_scenario_runner`，M4/MHE_MPC/JOINT_PAPER，`arrival_penalty_mode=joint`、`input_reconstruction=linear_measured`、`curvature_reconstruction=path_station`、`published_state=estimate` | 当前唯一有效 MHE-MPC 版本 |
| RL | `rl_td3_scenario_runner`，原 Actor `final_state.mat`（第 30 次更新，SHA256 d9358567…） | 独立控制，不读 MHE |
| 融合 | `fusion_shared_rl_scenario_runner('matrix_configuration',…,'FUSION')` + `tests/frozen_fusion_evidence/frozen_evidence_scenario`（FULL 反馈） | 冻结 Actor、融合 MPC、混合与 α 规则不变；仅在测试进程内存中给融合的 MHE 配置加入 D 的两项输入语义选项 |
| 等价核对 | 同融合，`MPC_ONLY_ABLATION`（α=0） | 只在空载场景 2（直线 1.25 m/s）、6（左弯 2.0 m/s）、12（双 Ω 2.0 m/s） |

生产 `src/`、Actor、Critic、融合规则、权重、默认配置零修改。

## 场景与工况

路径：直线 60 m、左弯 R5.2、右弯 R5.2、双 Ω（行长 60 m、行距 3 m、R5.2）四条封存场景，加 S 弯（R5.2、90° 弧、前直 20 m、中直 10 m、后直 20 m，与上一包相同）。速度 0.8／1.25／2.0 m/s。S 弯三个场景按矩阵既有规则新建：时长=路径长/速度+30 s，其余字段复制同速度左弯场景。

工况（均为既有定义）：

1. 空载基准：Plant 侧偏刚度倍率 1.1、空载。
2. 固定 1200 kg：`declarations{2}.variant`（总质量 9000 kg，无外力）。
3. 时变载荷 + 侧向外扰：载荷 1200 kg 起以 7×速度 kg/s 增至 2300 kg 后保持；名义行驶 15–17 m 升至 +1000 N、17–23 m 保持、23–25 m 回零，35–37 m 降至 −1000 N、37–43 m 保持、43–45 m 回零，作用高度 1 m。十二个封存场景直接使用 `declarations{4}.variants{n}`；S 弯用同一构造规则生成，预检须证明该规则逐项复现十二个封存变体。

规模：15 场景 × 3 工况 × 4 算法 = 180 条，加 3 条等价核对，共 183 条。顺序：工况 1→3，场景 1→15，每场景 RL→A→D→融合（等价场景再加零权重）。RL 先行，因融合分析沿用同场景 RL 记录的结构与限值（`restored_shared_rl_baseline_analysis('bridge')`）。

## 执行与预算

单次启动 `tests/unified_four_algorithm_20261023/launch_once.py`。总墙钟 18000 s（5 小时），含预检、183 条闭环及作图；每条闭环为全新 MATLAB 进程，单条上限 900 s。每条闭环只尝试一次，失败不重跑、不追加。

- 测试程序本身失败（MATLAB 异常、分析失败、记录缺失、超时）：立即停止全部后续闭环，保留现场。
- 控制效果失败（未到终点、Plant 无效、控制器故障、回退等）：记录为结果，继续。
- 零 Plant 预检与静态检查不产生轨迹；若因测试层代码错误失败，修正测试层代码后可再次执行，失败记录保留。闭环从不重试。

## 预检（不运行 Plant）

1. 生产函数从 `src/` 解析；冻结源码与受保护对象哈希登记。
2. 15 个场景路径校验通过；S 弯与上一包路径一致。
3. 时变载荷+外扰构造规则逐项复现 12 个封存变体（`isequaln`）。
4. 融合配置（含 Actor 哈希）由生产入口校验；融合 MHE 配置与独立 D 在矩阵平台的 MHE 配置逐字段比较并记录差异。
5. 原融合接口测试 `tests/fusionSharedRlInterfaceTest.m` 全部通过；沿用 10-21 做法，用封存日志对 `fusion_shared_rl_runtime` 与 `frozen_evidence_runtime` 做 80 拍回放，差值 ≤1e-9。
6. D 选项下 `mhe_joint_runtime` 初始化与打包长度正常。

## 指标

沿用 `restored_shared_rl_baseline_analysis('metrics')`：全程横向 RMSE、前 10 秒、进度 ≥15 m 段 RMSE、峰值、航向 RMSE、完成率与终止原因、故障／回退／命令及物理角度与速率约束违反、命令总变差；融合另记 α 与实际修正量。另计：横向 P95、按真实路程曲率分的直线/弯道 RMSE、工况 3 名义行驶 45–55 m 段 RMSE、D 与融合的 MHE 触边、最优性、非正退出与求解耗时。只有成功到终点的轨迹参与性能比较；失败不以截断误差冒充成功。逐场景报告，不以均值掩盖退化。

## 核验

- 等价核对：融合零权重 + D 与独立 D 的横向误差序列逐点差 ≤1e-9 判为等价。预先登记：10-21/10-20 证据中 B 版本下两者为独立实现，全程 RMSE 差 1e-9～2.0e-4 m，本判定预计不通过；如实报告差值，不在本包修改代码。
- 可重复性：A 与 RL 未改动，在十二个封存场景三种工况下与封存记录逐点比较（横向误差序列差 ≤1e-9）：空载 A 对 10-21 矩阵 `raw_1_NN_1`、RL 对 10-20 恢复基线 `raw_NN_1`；1200 kg 对 09-15 研究；时变+外扰 A 对 09-17 研究、RL 对 10-21 矩阵 `raw_2_NN_5`。无可比记录标注为“无可比记录”。
- 纯 Python 从导出 CSV 独立重算全部 180 条指标（≤1e-9），并用 Truth 位姿与导出的参考位姿重建横向/航向误差。
- 运行前后核对受保护文件与冻结源码哈希；目检全部图。

## 产物

`results/unified_four_algorithm_20261023/`：预检、清单、逐条 `case_NNN/`（声明、原始 run.mat、序列 CSV、summary）、可重复性与等价核对、`figures/`、`REPORT.md`、`comparison.csv`、`audit.json`。完成后在 `docs/CURRENT_STATUS.md` 顶部新增条目。
