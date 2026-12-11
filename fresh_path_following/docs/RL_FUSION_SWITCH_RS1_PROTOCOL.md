# RS1 协议：融合入口改用 M-s04

**批准**：用户回复“Approve RS1”（2026-11-16）。所属“MHE 自适应控制系统／核心系统补齐”。`conclusion_allowed=false`。

## 1. 目标

让今后的融合实验和其他 RL 实验通过新入口使用现行 RL M-s04（[冻结记录](RL_CANDIDATE_FREEZE.md)），同时保留旧入口，使已完成包的脚本照常复现。

## 2. 改动

| 对象 | 改动 |
|---|---|
| `src/rl_adopted_policy.m`（新建） | 全项目唯一写定现行 RL 的地方：按固定路径加载 M-s04，断言 SHA-256 `3820c718…`，检查策略格式（`PFCS_RL_TD3_PREVIEW_POLICY_V1`，探索关闭，12 维观测，Ts 0.2 s，指令增量） |
| `src/fusion_shared_rl_scenario_runner.m` | 只新增：`adopted_configuration`、`adopted_matrix_configuration` 两个操作和一个本地函数。先调用原配置函数，再只替换策略，并核对 Ts、转向步长、指令上下限、观测维数与原 Actor 一致，且步长等于 MPC 速率乘 Ts。原有操作和函数一行不改 |
| `src/restored_shared_rl_baseline_protocol.m` | 不改，作为 2026-10-20 恢复回归包的冻结声明保留 |

新入口沿用原融合的场景范围（10 秒直线短例和 12 场景矩阵，起点 0.4 m、0°）。

## 3. 验证（MATLAB 总上限 900 s，单进程 300 s，不重跑）

1. **静态核对**：新的 runner 等于备份加上插入的行（差异只有插入）。除这两个文件外，src 其余文件哈希与改前相同；改前聚合哈希须为 RF1 的 `2abd15d4…`。
2. **单元检查**（不仿真）：
   - 旧入口 `configuration` 仍返回旧 Actor（SHA `d9358567…`，权重与 `final_state.mat` 相同）；现有 `fusionSharedRlClosedLoopTest` 全部通过；
   - 新入口 `adopted_configuration` 的权重与 M-s04 相同、与旧 Actor 不同；去掉策略后其余配置与旧入口相同（函数句柄按 `func2str` 比较）；场景只多一个 `policy_role` 标签；
   - 矩阵场景 2（`results/frozen_fusion_mhe_evidence_20261021/prepared.mat`，FUSION 变体）同上。
3. **RF1 回归**：用 `tests/rl_bc_coverage_r4/r4_case.m` 和 M-s04 重跑 C1 场景 4、13，`truth.csv`、`series.csv` 与 R4 记录的最大差为 0。
4. **融合短闭环试跑**：用 `adopted_configuration` 跑 1 条 10 秒直线短闭环（`simulate`，墙钟上限 120 s）。通过条件：
   - 运行完成（`run.completed`）；
   - 用记录的传感器信号重建观测，与日志的差 ≤ 1e-10；用 M-s04 重算归一化动作，与日志的差 ≤ 5e-6；
   - 用旧 Actor 重算，最大差 > 1e-3（证明模块用的不是旧 Actor）。
   - 只验证接线，不给性能结论；Truth 不参与判定。
5. **受保护文件**：src、`init_pfcs18_params.m`、tests（不含本包目录）、docs、R4 和 RF1 结果、旧 Actor 目录、融合配置来源、矩阵场景文件，运行前后除两处 src 改动外无变化。

**停止与还原**：任一项失败即停止后续步骤，从备份还原 runner、删除 `src/rl_adopted_policy.m`，核对 src 回到改前哈希后报告。

## 4. 不做

不改融合 MPC、混合与 α 规则、MHE、Plant、`rl_td3_scenario_runner`；不改任何旧测试脚本；不重跑融合矩阵或四算法测试；不做性能比较或失配测试；不训练。

## 5. 产物

`tests/rl_fusion_switch_rs1/`（`launch_rs1.py`、`rs1_unit.m`、`rs1_smoke.m`）；`results/rl_fusion_switch_rs1_20261116/`（备份、`static.json`、`unit/`、`regression/`、`smoke/`、`criteria.json`、`protected_check.json`、`src_hashes.json`、报告）。
