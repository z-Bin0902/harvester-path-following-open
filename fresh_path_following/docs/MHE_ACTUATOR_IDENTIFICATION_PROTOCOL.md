# MHE 执行器辨识与 ANMPC 二阶执行器：阶段 1 测试协议

批准依据：2026-10-23 用户“批准阶段 1 开发工作包……运行 U1–U6 测试，并做 R1 的 4 条短仿真回归；不重跑、不改 Plant、不切换默认”，并确认修改文件为 9 个（`anmpc_linearize.m` 不改）。设计见 [MHE_ACTUATOR_IDENTIFICATION_DESIGN.md](MHE_ACTUATOR_IDENTIFICATION_DESIGN.md)。本协议在首次测试运行前冻结。`conclusion_allowed=false`。

## 实现范围

新增 `src/mhe_actuator_identify.m`、`src/mhe_actuator_output_schema.m`；修改 `src/mhe_joint_runtime.m`、`src/mhe_joint_sfun.m`、`src/anmpc_nl_dynamics.m`、`src/anmpc_prediction_step.m`、`src/anmpc_prediction_linearize.m`、`src/anmpc_core_step.m`、`src/anmpc_qp.m`、`src/anmpc_sfun.m`、`src/fixed_mpc_scenario_runner.m`。全部为可选功能，选项缺省时行为逐位不变。修改前源码快照在 `tests/mhe_actuator_identification/source_before/`。

运行器新选项（仅 M4 / MHE_MPC / JOINT_PAPER）：`actuator_identification`、`mpc_actuator_model`（first/second）、`mpc_actuator_source`（nominal/mhe）、`mpc_use_mhe_estimate`。A′ = second + nominal + 不用 MHE 估计；D′ = D 的 MHE 选项 + 执行器辨识 + second + mhe。

## 测试与判据

| 编号 | 内容 | 判据 |
|---|---|---|
| U1 | 选项关闭时，修改前快照与修改后函数在相同确定性输入上逐位比较：ANMPC 动力学、预测步进、线性化、核心步（LTV 与非线性模式，连续多拍）、二次规划；MHE 运行时用已有 D 运行记录回放 40 拍（不比较求解耗时与截止标志两个计时字段） | 全部逐位相同 |
| U2 | 现有零 Plant 套件：mheJointEstimatorTest、mheRuntimeContractTest、mheSensitiveJacobianTest、anmpcIndependentControllerTest、fusionSharedRlInterfaceTest | 全部通过 |
| U3 | 执行器辨识：用统一测试记录的指令开环生成转角——(a) MPC 结构已知参数；(b) Plant 结构标称、ωn 1.6、零偏 1.5°；(c) 真实记录转角；(d) 指令平稳时不更新 | (a) ωn ±5%、ζ ±0.05、零偏 ±0.1°；(b) 零偏 ±0.2°，标称 ωn 在 2.2–3.0，ωn 1.6 时在 1.3–1.9；(c) ωn 在 2.2–3.0、零偏 ±0.2°；(d) 无更新 |
| U4 | 二阶 ANMPC：① 线性化与独立差分一致；② 记录数据上 2.6 s 横向预测误差（2.0 m/s 左弯弧段）；③ 用实际二次规划求小扰动线性增益，按直线线性模型计算闭环阻尼（矩阵平台 θ）；④ 记录反馈上连续 50 拍二次规划可行 | ① 相对差 ≤1e-4；② 二阶 ≤ 0.8 × 一阶；③ 一阶 2.0 m/s 在 0.229±0.05，二阶 ≥0.40；④ 全部 exitflag=1、指令在界内 |
| U5 | 连线完整性：运行器无“只搭建”入口，并入 R1，每次运行搭建模型时执行完整性断言 | R1 四条均通过断言 |
| U6 | 执行器辨识每次更新耗时（U3 中统计） | 只报告 |
| R1 | 矩阵平台空载左弯 2.0 m/s：A、D 原有选项重跑并与统一测试记录逐点比较；A′、D′ 各一条冒烟 | A、D 横向误差与指令序列差 ≤1e-9；A′、D′ 到达终点、数值有限 |

## 预算与停止

单元测试单个 MATLAB 进程，墙钟上限 1800 s；R1 每条新进程，单条上限 300 s，总上限 600 s；用 `caffeinate` 防止睡眠，预算按墙钟计。开发期间零 Plant 测试若因测试或实现代码错误失败，可修正后重跑并保留失败记录；R1 仿真每条只尝试一次，失败不重跑。

## 产物

`results/mhe_actuator_identification_stage1_20261023/`：单元测试结果 JSON 与日志、R1 每条记录与对比、汇总报告；完成后在 `docs/CURRENT_STATUS.md` 顶部新增条目。
