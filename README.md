# 收获机路径跟踪与在线共享控制

本项目研究如何让收获机在作业中学习转向响应，并据此在 MHE-MPC 与 RL 的候选命令间分配权限。18 状态后轮转向收获机和 10 状态双履带收获机共用学习方法与仲裁规则。每 0.2 秒，两支路各自产生候选命令。仲裁器合成命令后，将实际下发值写回两边。本页成绩来自闭环仿真。

## 最新研究进展　双履带在线动力学学习

2026-12-14 新增 V10 系列。用实发命令与带速测量估计两侧驱动记忆，逐步预测不同动作的效果。V10.1 相对 V9，连续 22 弯的末次软地两弯转出同时改善，原向 15/24 对，镜像 17/24 对。最后一批独立急转路线，V10.3 在硬地加载后的 6–20 s 持续在带从 V9 的 7/12 提高到 12/12，平均每趟多 6.9 s。软地首 6 s 全部 12 对回退。在同一 22 弯子集，V10.3 右转出仍有回退。研究版本保留在独立目录，默认控制器不变。

[中文报告](fresh_path_following/experiments/latent_v10/结果报告.md) · [连续两弯](fresh_path_following/experiments/latent_v10/figures/performance.png) · [调速对比](fresh_path_following/experiments/latent_v10/figures/recovery.png) · [数据复核](fresh_path_following/experiments/latent_v10/README.md)

### V9 归档

2026-12-14 更新 V3–V9 研究代码、复验清单和图表。正常测量下评估大失配、反复换地和连续掉头。V9 额外利用上一拍已完成的状态与动作变化。新短程进入软地的 0–6 s 割台横偏 RMS 从 V8.1 的 2.442 降到 1.332 cm，6–20 s 从 1.043 降到 0.744 cm，各 12/12 对改善。末次软地两弯转出同时改善仅原向 0/24、镜像 3/24，硬地加载持续在带从 12/12 降为 8/12。默认控制入口保留。原始轨迹只在本地保存。

[当前状态](fresh_path_following/docs/CURRENT_STATUS.md) · [架构和历次实验](fresh_path_following/docs/PROJECT_OVERVIEW.md) · [V9 结果](fresh_path_following/experiments/consistency_v9/结果报告.md) · [控制器性能图](fresh_path_following/experiments/consistency_v9/figures/performance.png) · [复核说明](fresh_path_following/experiments/consistency_v9/README.md)

## V2 目标与双履带验证

**导航与车载测量保持正常，重点考察未知或变化很大的车辆响应。** 每趟从无预训练的学习器开始，记录割台跟踪精度、达到精度所需的作业时间与真实交互，并检验负载变化后能否稳住。保留小幅测量噪声。失锁、读数保持和慢偏置只用于另列的压力测试。

2026-12-12 完成 [192 趟正常测量实验](fresh_path_following/experiments/normal_measurement_v2/结果报告.md)。每组 4 条路线 × 3 个种子 × 8 种方案。主线沿用 V2 九档预测仲裁，关闭微探测，持续在线更新。每趟连续六次掉头。

| 双履带主线 | 完程 | 全程 / 长弧 RMS | 出口回带 | 六弯全部达标 | 首弯验证时间中位数 |
|---|---:|---:|---:|---:|---:|
| 原路线配对 | 12/12 | 3.35 / 4.03 cm | 71/72 | 11/12 | 48.3 s |
| 新路线、新种子、弯中变载 | 12/12 | 5.85 / 9.23 cm | 72/72 | 6/12 | 47.6 s |

两组各 12/12 首弯达标，确认时间包含驶到出口和观察 6 s。单弯须长弧 RMS ≤11.5 cm，且完整掉头后 6 s 窗末连续 ≥1 s 在 ±5 cm。与第 10 s 冻结 RL 响应和价值相比，持续更新使平均全程 RMS 分别低 2.15 和 1.63 cm。新路线组固定 50% 的全程 RMS 为 5.34 cm，对照优于九档仲裁。暂不启用自动延迟降权。优先研究低附着长弧触及转向上限后的偏差。

[轨迹与同场比较](fresh_path_following/experiments/normal_measurement_v2/figures/learning.png) · [完整分叉图册](fresh_path_following/experiments/normal_measurement_v2/分叉图册.html) · [数据索引与校验](fresh_path_following/experiments/normal_measurement_v2/README.md) · [项目状态](fresh_path_following/docs/CURRENT_STATUS.md)

## 持续更新与两套 MPC 的同场比较

[四组对照报告](fresh_path_following/experiments/fourway/对比报告.md)对比 Fixed-MPC、MHE-MPC、限时学习和持续更新。补跑 120 趟，复用上面实验中的 72 趟。两组路线都已观察过，这次比较用于检验假设。新路线 4 条，每条 3 个种子。各方法 12/12 趟完程。精度为逐趟 RMS 的等权平均。

| 新路线组 | 全程 RMS（cm） | 长弧 RMS（cm） | 最大绝对横偏（cm） | 单弯达标 |
|---|---:|---:|---:|---:|
| Fixed-MPC | 13.36 | 27.26 | 140.50 | 0/72 |
| MHE-MPC | 6.14 | 10.44 | 76.45 | 63/72 |
| 10 s 后冻结 RL 响应与价值 | 7.48 | 14.08 | 109.69 | 60/72 |
| 持续更新 | 5.85 | 9.23 | 86.58 | 66/72 |

第一弯结束后，在第 60 s（300 次交互）冻结两项 RL 参数，其余估计与规划继续运行。对比这个冻结组，持续更新使新路线第 2–6 弯长弧 RMS 从 13.91 降至 9.56 cm，12/12 趟改善。两组均有 54/60 弯达标。相对 MHE-MPC，持续更新组的全程平均误差较低，最大横偏较高。

[实际轨迹与横偏](fresh_path_following/experiments/fourway/figures/xy_new.png) · [学习时长与误差](fresh_path_following/experiments/fourway/figures/learning.png) · [逐路线、逐种子对照](fresh_path_following/experiments/fourway/summary/pair_groups.csv) · [复现说明](fresh_path_following/experiments/fourway/README.md)

## 公开文件与本地记录

仓库包含源码、实验协议、排程、报告、图表、逐趟和逐弯成绩及原始数据索引。各实验的 `runs/` 目录、MAT 轨迹、运行日志与论文保存在本地。报告或图册中的原始轨迹链接仅在具备相应本地记录时可用。下载 HTML 图册后可离线查看。三个实验的索引分别覆盖 [74 趟](fresh_path_following/experiments/counterfactual_v2/summary/evidence_index.csv)、[192 趟](fresh_path_following/experiments/normal_measurement_v2/summary/evidence_index.csv) 和 [120 趟新增、72 趟复用](fresh_path_following/experiments/fourway/summary/evidence.csv)。[195 次降权分叉诊断](fresh_path_following/experiments/withdrawal_diagnosis/诊断报告.md)使用第一批中的 12 趟。

从仓库根目录运行以下命令，仅用 Python 标准库核对公开文件的摘要与索引关系。核对原始轨迹需使用各实验说明中的完整校验命令。

```sh
python3 -B fresh_path_following/experiments/verify_public.py
```

## 原 V2 仲裁对照与压力测试

原 V2 对照采用九档预测仲裁。每拍用最近 2 s 的实际命令检验两种响应模型，再预测未来 3.2 s 的割台横偏，选定本拍转向权。轮式以关闭微探测为默认，履带保留探测开关用于配对试验。

| 仿真工况 | 当前方案 | 同场参照 |
|---|---|---|
| 轮式 G–J 连续双 Ω，8 趟 | 长圆弧 RMS **8.73 cm**，16/16 出口持续回带 | 固定 50% 为 11.79 cm，16/16 回带 |
| 轮式联合大失配，6 趟 | **6/6 完程，9/10 回带** | 固定 50% 为 6/6 完程，4/10 回带 |
| 轮式零初偏直线入急弯，12 对 | 关探测的首弯 RMS **5.30 cm**，12/12 同时过弯、达精度线且回带 | 开探测为 22.25 cm，6/12 达到三项条件 |
| 双履带载荷阶跃，退化测量，12 对，每趟六个 Ω | 关探测的全程 RMS **7.55 cm**，54/72 回带 | 原三因子为 11.10 cm、44/72。开探测为 7.14 cm、55/72，只有一趟触发 |

首弯精度线为 RMS ≤11.5 cm。持续回带按完整掉头后的 6 s 观察窗判定，窗末连续处于 ±5 cm 至少 1 s。原 V2 的 74 份轨迹包括 62 趟新方案和 12 趟旧规则归因复演。

[中文报告与轨迹图](fresh_path_following/experiments/counterfactual_v2/结果报告.md) · [项目状态](fresh_path_following/docs/CURRENT_STATUS.md) · [架构与指标](fresh_path_following/docs/PROJECT_OVERVIEW.md) · [新 agent 提示词](fresh_path_following/docs/PROJECT_CONTINUATION_PROMPT.md)

![G 路线两次掉头的实际轨迹、横偏与权限](fresh_path_following/experiments/counterfactual_v2/figures/wheel_gj.png)

## 复现原 V2 仲裁实验

原 V2 仲裁实验位于 `fresh_path_following/experiments/counterfactual_v2/`，对应的 V1 基准提交为 `e1fab089`。查看成绩可以直接读 CSV 和 PNG。核对证据使用 74 趟索引中的哈希。重新仿真、评分和绘图的依赖及命令见实验说明。[运行说明](fresh_path_following/experiments/counterfactual_v2/README.md) · [逐场配对](fresh_path_following/experiments/counterfactual_v2/summary/paired_cases.csv) · [原始记录索引](fresh_path_following/experiments/counterfactual_v2/summary/evidence_index.csv)

## V1 三因子基线的复现入口

V1 共 266 趟、902 个计划出口。下列四个函数对应 V1 的已归档实验，V2 评分复用其中同路径、同种子的原始基线。[V1 中文报告](fresh_path_following/results/adaptive_shared_v1/结果报告.md)

以下 MATLAB 示例从仓库根目录开始。实验使用 MATLAB、Optimization Toolbox 和支持 C++17 的 MEX 编译器，在 macOS Apple Silicon 的 MATLAB R2026b 验证。Simulink 用于打开两套示例模型。画图与计分使用 Python 3.10 或更高版本及 NumPy、SciPy、Matplotlib。可用 `setenv('HARVEST_PYTHON','...')` 指向已安装这些库的解释器。

| 入口 | 输出 |
|---|---|
| [run_exp1_coldstart_safety](fresh_path_following/run_exp1_coldstart_safety.m) | 72 趟冷启动仿真、横偏和权限曲线 |
| [run_exp2_wheeled_large_mismatch](fresh_path_following/run_exp2_wheeled_large_mismatch.m) | 56 趟匹配对照与 42 趟全载复合失配，逐趟及分段成绩 |
| [run_exp3_authority_ablation](fresh_path_following/run_exp3_authority_ablation.m) | 六种权限规则与 Fixed-MPC 的轨迹、带符号横偏、分权及价值曲线 |
| [run_exp4_dualtrack_generalization](fresh_path_following/run_exp4_dualtrack_generalization.m) | 96 趟履带时变载荷与阶跃工况、同状态加卸载对照 |

```matlab
cd fresh_path_following
setup_adaptive_shared
check_adaptive_shared
run_exp1_coldstart_safety
run_exp2_wheeled_large_mismatch
run_exp3_authority_ablation
run_exp4_dualtrack_generalization
```

E2、E3 复用同一组闭环仿真。四个入口均支持传入自选输出目录，默认写入 `results/adaptive_shared_v1`，只有已写完整结束记录的工况会跳过。每趟的 55 通道数据保存在 `runs/<实验>/<场景>/<种子>/<控制器>/trajectory.mat`。生成的数据保留在本地，公开索引列出正式记录的 SHA-256。耗时列也包含在原始文件内，在其他机器上复现时可按轨迹和命令进行数值对照。[记录索引](fresh_path_following/results/adaptive_shared_v1/evidence_index.csv)

全部仿真结束后，可在 `fresh_path_following` 目录运行以下命令生成总成绩和执行器审计。安装示例为 `python3 -m pip install numpy scipy 'matplotlib>=3.8'`。

```sh
python3 tests/adaptive_shared/summarize_shared.py results/adaptive_shared_v1 0
python3 tests/adaptive_shared/audit_shared.py results/adaptive_shared_v1
```

## 代码与归档

- [四个控制模块与 MEX 内核](fresh_path_following/src/+adaptive_shared) 实现供 V1、V2 共用的估计与学习分支，以及 V1 的三因子权限。
- [轮式物理核](fresh_path_following/src/+wheeled/wheel18.cpp)、[双履带物理核](fresh_path_following/src/+dualtrack/advance.cpp) 和 [Simulink 模型](fresh_path_following/models) 提供两套被控对象。
- [实验协议](fresh_path_following/tests/adaptive_shared/protocol.json) 固定路径、负载、采样、种子、初始条件及对照臂。
- [封存项目](legacy_archive/README.md) 包含原有试验入口、定版权重与结果，包括 PPO15、同策略微调、连续学习与双车共享价值研究。归档内原路径关系和文件内容完整保留。
- [文件清单](文件清单.csv) 对应 V1 发布快照，列出该版本的路径、字节数和 SHA-256。V2 的本地原始记录另有独立索引。
- [MIT 许可证](LICENSE) 规定再分发条件。
