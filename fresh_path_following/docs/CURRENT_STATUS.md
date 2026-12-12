# 当前项目状态

更新于 2026-12-12。工作目录为 `harvester-path-following-open/fresh_path_following`。V1 基准提交为 `e1fab089`。本版收录 V2 代码、四组比较、降权诊断、成绩与原始索引。原始轨迹和运行日志仅在本地保存。新克隆可从仓库根目录运行 `python3 -B fresh_path_following/experiments/verify_public.py` 核验公开文件。

## 四组同场对照与持续更新

[对比报告](../experiments/fourway/对比报告.md) · [学习曲线](../experiments/fourway/figures/learning.png) · [逐趟成绩](../experiments/fourway/summary/cases.csv) · [分组差值](../experiments/fourway/summary/pair_groups.csv) · [复现与核验](../experiments/fourway/README.md)

在下述正常测量实验的 24 个工况上补跑 120 趟并复用 72 趟。四个主方法占 96 趟，其余比较冻结时点和分权。新路线组每方法 12 趟，Fixed-MPC、MHE-MPC、10 s 冻结与持续更新的全程 RMS 分别为 13.36、6.14、7.48、5.85 cm。持续更新的峰值高于 MHE-MPC，按路线均值仅 2/4 条路线全程 RMS 更低。原路线 MHE-MPC 有 3/12 趟中止，四组精度需对齐 9 个共同完程工况，并单列失败。

第 60 s 已有 300 次交互，所有工况均通过首弯的观察时段。相比此时冻结 RL 响应与价值，继续更新使第 2–6 弯长弧 RMS 在原路线从 6.46 降至 3.86 cm（11/12 趟改善），新路线从 13.91 降至 9.56 cm（12/12 趟改善）。新路线后五弯联合达标均为 54/60。两组路线已经观察过。评价学习速度还需让不同交互预算的快照面对相同未见测试弯，并单列峰值、达标率和未达标情况。

[新 agent 接手提示词](PROJECT_CONTINUATION_PROMPT.md) · [项目概览与代码入口](PROJECT_OVERVIEW.md) · [正常测量记录核验](../experiments/normal_measurement_v2/README.md) · [原 V2 记录核验](../experiments/counterfactual_v2/README.md)

## 正常测量下的动力学大失配

导航和车载传感器按正常档工作，保留小幅噪声，不引入人为失锁、读数保持或慢偏置。主要未知量是底盘响应、两侧驱动滞后、载荷、滑移、附着、滚阻和坡度。真实车辆参数、未来阶跃和地面信息仅用于仿真与复盘。旧的退化测量工况单独保留。

新增 [双履带实验](../experiments/normal_measurement_v2/结果报告.md) 共 192 趟、1,152 个计划出口，每组 4 条路线 × 3 个种子 × 8 种方案。各趟无预训练、微探测关闭。原 V2 九档仲裁和学习器源码保持不变。正常测量入口见 [normal_trial.m](../experiments/normal_measurement_v2/normal_trial.m)，直接运行原 E4 仍会得到退化工况。

| 关闭探测，持续更新 | 原路线配对 | 新路线、弯中变载 |
|---|---:|---:|
| 完程 / 出口回带 | 12/12 · 71/72 | 12/12 · 72/72 |
| 全程 / 长弧 RMS | 3.35 / 4.03 cm | 5.85 / 9.23 cm |
| 全程最大绝对横偏 | 41.35 cm | 86.58 cm |
| 首弯达标与确认时间中位数 | 12/12 · 48.3 s | 12/12 · 47.6 s |
| 确认首弯所用交互范围 | 233–255 次 | 233–261 次 |
| 长弧 ≤11.5 cm 且出口回带 | 71/72 弯 · 11/12 趟六弯全过 | 66/72 弯 · 6/12 趟六弯全过 |
| 变载后 6 s 窗末稳定，加载 / 卸载 | 10/12 · 12/12 | 0/12 · 7/12 |

**继续更新有多大帮助。** 相比 10 s、50 次交互后冻结 RL 响应和价值，持续更新平均全程 RMS 分别降低 2.15 和 1.63 cm，逐趟为 12/12 和 9/12 更低。244997 的三个种子均反向。新路线组的固定 50% 为 5.34 cm，低于九档的 5.85 cm。两组都从基线起步，首次确认时间包含路程与观察窗。速度预测和基线估计在冻结组仍更新，无法分离响应与价值各自的作用。

**短时误差与整趟表现。** 新路线组弯中取消加载也只有 1/12 稳住，实加与取消的 6 s 横偏 RMS 平均差为 +0.44 cm。按当拍候选与前三拍平均差异号延迟降权，配对组、新路线组的整趟回带分别降为 70/72、69/72。维持原仲裁，保留固定 50% 参照。两组全部方案共 355,180 拍无失锁、命令回读异常和回退，3 拍超过 200 ms，均在进程首拍。

[协议](../experiments/normal_measurement_v2/protocol.md) · [八组对照](../experiments/normal_measurement_v2/summary/groups.csv) · [逐弯](../experiments/normal_measurement_v2/summary/turns.csv) · [变载](../experiments/normal_measurement_v2/summary/shocks.csv) · [降权图册](../experiments/normal_measurement_v2/分叉图册.html) · [原始记录](../experiments/normal_measurement_v2/summary/evidence_index.csv) · [复现](../experiments/normal_measurement_v2/README.md)

## 下一步优先验证

1. 新路线 226381、267193 第五弯的 6 个长弧在 8 种方案中均超过 11.5 cm。主线 527 拍中 119 拍触及带速半差上限，其中 103 拍两支路同时到上限。先看[轨迹与实发动作](../experiments/normal_measurement_v2/figures/fifth.png)。用可测的速度、横摆和命令响应，检验能否提前发现转向不足，在新路线做同状态分叉和整趟验证。若试验调速，单列作业耗时、速度与误差。
2. 在 244997 第一弯的退出段查明继续更新为何出现较大峰值，分开冻结响应或价值，并保留相同探索与反馈。轮式正常测量对照、多轮长期适应与实地验证尚未在本轮完成。

## 原 V2 九档预测仲裁与条件微探测

新方案完成 62/62 趟，另复演 12 趟旧控制器用于同状态回撤归因。G–J 两弯长弧 RMS 为 8.73 cm（固定 50% 为 11.79 cm）。大失配组 6/6 完程、9/10 持续回带（固定 50% 为 4/10）。退化测量的双履带阶跃组只换仲裁器即从 11.10 cm、44/72 回带变为 7.55 cm、54/72 回带。

零初偏轮式首弯关闭微探测时，12/12 同时达到完程、长弧 RMS ≤11.5 cm 和持续回带。开启后为 6/12。双履带开启微探测为 7.14 cm、55/72 回带，其中 1/12 趟实际触发。新仲裁仍可复现有害降权事件。轮式以无微探测的预测仲裁为主线，履带保留探测开关做进一步检验。

[中文报告与图](../experiments/counterfactual_v2/结果报告.md) · [逐场成绩](../experiments/counterfactual_v2/summary/cases.csv) · [原始记录索引](../experiments/counterfactual_v2/summary/evidence_index.csv)

## 原 V2 诊断与遗留问题

- **降权的局部代价。** 双履带关探测时有 195 个完整回撤分叉，其中 33 次立即降权比暂缓 1 s 的后续 3.2 s 横偏 RMS 高出 1 cm 以上，51 次则低了 1 cm 以上。[旧记录诊断](../experiments/withdrawal_diagnosis/诊断报告.md)已经完成。195 次对应退化测量，正常测量重新触发 192 和 168 次。当拍三拍计划信号只命中 2/14 和 2/17 次立即有害事件，跨路线效果不稳定。[新记录分组](../experiments/normal_measurement_v2/summary/withdrawal_groups.csv) · [逐事件数据](../experiments/counterfactual_v2/summary/withdrawal_forks.csv)
- **零初偏时的探测方向。** 同一 5.2 m 左弯，主动探测的两个起始方向得到 6.32 和 61.23 cm 的首弯 RMS。不探测时三个种子均为 7.61 cm。探测方向与后续模型误差之间的机制仍待检验。[首弯轨迹](../experiments/counterfactual_v2/figures/zero_first.png)
- **精度和实时性。** G–J 有 2/8 趟长弧 RMS 仍高于 11.5 cm。大失配 R2 右弯的圆弧 RMS 为 80.07 cm。62 趟新方案的 54,901 拍中有 12 拍并行仿真控制计算超过 200 ms；命令重建、幅值与增量审计通过。当前结果是闭环仿真证据。[审计](../experiments/counterfactual_v2/summary/audit.json) · [逐场配对](../experiments/counterfactual_v2/summary/paired_cases.csv)

## 已归档的三因子共享控制实验

2026-12-11。已完成轮式、双履带异策略在线共享控制的四项仿真实验，共 266 趟、902 个计划出口。轮式 G–J 匹配试验中，固定 50% 权限相对于动态规则具有更低的长弧 RMS（11.79 对 55.10 cm），两者均 16/16 回带。轮式全载复合失配下动态组为 3/6 完程、1/10 回带。履带阶跃组动态权限为 44/72 回带、全程 RMS 11.10 cm，独立响应学习为 38/72、7.65 cm。四条路线的配对检验为 p = 0.625。

两个控制器在 0 和 1 权限下与本版各自的独立支路逐拍一致。归档版本采用不同求解器或探测动作，逐拍端点等价目标未通过。三趟外部计时均达到 P95 ≤ 50 ms，正式多进程矩阵仍包含超出 200 ms 的控制拍和 MPC 回退。

[完整成绩、验收和复现数据](../results/adaptive_shared_v1/结果报告.md) · [原始记录索引](../results/adaptive_shared_v1/evidence_index.csv) · [原项目状态](../../legacy_archive/fresh_path_following/docs/CURRENT_STATUS.md)
