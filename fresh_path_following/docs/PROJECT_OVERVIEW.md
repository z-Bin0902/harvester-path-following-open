# 项目概览与代码入口

研究目标是让收获机在车辆参数、载荷和土壤响应有偏差时，从作业初期的测量中快速学习，并在后续弯道保持割台精度。当前证据来自闭环仿真。轮式车以实际后轮角转向，双履带车以左右履带速度半差转向。跨车比较以割台横向误差和出弯恢复衡量。

## 研究边界与主实验

默认导航和车载测量正常，允许小幅随机噪声。主要考察控制器不了解的动力学及其变化，包括质量、地面附着、驱动滞后和转向不对称。每次都要回答精度、所用秒数、真实交互和参数更新次数，并检查突变后能否恢复、跨路线能否重复。仿真器掌握载荷和地形，控制器只使用路径与当时可取得的测量、候选和动作历史。

[正常测量双履带实验](../experiments/normal_measurement_v2/结果报告.md)用 [独立入口](../experiments/normal_measurement_v2/normal_trial.m) 调用 [track_nav](../tests/dualtrack/track_nav.m) 正常档。X、Y 噪声标准差各 4 mm，航向 0.0014 rad。保留 shifted 车辆和 adverse 地面，加载 200 → 2100 kg，再卸回 200 kg。与原 E4 的退化测量记录分开统计。当前为仿真参数，尚无田间标定。

## 控制周期内发生了什么

| 每 0.2 s 的操作 | 使用的信息和产生的量 | 实现 |
|---|---|---|
| 更新状态与响应 | MHE-MPC 用测量校正预测。RL 支路用上拍实发命令与本拍测量积累转移，每十个有效转移更新一次递推最小二乘响应模型 | [基线](../src/+adaptive_shared/LowPriorBaseline.m) · [在线学习器](../tests/dualtrack_value/ValueTrack.m) |
| 生成两条转向方案 | 基线给出 13 拍计划。RL 用在线响应模型和 12 步时序差分价值估计，规划 28 拍。价值更新需先积累足够的目标样本 | [RL 观测与规划](../src/+adaptive_shared/ShadowValueRL.m) |
| 重放刚走过的 2 s | 用窗首已知的两个模型和当时状态，回放最近 10 拍实际命令。横偏、航向、横摆率、割台侧速的归一化预测误差决定两个模型各占多少评分权重 | [仲裁器](../experiments/counterfactual_v2/+counterfactual_v2/Controller.m) |
| 预测前方 3.2 s | 两候选各取前 13 拍并保持末值到第 16 拍。评估 0/8 到 8/8 的九档目标 RL 权限，模拟权限渐变和二阶执行器限速滞后。评分考虑沿程割台横偏、末端横偏和末端横摆率短缺 | [预测内核](../experiments/counterfactual_v2/cf_rollout.cpp) · [评分协议](../experiments/counterfactual_v2/protocol.md) |
| 只下发当前拍 | 按实际权限混合第一步命令，按工况开关施加条件探测并限幅。两分支都记住实际下发量，下一拍继续估计与学习 | [闭环与同状态分叉](../experiments/counterfactual_v2/counterfactual_trial.m) |

日志中 `physicalWeight` 是物理模型在预测评分中的占比，`alpha` 是 RL 在本拍转向中的占比。探测开启时，可用两个候选、`alpha` 和实际注入的 `probeDelivered` 重建 `command`。`actual` 来自执行器响应。轮式角度用 rad，双履带半差用 m/s。

**学习的起点和边界。** V2 每趟都从头初始化学习器，初始弱反馈项依种子取样，模型和价值随本趟实际转移更新。车辆、估计器和学习器状态连续通过同趟所有弯道。归档的 PPO15 属于较早的独立策略研究。当前履带实验的初始响应和价值参数为零。前 20 次交互由基线转向，随机弱反馈没有直接下发。响应首次更新在第 10 次交互，价值首次在第 40 次。关闭探测的冻结对照只停止这两项更新，保留速度预测、基线估计、规划与实发动作回写。[学习预算与对照](../experiments/normal_measurement_v2/protocol.md)

## 三代证据如何对应

| 定位 | 包含的研究 | 从这里读取 |
|---|---|---|
| 历史基线 | Fixed-MPC、定版 MHE-MPC、PPO15、三拍误差融合与后续跨工况在线学习，文件按各轮实验归档 | [历史总览](../../legacy_archive/README.md) |
| V1，共享控制分支及同场基线 | 266 趟、902 个计划出口；含单支路、固定 50%、三因子动态权限等。V2 复用相同物理模型和相关比较臂 | [V1 报告](../results/adaptive_shared_v1/结果报告.md) |
| V2，原仲裁对照 | 62 趟新方案及 12 趟旧规则复演。轮式默认仅预测仲裁。双履带原 E4 采用退化测量，另有微探测开关 | [当前成绩](CURRENT_STATUS.md) · [V2 报告与图](../experiments/counterfactual_v2/结果报告.md) |
| V2，正常测量与大失配 | 双履带 192 趟，8 种方案。配对原路线与独立新路线分别评价。含 48 个加卸载分叉、360 个降权分叉 | [报告与图](../experiments/normal_measurement_v2/结果报告.md) · [原始索引](../experiments/normal_measurement_v2/summary/evidence_index.csv) |
| V2，持续更新与 MPC 对照 | 双履带新增 120 趟，复用正常测量中的 72 趟。比较两种纯 MPC、限时学习与持续更新，另做分权和冻结时点对照 | [四组报告](../experiments/fourway/对比报告.md) · [记录索引](../experiments/fourway/summary/evidence.csv) |

从外接工程或历史副本迁入时，可用归档的 [FUSION_IMPLEMENTATION.md](../../legacy_archive/fresh_path_following/docs/FUSION_IMPLEMENTATION.md) 追溯早期融合实现，用 [EXPERIMENT_MATRIX.md](../../legacy_archive/fresh_path_following/docs/EXPERIMENT_MATRIX.md) 查原始实验设计。归档的 HANDOFF_NEXT_TASK 和 RL_AGENT_HANDOFF 记录的是各自阶段的下一步。当前控制器入口见上表，当前任务见活动目录下的接手提示词。

## 阅读成绩时的四个分母

1. **每趟的精度。** 先对这一趟某阶段的真实割台横向误差求 RMS，再等权平均各趟。G–J 两弯合计使用该趟两段长弧的全部有效采样。轨迹图的 XY 等比例，误差图保留正负号。
2. **每个计划出口的恢复。** 从完整掉头结束观察 6 s，窗末连续处于 ±5 cm 至少 1 s 才算持续回带。没有到达或没有走全窗口的出口仍占分母。长弧出口与完整掉头结束各有独立里程。
3. **每次同状态短分叉的局部效果。** 从同一车辆、控制器、估计器状态出发，保持同一噪声和载荷，实际驶过随后 3.2 s。当前判据为立即降权相比暂缓 1 s 使 RMS 增加超过 1 cm。事件嵌套在路线和种子内，各规则触发的事件数不同。[逐弯表](../experiments/counterfactual_v2/summary/turns.csv) · [逐事件表](../experiments/counterfactual_v2/summary/withdrawal_forks.csv)
4. **从冷启动到确认表现的趟数。** 逐趟记录起步首次连续 1 s 在带、首次长弧 RMS ≤11.5 cm 且完整掉头后 6 s 窗末持续回带的确认时间、交互和更新次数。六弯全部通过的趟数另外统计。变载恢复从变载时刻重新起算 6 s，另做保持原载荷的同状态对照。[逐趟成绩](../experiments/normal_measurement_v2/summary/cases.csv) · [变载对照](../experiments/normal_measurement_v2/summary/shocks.csv)

新会话从[可复制的接手提示词](PROJECT_CONTINUATION_PROMPT.md)开始。
