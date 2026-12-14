# 当前项目状态

更新于 2026-12-14。工作目录为 `harvester-path-following-open/fresh_path_following`。V1 基准提交为 `e1fab089`。V2 基准提交为 `cbc044b`，保留四组比较、降权诊断及原始索引。双履带首拍反馈和联合调速在独立实验目录内。原始轨迹和运行日志仅在本地保存。新克隆可从仓库根目录运行 `python3 -B fresh_path_following/experiments/verify_public.py` 核验公开文件。

## 最新进展　V10 系列从已执行动作恢复内部状态

[V10 系列图文报告](../experiments/latent_v10/结果报告.html) · [中文正文](../experiments/latent_v10/结果报告.md) · [复核说明](../experiments/latent_v10/README.md) · [原始记录索引](../experiments/latent_v10/记录索引.html) · [逐趟配对](../experiments/latent_v10/summary/pairs.csv) · [内部状态检验](../experiments/latent_v10/figures/force.png)

![控制器在连续两弯与换地中的对比](../experiments/latent_v10/figures/performance.png)

**研究决策。** 保留 V9 对照，V10.1 是两弯和软地跟踪的研究基线，V10.3 是硬地加载的调速候选。尚无一个版本同时解决所有工况。保留默认入口，所有结论仅来自正常测量、无微探测、每趟冷启动的双履带大失配仿真。V3–V9 的工作副本已在 8fcdc8d 存档。

**模型与响应。** 从历史实发带速命令和区间两端实测带速构造左右驱动记忆，用历次带速变化学习各时间尺度的权重。每种候选动作改变预计左右带速和后续记忆。84 趟、6,351 个相同前缀、31,755 条未来动作分支表明，成熟软地转出时，递推优于把内部状态固定不动。固定衰减在部分指标上更准。模型没有读真实驱动力，不能把学到的状态等同于真实驱动力。[动作响应对照](../experiments/latent_v10/figures/response.png)

**两弯与快速适应。** 原向、镜像各 24 趟 22 弯。相对 V9，V10.1 的末次软地两弯转出合并 RMS 由 0.945、0.796 降到 0.567、0.555 cm，两弯同时下降 15/24 和 17/24 对。每方向两法均 528/528 出口联合通过。独立确认组切入软地后，首 6 s 为 1.368 → 1.362 cm，6–20 s 为 0.749 → 0.604 cm，11/12 对改善，独立 1 s 动作预测确认中位 4.6 s / 23 次 → 4.4 s / 22 次。混合压力 V10.1 仍有 1/12 趟中止。[逐对图](../experiments/latent_v10/figures/paired.png) · [学习曲线](../experiments/latent_v10/figures/learning.png)

**硬地加载与代价。** 独立确认组 V10.1 仅 8/12 持续在带。相同前缀只把速度候选限制在中档，转出 RMS 从 2.203 降到 0.616 cm，平均多 1.59 s。V10.3 按候选计划中任意一步未更新、之后在原限速内追赶的最差代价选择车速。最后四条新急转路线每法每工况 12 趟，硬地从 200 加到 2100 kg，V9 → V10.3 的 6–20 s RMS 为 1.457 → 0.879 cm，持续在带 7/12 → 12/12，第三弯同站距转出 2.600 → 0.749 cm，全程多 6.9 s。加载后 10–30 m 横偏却从 0.769 升到 0.881 cm。软地独立预测确认 4.8 → 4.6 s，但实际首 6 s 从 1.452 升到 1.852 cm，12/12 对都回退。V10.3 在前一批急转复查软地还剩 1/12 趟越界。[相同起点干预](../experiments/latent_v10/figures/intervention.png) · [末批速度与横偏](../experiments/latent_v10/figures/recovery.png) · [计算超时](../experiments/latent_v10/summary/overruns.csv)

**复验范围。** 在硬地起步的既有 22 弯子集，每方向 12 趟。V10.3 相对 V9 的原向第二弯从 0.360 升至 0.674 cm，镜像第一弯从 0.323 升至 0.558 cm，两弯同时下降只有 1/12 和 2/12。该子集不能与 V10.1 的 24 趟全样本直接比较。[同一子集的四法图](../experiments/latent_v10/figures/transfer.png) · [逐组总数](../experiments/latent_v10/summary/totals.csv)

**后续重点。** 分离预演误差、履带可用变化率和调速后的空间进度。下轮应从相同状态分别替换实际速度序列与速度预览，保留相同站距、时间、全趟工时和把模型学准所需交互。检验预测到不同动作会怎样恢复，是否足以给多余的减速定价。旧路线都已见，另外选取未见路线验证。

## V9 检验一拍历史在换地与转出时的作用

[V9 图文报告](../experiments/consistency_v9/结果报告.html) · [中文正文](../experiments/consistency_v9/结果报告.md) · [复核说明](../experiments/consistency_v9/README.md) · [原始记录索引](../experiments/consistency_v9/记录索引.html) · [逐对比较](../experiments/consistency_v9/summary/pairs.csv) · [同状态干预图](../experiments/consistency_v9/figures/split.png)

![V8.1、两种消融和 V9 的控制器性能](../experiments/consistency_v9/figures/performance.png)

双履带大失配、正常测量、无微探测、每趟冷启动。V9 在预计动作下逐步传递车体和实发命令的增量，前 1 s 学习支路直接调用相似状态下的耦合响应。保留长期与近期学习、MHE 分支、联合调速和后 11 步。用只加历史、只直接调用两组拆分变化。V8.1 继续作研究基线，默认入口未变。

**新路线。** 短程进软地，V8.1 → V9 的首 6 s 横偏 RMS 为 2.442 → 1.332 cm，6–20 s 为 1.043 → 0.744 cm，各 12/12 对下降。独立动作测试连续确认中位为 5.3 s / 26.5 次交互 → 4.7 s / 23.5 次，20 s 均为 12/12 通过。短程回硬地首窗 3.655 → 3.886 cm。两法冷启动至首弯联合确认中位均为 52.7 s、263.5 次交互、26 次响应和 23 次价值更新。原向 V9 首次至第五次进入前长期模型软地预测由 16.62 降至 1.54 cm，但旧软地知识仍受干扰。[学习曲线](../experiments/consistency_v9/figures/learning.png) · [重入记忆](../experiments/consistency_v9/summary/memory.csv)

**持续跟踪与转出。** 镜像回硬地右弯 6–20 s 为 1.755 → 1.184 cm，12/12 对改善，持续在 ±5 cm 为 5/12 → 7/12，仅加历史 8/12。硬地仅加载从 12/12 降至 8/12。每法每方向 24 趟连续 22 弯，全程原向 0.883 → 0.864 cm，镜像 0.673 → 0.652 cm。末次软地两弯同时改善仅原向 0/24、镜像 3/24。原向第一弯左转出 0.503 → 0.593 cm，镜像第二弯左转出 0.557 → 0.629 cm。[逐路线与种子](../experiments/consistency_v9/figures/paired.png) · [换地持续性](../experiments/consistency_v9/figures/sustained.png)

**干预。** 在旧路线上交换两侧驱动力滞后，回硬地右弯持续在带由 12/24 升到 24/24，左弯由 24/24 降到 17/24。新路线事后从相同前缀分别在转出前 6.4 m 启用 V9，固定原共同带速命令仍有左转回退。只替换动作灵敏度或几何车速，未复现主要差异。使用 V9 的预计响应、保留旧灵敏度，则同时复现进软地收益和左转回退。只支持这一组合下的机制判断。[同状态分项](../experiments/consistency_v9/summary/split_groups.csv) · [动作预测](../experiments/consistency_v9/summary/response_groups.csv) · [预警漏报](../experiments/consistency_v9/summary/horizon_groups.csv)

**范围。** 48 趟开发、408 趟新路线，456/456 完程、6,576/6,576 正式出口联合达标，13/1,837,499 拍超过 200 ms，其中 12 拍是首拍。另有 108,363 条开环动作和 4,032 条闭环分支，含重复对照，不能并入整趟。仅为双履带仿真。下一步检验预计轨迹的多步偏差和有效时长，保留两次转出和硬地加载尾段反例。

## V8 与 V8.1 按候选动作和车辆状态读出动力学

[V8 与 V8.1 图文报告](../experiments/lookup_v8/结果报告.html) · [中文正文](../experiments/lookup_v8/结果报告.md) · [程序与复算](../experiments/lookup_v8/README.md) · [原始轨迹](../experiments/lookup_v8/记录索引.html) · [换地持续性图](../experiments/lookup_v8/figures/sustained.png)

![V8 与 V8.1 控制器性能对比](../experiments/lookup_v8/figures/performance.png)

正常测量、双履带大失配、无微探测、每趟冷启动。V8 先取得优化计划，再沿前 5 步预计动作、车速和带速重查长期模型、重评近期修正、融入局部响应。仅逐步重查在首批会使第二弯变差。V8.1 保持训练和求解次数，将相同模型的车速预测用于两支路复算割台位置。作为下一轮研究基线，项目默认控制器未变。

**追加新路线。** 每方向每法 4 路线 × 3 种子 × 两种地面顺序。V7.1、V8、V8.1 原向全程横偏 RMS 为 1.203、1.008、0.929 cm，镜像为 1.103、0.814、0.745 cm。末次软地两次转出，原向 V8 → V8.1 从 1.115 / 0.489 降至 0.399 / 0.355 cm，镜像从 0.428 / 2.065 降至 0.307 / 1.500 cm。两弯同时改善 20/24、22/24。相对 V7.1 两方向均 24/24。全程用时与 V8 基本相同。镜像复用车辆与噪声，不能当作新增独立车辆。[逐趟](../experiments/lookup_v8/summary/changes.csv) · [按路线和种子](../experiments/lookup_v8/figures/paired.png)

**适应和代价。** 追加短程 V8.1 进软地首 6 s 为 2.251 cm，略高于 V8 的 2.214 cm。第 6–20 s 为 1.099 cm，12/12 趟全部采样在 ±5 cm 内。独立动作试题的局部响应读法中位 5.4 s、27 次交互确认，第 20 s 通过 12/12，旧固定读法 0/12，二者不可作为同一计分法比较。起步到首弯联合确认中位 52 s、260 次交互。原向在第五次进入前，软地长期预测由首次的 16.46 降至 1.48 cm。仍有旧知识干扰。[独立测试](../experiments/lookup_v8/summary/follow_exam_groups.csv) · [重入](../experiments/lookup_v8/summary/visits.csv)

**反例。** V8.1 镜像回硬地 6–20 s 在带比例从 V8 的 10/12 降至 8/12，已见镜像复查从 5/12 降至 4/12。已见镜像进软地 7/12 → 10/12。事后发现越界前后常连续用完右转增量，但另批有误报、漏报。仅改变侧向附着时 12/12 → 10/12。总计开发、首批、追加和复查 1,020/1,020 趟完程，13,480/13,480 个正式出口联合通过，首拍超时 23/3,731,098 拍。恢复窗口与正式出口分开统计。[复查](../experiments/lookup_v8/summary/review_groups.csv) · [越界图](../experiments/lookup_v8/figures/recovery.png)

## V7 与 V7.1 用未来动作判断近期修正是否适用

[图文报告](../experiments/uncertainty_v7/结果报告.html) · [中文正文](../experiments/uncertainty_v7/结果报告.md) · [程序与复算](../experiments/uncertainty_v7/README.md) · [原始索引](../experiments/uncertainty_v7/记录索引.html) · [逐对比较](../experiments/uncertainty_v7/summary/pairs.csv)

双履带大失配，正常传感器，无微探测。独立实验保留持续记忆和 V6.1 调速。用本趟已经结束的动作和测量学习横向、纵向和两带响应，在同一 1 s 动作上比较长期、短期和耦合模型，逐拍平滑调整前 5 步的短期修正。V7.1 删除转向幅度与状态动作的乘积，保留实测带速与车身速度差的交互。两批先后锁定，后批另用 8 条新路线。未更改项目默认控制器。

**动作判断。** 在追加组 V6.1 的相同历史上，V7 → V7.1 首次硬地有益与有害动作的配对排序从 1,615/2,870 提至 2,650/2,870。12/12 个路线种子组合改善。有害动作识别从 632/1,259 提至 930/1,259。但控制器自己提出的有害动作只识别 96/184，低于 V7 的 102/184。初到软地及末次软地排序为 95.2%、95.5%。排序不足以支持直接硬切换。[分组排序](../experiments/uncertainty_v7/summary/repeat_rank.csv) · [提案反例](../experiments/uncertainty_v7/summary/repeat_sign_proposal.csv)

**闭环与代价。** 首批连续作业，V6.1 → V7 末次软地第一弯转出 RMS 1.63 → 1.09 cm，第二弯 0.54 → 0.68 cm。同状态且固定共同带速命令，改善与回退仍存在。追加连续每方法 4 条路线 × 3 种子 × 两种顺序，V6.1、V7、V7.1 全程为 1.23、1.16、1.18 cm，第一弯转出 2.58、2.23、2.29 cm，第二弯 0.66、0.84、0.77 cm。V7.1 对 V6.1 两弯各改善 20/24、4/24。含开发共 1,048/1,048 趟完程，8,208/8,208 弯联合达标，超时 23/2,298,919 拍。每趟从冷启动开始，尚无车载实时性验证。[分叉](../experiments/uncertainty_v7/summary/matched_groups.csv) · [计算成本](../experiments/uncertainty_v7/summary/timing.csv)

**适应和记忆。** 追加短程 V7.1 初到硬地和软地，独立 1 s 预测连续确认中位为 2.9 s / 14.5 次、5.7 s / 28.5 次，20 s 复测 12/12 和 3/12。保持第 20 s 的同一份记忆，按独立题起点实测速度差重查长期系数，软地恢复为 12/12。此为离线检验。后来学到的硬地及软地在第 1 至第 5 次进入前，长期预测分别从 12.70 降至 0.83 cm、17.36 降至 1.48 cm，各 12/12 改善。仍需改善实际取用。[读法对照](../experiments/uncertainty_v7/summary/extra_readout_groups.csv) · [保留](../experiments/uncertainty_v7/summary/visits.csv)

## V6 动作适用性和 V6.1 换地调速

[图文报告](../experiments/action_v6/结果报告.html) · [中文正文](../experiments/action_v6/结果报告.md) · [程序与复核](../experiments/action_v6/README.md) · [逐场轨迹](../experiments/action_v6/记录索引.html) · [按路线配对](../experiments/action_v6/summary/pairs_route.csv)

双履带 shifted 大失配，正常测量、无微探测。独立研究目录保留 V5 adaptive 持续学习。V6 在联合规划中逐步检查将来的动作、增量与状态在最近 10 拍和长期模型里各有多少数据支撑。首拍允许在物理可行域内求解，同时让速度反馈继续考虑尚未收回的转向。V6.1 还让近期和长期都缺少数据的动作降低速度偏好。项目默认控制器保持不变。

**转出主因。** 在 V5 的 24 个相同末次软地状态上，转出横偏 RMS 原为 19.04 cm，只改适用性权重为 14.90 cm，只改速度反馈让两路命令一起重算为 3.12 cm，完整 V6 为 2.26 cm。将新共同带速与旧半差序列直接组合反而达到 43.75 cm。[同状态分叉](../experiments/action_v6/summary/fork_groups.csv) · [命令互换](../experiments/action_v6/summary/stream_groups.csv)

**换地与保持。** V6.1 新留出 4 条路线 × 3 种子。首次软→硬 6 s 的 V5、V6、V6.1 RMS 为 5.96、9.80、4.23 cm，窗末通过 9、2、12 趟，分母 12。硬→软为 3.79、3.65、2.80 cm，窗末通过 12、12、8 趟。4 趟越界峰值 5.013–5.641 cm，6.4–6.8 s 重新满 1 s。在硬地和软地，V6.1 独立预测首次确认中位分别为 3.0 s / 15 次、5.4 s / 27 次，后者在 20 s 仅 6/12 仍达标。另 4 条连续路线、3 个种子、两种顺序，V5、V6、V6.1 在末次软地转出分别为 18.43、3.63、3.38 cm。V6.1 比 V5 降低 24/24，比 V6 降低 14/24。后来地面的独立长期预测，首次至第五次软地 17.62 → 1.49 cm，硬地 13.54 → 0.87 cm。V6.1 在恒定硬地、弱侧向变化、空间混合地面比 V6 略差，连续组有 4/147,704 个计算拍超过 200 ms，均为进程首次调用。[短程](../experiments/action_v6/summary/speedtest_cases.csv) · [连续](../experiments/action_v6/summary/long_groups.csv)

**适用性判断。** 同一状态分叉时，用本趟已结束的窗口估计有符号残差，在 V6 的末次软地历史中，有益与有害动作配对判断从 62.8% 提高至 94.7%（13,528/14,284）。首次硬地则从 60.7% 降至 31.1%（822/2,640）。首次软地的高排序率也伴随有害动作识别率低。仅作旁路诊断，不能用作逐动作切换。窗口相关，按路线和种子复核。[排序](../experiments/action_v6/summary/confirmation_rank.csv) · [单动作判断](../experiments/action_v6/summary/sign_diagnostics.csv)

## V5 动力学记忆与快速适应

[中文报告](../experiments/memory_v5/结果报告.md) · [等比例割台轨迹](../experiments/memory_v5/figures/paths.png) · [主试验协议](../experiments/memory_v5/protocol.md) · [连续作业](../experiments/memory_v5/extended/protocol.md) · [原始轨迹](../experiments/memory_v5/记录索引.html) · [复核与重算](../experiments/memory_v5/README.md)

V5 是独立双履带研究原型。保留 V4 规划和调速，分开长期动力学与短期修正。anchor 从第 300 次交互后保留长期矩阵，按当拍履带与车身速度差查询，继续逐拍学习局部修正。adaptive 每十个转移继续向长期模型写入。60 s 取自 V4 对照，尚无通用停止时间。每趟学习状态重新初始化。

**主检验**使用正常测量、关闭微探测、动力学大失配。开发 216 趟，另留 8 条路线 × 3 个种子、共 888 趟。硬地轻载→软地重载→硬地轻载和反向各 24 个工况，anchor 相对 V4 的初次换地长弧分别为 3.28 → 3.09、4.05 → 3.32 cm，返回长弧为 4.16 → 2.19、2.99 → 1.86 cm。返回两组分别有 23/24、24/24 趟改善，均覆盖 8/8 条路线。全程 RMS 为 3.03 → 2.23、3.87 → 3.66 cm，anchor 均 144/144 弯联合达标。原空间变载场景 1.86 → 1.67 cm，全程硬地却从 1.14 升至 1.23 cm，仅侧向附着变化从 1.47 升至 1.53 cm。[同场配对](../experiments/memory_v5/summary/comparisons.csv)

**记忆与实际取用**分别评分。给定相同 V4 实发轨迹，换地前后原硬地的独立 1 s 位移预测 RMS，V4 从 0.68 增至 5.84 cm，adaptive 从 0.74 增至 0.82 cm。原软地 V4 从 2.11 增至 10.46 cm，adaptive 从 1.38 增至 1.82 cm。初到软地时，anchor 的当拍部署模型在 10 s 内持续通过独立动作检验为 0/24，adaptive 为 24/24，确认中位 5.0 s、25 次交互。后者在第 20 s 又全部超出预测门槛。[确认时刻与分母](../experiments/memory_v5/summary/probe_confirm.csv)

**长时验证**另选 4 条路线 × 3 种子 × 两种方向 × 三种方法，72 趟均完程，每趟连续 18.88–21.51 分钟、22 弯。V4、anchor、adaptive 全程 RMS 依次为 3.46、2.76、3.54 cm，联合达标为 524、528、528 弯，分母均为 528。第 1 次到第 5 次进入后来遇到的地面，adaptive 的长期模型独立预测在软地从 17.18 降到 1.35 cm，在硬地从 15.79 降到 0.88 cm，各 12/12 改善。anchor 无法写入后来遇到的工况。[长时配对](../experiments/memory_v5/summary/long_contrasts.csv)

**转出问题**出现在学好长期模型以后。末次软地第一弯的 24 个状态，长期系数固定为最新值。加短期修正使 24/24 组的同历史长弧预测更好，24/24 组转出预测更差，转出横偏从 13.21 升到 19.38 cm。原持续写回轨迹从参考曲率到实际横摆反向之间，187/187 拍都已按最大速率反打。首次换地时移除短期修正却会显著恶化初次适应。上述为事后同状态干预。[转出干预](../experiments/memory_v5/summary/exit_forks.csv) · [同实发预测](../experiments/memory_v5/summary/forecast_groups.csv) · [反打时机](../experiments/memory_v5/summary/reversal.csv)

## V4 双履带转向能力、割台预测与学习预算

[中文报告](../experiments/capacity_v4/结果报告.md) · [等比例 XY 与横偏](../experiments/capacity_v4/figures/paths.png) · [留出协议](../experiments/capacity_v4/protocol.md) · [逐趟配对](../experiments/capacity_v4/summary/pairs.csv) · [原始轨迹](../experiments/capacity_v4/记录索引.html) · [复现方法](../experiments/capacity_v4/README.md)

V4 保持独立实验入口。正常测量、大失配、关闭探测、逐趟冷启动。318263 第六弯 V3 的 47 拍半差触限中有 45 拍两提案都触限，此时调整权限几乎无效。把同一段降速提前 1 s 能降低该弯长弧误差，却使 267193 第五弯从 7.86 升至 15.10 cm。V4 重算割台沿参考线的推进速度，转向需求较高时让速度环同时考虑履带和车身速度。318263 第六弯长弧从 16.20 降到 6.92 cm，3/3 联合达标，半差触限降到 1 拍。[同状态调速](../experiments/capacity_v4/summary/shifts.csv)

**独立留出**使用 8 条新路线 × 3 个新种子，21 种方案。V3 和 V4 均完程 24/24、回带和联合达标均为 144/144。V4 在 24/24 趟降低全程 RMS，均值 2.46 → 1.87 cm，最大峰值 42.10 → 22.11 cm，有 1 趟峰值回退。平均作业时间 373.17 → 375.02 s。仅用上拍半差加权也有 1.88 cm，复杂估计的必要性未确立。V4 留出组 0/45,026 个控制计算点超过 200 ms，开发组有 1/32,823，尚无硬件验证。[分组表](../experiments/capacity_v4/summary/groups.csv)

**交互与更新**分开评价。V4 冷启动至首弯联合达标确认中位 48.4 s、242 次交互、24 次响应与 21 次价值更新。独立采集同样 20 s、100 次交互，只把响应模型移到相同测试起点，提前入弯比直线经历使第二弯长弧 RMS 从 11.07 降至 4.25 cm，24/24 改善。测试平台已有 60 s 车辆历史。20 s 延长到 30 s 只有 2/24 继续改善。[等预算试验](../experiments/capacity_v4/figures/experience.png)

**持续更新的代价**在新路线显现。V4 在 10 s 冻结、60 s 冻结和持续更新分别为 5.06、1.82、1.87 cm，联合达标 116、141、144 弯，分母均为 144。持续更新相对 60 s 冻结只有 8/24 趟更准，多通过的三个弯都在 947243 第三弯。事后同状态分叉显示该弯依赖弯内响应更新，其余 117 弯早期模型平均更准。入弯前直线 2 s 的一步预测误差在困难弯 3/3 选错，不能据此决定是否继续学习。关闭价值更新仍有 1.86 cm、144/144。[逐弯分叉](../experiments/capacity_v4/summary/isolated_turns.csv) · [决策时可见信息](../experiments/capacity_v4/summary/available_evidence.csv)

**弯中加载**从阶跃起算 6 s，V3、V4 窗末持续在带分别 0/24、5/24。V4 保持原载荷为 8/24，19 个原失败中 15 个仍失败。这个窗口和掉头结束后的回带不同。计分时先将 MAT 整秒时间转为浮点数，已与 947243 逐拍实际事件 29、82 s 核对。[同状态变载](../experiments/capacity_v4/summary/conditional.csv)

## V3 双履带首拍反馈与联合调速

[中文报告](../experiments/feedback_v3/结果报告.md) · [等比例 XY 与横偏](../experiments/feedback_v3/figures/paths.png) · [留出配对](../experiments/feedback_v3/summary/comparisons.csv) · [原始轨迹浏览](../experiments/feedback_v3/记录索引.html) · [复现与核验](../experiments/feedback_v3/README.md)

正常测量、大失配、每趟冷启动，关闭微探测。两模型共同决定受约束的首拍，允许后续各自修正。联合版再试算 2.0、1.8、1.6 m/s 的速度目标。V2 保持不变，V3 为研究候选。开发组 8 条路线，留出 4 条路线 × 3 个新种子。含经验快照在内共 924 条新评分轨迹、144 条复用基线。24 条通道干预和 276 条复演另外计数。

留出 12 个工况中，联合版完程 12/12，全程横偏 RMS 2.87 cm，最大峰值 33.10 cm，回带 72/72，长弧与回带联合达标 69/72。V2 完程 6/12，共同完程的 6 趟由 4.41 降至 2.22 cm。与相同预测里程、目标 2 m/s 的方案相比，12/12 趟均改善，平均多用 0.37 s。开发组 226381、267193 第五弯从同状态开始干预 8 s，仅换转向输出为 21.57 cm，仅换速度为 10.89 cm，联合为 8.24 cm。[同状态分叉](../experiments/feedback_v3/summary/interventions.csv)

留出组联合版的 10 s 冻结、60 s 冻结、持续更新分别为 6.78、3.50、2.87 cm，均 12/12 完程。持续更新首弯验证中位 47.0 s、235 次交互，六弯全达标 9/12。固定速度版在相同车辆起点换入 20 s 与 30 s 经验，第二弯长弧 RMS 为 10.21 和 3.61 cm，12/12 组均降低。30 s 已包含首弯经历，不能给出通用学习用时。去掉提案终端价值仍有 2.84 cm、69/72，价值项贡献未确立。[经验预算](../experiments/feedback_v3/summary/snap_groups.csv)

留出后修复了早期五个开发方案的复现分支，保留原锁定记录。72 条原入口复演、60 条留出候选和 144 条开发记录的非计时轨迹及参数逐拍一致。V3 在实验目录运行 `python3 -B check.py --raw` 可核验本机全部索引。[修复记录](../experiments/feedback_v3/diagnostics/lock_delta.json) · [复演](../experiments/feedback_v3/summary/replication.csv)

## V2 四组同场对照与持续更新

[对比报告](../experiments/fourway/对比报告.md) · [学习曲线](../experiments/fourway/figures/learning.png) · [逐趟成绩](../experiments/fourway/summary/cases.csv) · [分组差值](../experiments/fourway/summary/pair_groups.csv) · [复现与核验](../experiments/fourway/README.md)

在下述正常测量实验的 24 个工况上补跑 120 趟并复用 72 趟。四个主方法占 96 趟，其余比较冻结时点和分权。新路线组每方法 12 趟，Fixed-MPC、MHE-MPC、10 s 冻结与持续更新的全程 RMS 分别为 13.36、6.14、7.48、5.85 cm。持续更新的峰值高于 MHE-MPC，按路线均值仅 2/4 条路线全程 RMS 更低。原路线 MHE-MPC 有 3/12 趟中止，四组精度需对齐 9 个共同完程工况，并单列失败。

第 60 s 已有 300 次交互，所有工况均通过首弯的观察时段。相比此时冻结 RL 响应与价值，继续更新使第 2–6 弯长弧 RMS 在原路线从 6.46 降至 3.86 cm（11/12 趟改善），新路线从 13.91 降至 9.56 cm（12/12 趟改善）。新路线后五弯联合达标均为 54/60。两组路线已经观察过。后续 V3 在新路线补做了相同第二弯的经验预算对照。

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

1. 用相同状态和相同可执行动作检验右弯回硬地时，履带、车速、横摆和割台位置预测从哪一步开始偏离。先对比单独耦合和当前融合，再隔离优化后动作改变、速度与实际侧向响应不一致的影响。用不同方向及独立改变左右驱动的试验，区分弯序、方向与驱动不对称。已有越界时间窗只用于复核。
2. 固定新路线、噪声、训练和求解预算，保留 V7.1、V8、V8.1 及同起点分叉。检验首次换地 6 s、6–20 s 持续性、等里程、独立预测、两弯转出、全程、工时与计算成本。保留原有成功案例和弱变化组。现有路线均已观察。跨车型、跨趟和实车仍待验证。
3. 每次项目答复直接展示控制器性能对比图，注明分母、量纲、批次与原始记录路径。没有新记录时标明所用图的实验版本。以独立的“总结”小节收尾。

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
