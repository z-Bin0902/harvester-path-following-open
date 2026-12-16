# 项目概览与代码入口

研究目标是一套不挑底盘、只需要少量运动学与低阶先验的通用在线强化学习核心。接入后轮转向轮式、差速双履带或单侧制动双履带时，学习核心、初始先验、动作接口和参数都相同。起步先由低阶物理基线控制并同步学习，尽早建立对车辆和地面耦合响应的预测能力，随后继续适应加载、换地和未知下层转换。精度、作业效率、所需秒数与有效交互必须同时报告。

## 最新研究入口　从同一段历史预测不同动作与闭环结果

[统一隐状态学习图文报告](../experiments/state_v15/结果报告.html) · [中文正文](../experiments/state_v15/结果报告.md) · [控制器名称与复核](../experiments/state_v15/README.md) · [本机轨迹索引](../experiments/state_v15/记录索引.html)

上位机每 0.2 秒给出期望前进速度与偏航角速度。下层在收到新请求前保持上次命令。后轮转向轮式、差速双履带和单侧制动双履带共用相同的学习核心、先验与约束。上位机只读导航位置、航向、车身速度和自己实际下发或保持的请求。路径预瞄和速度反馈调速，模型预测控制规划转向。内部状态根据运动响应区分连续转向、累积和释放，时间差分价值学习修正终端代价。候选族参考了两种模拟转换，实际车辆的下层实现未知。每趟零样本、非零初速。只在独立仿真目录研究，默认控制器不变。

[统一接口](../experiments/state_v15/public.hpp) · [上位机](../experiments/state_v15/core.cpp) · [隐状态辨识](../experiments/state_v15/latent.hpp) · [候选规划](../experiments/state_v15/replan.cpp) · [预测复核](../experiments/state_v15/validation.hpp) · [闭环干预](../experiments/state_v15/closed.hpp)

本轮正式仿真 3,924 趟，含重复对照。目标 1.2 m/s，较缓四弯按证据调权的隐状态与价值持续学习各完程 24/24。依次为后轮转向轮式、差速双履带、单侧制动双履带。全程横偏均方根 5.21、3.81、14.96 cm，学习 60 秒停更为 8.69、8.94、17.21 cm。出口回带 94、79、13 次，每种 96 个。加载后 6–20 秒持续保持 ±5 cm 为 0、8、0 趟，各 24 趟。原尺度急弯轮式 21/24 完程。轮式较缓四弯移动窗估计加模型预测控制为 4.23 cm，按证据调权的回退主要发生在起步 4 秒以后。

单侧制动的累积转换在 8 秒、40 次交互后，两秒航向预测绝对误差由平滑模型的 4.34° 降至 0.71°。同样按证据调权，加入隐状态及候选重规划使较缓四弯全程误差从 17.97 降至 14.96 cm，21/24 对改善。换软地后第三、四弯转出均回退。关闭价值学习为 14.43 cm，不能把响应辨识的收益全部归给强化学习。

新参数滞回转换下，前 4 秒采用先验、之后只用平滑响应与价值学习完程 23/24，直接使用隐状态 12/24，先复核预测再使用为 15/24。在复核方案允许参与且首拍不同的 635 次同状态分叉中，照计划执行 3.2 秒平均改善 6.40 cm，逐拍重算却平均恶化 1.76 cm。前一种检验改善超过 1 cm 的 284 次中，105 次在闭环里恶化超过 1 cm。按起点平均也有同方向回退。未证明能通用于不同下层或实车。

下一步优先检验当拍能否判断换用某套控制方式后，随后逐拍闭环的跟踪代价是否更小。用历史请求和测量学到的内部状态、候选动作、未来曲率、动作覆盖与模型分歧条件化价值估计。先比较固定速度、固定转向计划和冻结更新的同状态干预，分清导致闭环反转的因素。在线只用实发历史，仿真分叉仅用于评估。用留出参数和路线复核新滞回完程、软地双弯转出、硬地加载持续跟踪、起步秒数与交互以及工时。不要按车型、地面真值或弯号写规则。

[性能](../experiments/state_v15/figures/performance.png) · [路径与横偏](../experiments/state_v15/figures/path.png) · [预测](../experiments/state_v15/figures/learning.png) · [后续价值](../experiments/state_v15/figures/value.png) · [转换差异](../experiments/state_v15/figures/conversion.png) · [同状态对比](../experiments/state_v15/figures/decision.png) · [案例](../experiments/state_v15/figures/forks.png)

## 历史研究入口　统一上位机的速度与角速度请求

[统一上位机控制图文报告](../experiments/motion_v14/结果报告.html) · [中文正文](../experiments/motion_v14/结果报告.md) · [复核说明](../experiments/motion_v14/README.md) · [本机记录索引](../experiments/motion_v14/记录索引.html)

上位机输出期望车身前进速度（m/s）与偏航角速度（rad/s），下层收到新命令前保持上一条。请求与车辆实际运动分开。底层的电流、履带开关和方向盘目标角是内部实现。不要假定命令被理想执行或拍内自动释放。没有可靠的左右带速反馈。实际下层转换还不清楚，本地模拟映射和参数均未经实车验证。

参考路径与导航位置、航向和车速 → 结合实际下发历史学习整体响应与后续代价 → 调节前进速度、规划角速度 → 只发当前一对请求 → 未知转换、延迟、车辆与地面相互作用 → 新测量。上位机不读底盘标签、液压量、履带速度、后轮角或真实切换事件。执行器影响包含在端到端的运动响应里，先不单设执行器学习模块。

[公共命令和测量](../experiments/motion_v14/public.hpp) · [学习与决策核心](../experiments/motion_v14/core.cpp) · [基于时间差分的价值学习](../experiments/motion_v14/math.hpp) · [模拟车辆与下位机](../experiments/motion_v14/plant.hpp) · [同状态分叉](../experiments/motion_v14/sim.cpp)

每 0.2 秒一拍，4 秒起步基线提供 20 次交互。较缓四弯、目标 1.2 m/s，每种底盘各 24 个起点。在相同状态预测 6 条未来动作，第 4 秒时航向变化预测比先验更准的起点依次为 22、18、2 个。持续学习与同结构 60 秒停更在三种底盘均全部完程，横偏均方根分别为 4.36 对 8.57、3.71 对 8.81、18.85 对 18.84 cm。持续学习回带为 96、84、5 次，各 96 个出口，加载后 6–20 秒持续达标为 0、8、0 趟，各 24 趟。

顺序始终为后轮转向轮式、差速双履带、单侧制动双履带。原尺度急弯轮式 21/24 完程。单侧制动的全程误差在软地 10/12 改善、硬地仅 1/12 改善。更换未知开关转换对两秒航向的影响可远大于本次 8% 速度标定差异。按近期预测误差组合初始和学习模型未稳定解决问题。价值学习的独立贡献尚未证实。当前为仿真、有初始车速、固定粗先验，每趟无已学样本，不能声称已实现任意底盘的几秒接管或实车安全。

## 历史研究入口　液压命令与持续学习

[液压命令与在线学习图文报告](../experiments/valve_v13/结果报告.html) · [中文正文](../experiments/valve_v13/结果报告.md) · [复现与控制器名称](../experiments/valve_v13/README.md) · [逐趟原始记录](../experiments/valve_v13/记录索引.html)

这一阶段把履带前进阀电流、三态开关及通电持续时间和轮式方向盘目标转角直接作为控制器输出，检验了底层敏感性。后续研究已将它们归入下层。

该阶段的仿真闭环为参考线与导航位置、航向、车身速度 → 按实发历史学习转向和速度响应，估计后续代价 → 履带联合规划前进电流与开关时长，轮式规划方向盘目标角 → 下发并记入历史 → 带延迟的模拟执行器和底盘响应 → 下一次测量。每 0.2 秒一次，轮式纵向沿用原调速环。没有读取带速、后轮角、载荷真值或真实液压状态，没有接入旧仲裁器。只在模拟器验证，默认入口不变。

[命令和反馈类型](../experiments/valve_v13/api.hpp) · [在线响应、价值与控制](../experiments/valve_v13/policy.hpp) · [前进电流与车速](../experiments/valve_v13/drive.hpp) · [模拟液压环节](../experiments/valve_v13/hydraulic.hpp) · [锁止](../experiments/valve_v13/lock.py) · [最短有效动作](../experiments/valve_v13/minimum.py)

单侧锁止且 20 毫秒通电有效时，目标 1.2 m/s，持续在线学习与相同控制器 60 秒后停止学习均完程 48/48，割台横偏均方根 2.776 与 4.151 cm，39/48 对改善，其中软地 24/24、硬地 15/24。出口回带 191 与 142 次，各 192 个出口。持续学习组加载后 6–20 秒持续达标仅硬地 1/24、软地 5/24。只学车辆响应的方案为 2.756 cm，后续代价学习的独立收益未证实。

## 研究边界与主实验

默认导航和车载测量正常，允许小幅随机噪声。主要考察控制器不了解的动力学及其变化，包括质量、地面附着、驱动滞后和转向不对称。每次都要回答精度、所用秒数、真实交互和参数更新次数，并检查突变后能否恢复、跨路线能否重复。仿真器掌握载荷和地形，控制器只使用路径与当时可取得的测量、候选和动作历史。

[正常测量双履带实验](../experiments/normal_measurement_v2/结果报告.md)用 [独立入口](../experiments/normal_measurement_v2/normal_trial.m) 调用 [track_nav](../tests/dualtrack/track_nav.m) 正常档。X、Y 噪声标准差各 4 mm，航向 0.0014 rad。保留 shifted 车辆和 adverse 地面，加载 200 → 2100 kg，再卸回 200 kg。与原 E4 的退化测量记录分开统计。当前为仿真参数，尚无田间标定。

## 历史研究入口　带速与转向联合规划

[带速与转向联合规划图文报告](../experiments/drive_v12/结果报告.html) · [中文正文](../experiments/drive_v12/结果报告.md) · [控制器名称和复核](../experiments/drive_v12/README.md) · [本机原始记录](../experiments/drive_v12/记录索引.html)

该阶段研究双履带在大失配环境下用自身历史响应做连续联合决策。实际命令与新测量 → 滚动估计物理模型、学习车辆响应和后续代价 → 推演候选动作下的驱动记忆、横摆与车速 → 在转向约束下共同求解平均带速和转向半差 → 仅执行第一步并回写两条支路。前 21 拍用物理支路起步。研究代码位于 [Policy.m](../experiments/drive_v12/+drive12/Policy.m)、[linearize.m](../experiments/drive_v12/+drive12/linearize.m)、[plan.m](../experiments/drive_v12/+drive12/plan.m)。

| 对外名称 | 如何转向与调速 |
|---|---|
| 带速与转向联合规划（持续学习或 60 秒后停止学习） | 物理和学习模型共用第一个转向动作，两侧履带的平均速度与速度半差同时求解 |
| 独立强化学习转向（持续学习或 60 秒后停止学习） | 学习器从首拍直接转向，车速由独立调速器维持 2 m/s 目标 |
| 滚动估计转向参数的模型预测控制 | 最近十拍估计增益、偏置，受限模型规划转向，单独调速 |
| 固定转向参数的模型预测控制 | 物理转向参数固定，其余约束及调速方式相同 |

几种方法都不是跨趟训练。停止学习时保留已有知识，状态测量和查询仍继续。当前被控对象、独立支路和早期仲裁方法须分清。新路线的完整成绩和未达标项目见[当前状态](CURRENT_STATUS.md)。

## 先前三档选速的双模型控制与独立强化学习

[本次图文报告](../experiments/decision_v11/结果报告.html) · [中文正文](../experiments/decision_v11/结果报告.md) · [逐场对照](../experiments/decision_v11/逐场对照.html) · [复核说明](../experiments/decision_v11/README.md) · [全部原始路径](../experiments/decision_v11/记录索引.html)

目前应区分两种控制。独立 RL 直接执行由在线响应和 12 步价值学习得到的计划。双履带联合控制用 MHE-MPC 支撑前 21 拍，随后分别对三种目标速度传播左右驱动记忆，求解物理模型与学习模型共用的首个转向动作。转向余量按错过一步后仍无法追回的动作偏差计价。联合结果含纵向控制、MHE 和状态预测，不宜写成独立 RL 的成绩。各趟随机冷启动，只有同一趟内的知识保留。

从 [Policy.m](../experiments/decision_v11/+joint11/Policy.m)、[在线辨识](../experiments/decision_v11/+joint11/identify.m)、[状态预测](../experiments/decision_v11/+joint11/predict.m) 和 [控制优化](../experiments/decision_v11/+joint11/geometry.m) 阅读实现。测试端 [履带](../experiments/decision_v11/trial11.m) 和 [轮式](../experiments/decision_v11/wheel11.m) 负责车辆、测量、失配及记分。轮式只验证重置后的独立分支，需用实测后轮角做转向映射。最新确认结果及未解决的反向转出、工时问题见 [当前状态](CURRENT_STATUS.md)。

## V2 控制周期内发生了什么

| 每 0.2 s 的操作 | 使用的信息和产生的量 | 实现 |
|---|---|---|
| 更新状态与响应 | MHE-MPC 用测量校正预测。RL 支路用上拍实发命令与本拍测量积累转移，每十个有效转移更新一次递推最小二乘响应模型 | [基线](../src/+adaptive_shared/LowPriorBaseline.m) · [在线学习器](../tests/dualtrack_value/ValueTrack.m) |
| 生成两条转向方案 | 基线给出 13 拍计划。RL 用在线响应模型和 12 步时序差分价值估计，规划 28 拍。价值更新需先积累足够的目标样本 | [RL 观测与规划](../src/+adaptive_shared/ShadowValueRL.m) |
| 重放刚走过的 2 s | 用窗首已知的两个模型和当时状态，回放最近 10 拍实际命令。横偏、航向、横摆率、割台侧速的归一化预测误差决定两个模型各占多少评分权重 | [仲裁器](../experiments/counterfactual_v2/+counterfactual_v2/Controller.m) |
| 预测前方 3.2 s | 两候选各取前 13 拍并保持末值到第 16 拍。评估 0/8 到 8/8 的九档目标 RL 权限，模拟权限渐变和二阶执行器限速滞后。评分考虑沿程割台横偏、末端横偏和末端横摆率短缺 | [预测内核](../experiments/counterfactual_v2/cf_rollout.cpp) · [评分协议](../experiments/counterfactual_v2/protocol.md) |
| 只下发当前拍 | 按实际权限混合第一步命令，按工况开关施加条件探测并限幅。两分支都记住实际下发量，下一拍继续估计与学习 | [闭环与同状态分叉](../experiments/counterfactual_v2/counterfactual_trial.m) |

日志中 `physicalWeight` 是物理模型在预测评分中的占比，`alpha` 是 RL 在本拍转向中的占比。探测开启时，可用两个候选、`alpha` 和实际注入的 `probeDelivered` 重建 `command`。`actual` 来自执行器响应。轮式角度用 rad，双履带半差用 m/s。

**学习的起点和边界。** V2 每趟都从头初始化学习器，初始弱反馈项依种子取样，模型和价值随本趟实际转移更新。车辆、估计器和学习器状态连续通过同趟所有弯道。归档的 PPO15 属于较早的独立策略研究。当前履带实验的初始响应和价值参数为零。前 20 次交互由基线转向，随机弱反馈没有直接下发。响应首次更新在第 10 次交互，价值首次在第 40 次。关闭探测的冻结对照只停止这两项更新，保留速度预测、基线估计、规划与实发动作回写。[学习预算与对照](../experiments/normal_measurement_v2/protocol.md)

## 双履带 V3 研究候选

[原型](../experiments/feedback_v3/+feedback_v3/Policy.m) 继承 V2 的测量入口、在线学习和实发动作回写。以实测横摆、割台侧速、履带半差和上拍动作统一两个模型的输入。用历史回放误差为两模型加权。[受约束规划](../experiments/feedback_v3/+feedback_v3/solve.m) 让两个模型共用当前转向，后续 15 拍允许各自纠偏，每拍检查幅值和增量。下一拍用新测量重算。首拍可限于两提案区间，区间约束自身的收益尚未得到验证。

[联合调速](../experiments/feedback_v3/+feedback_v3/velocity.m) 由平均履带指令与实测车速变化估计局部响应，用相同的速度环约束比较三个速度目标和对应的转向动作。模型不读取地面、换载时刻或车辆真值。V3 连续解中的 `alpha` 是权限记忆。若两提案不同且求解限制在提案之间，以 `(command-uBase)/(uRL-uBase)` 计算等效占比。两提案相同时该比例不可辨识。调速时必须同时看两侧平均指令、实际车速、半差和割台轨迹。

[留出试验](../experiments/feedback_v3/结果报告.md) 检查完程与共同完程误差、联合达标、耗时、冻结更新与同状态经验快照。留出 4 路线 × 3 种子，联合版完程 12/12、联合达标 69/72。首弯确认时刻和相同第二弯所需的经验预算分别报告。当前默认 V2 不变。

## 双履带 V4 研究候选

[控制器](../experiments/capacity_v4/+capacity_v4/Policy.m) 继承 V3 的首拍反馈与动作回写。V3 第六弯出现过两提案同时触限。V4 从割台的运动几何和速度闭环入手，保留相同的执行器约束，默认 V2 入口不变。

- [路径投影](../experiments/capacity_v4/+capacity_v4/geometry.m) 以车身纵速 v、割台侧速 l、相对航向 h、左正横偏 e 和曲率 κ 计算里程变化率 (v cos h − l sin h)/(1 − κe)，横偏变化率为 v sin h + l cos h。每拍据此重采样曲率并在路径附近线性化。
- [转向响应](../experiments/capacity_v4/+capacity_v4/governor.m) 用过去 2 s 的实发半差与实测横摆率估计局部增益，用前方 1 s 的路径需求与所估能力之比得到 ρ，限在 0–1。它是控制参考量，不能作为物理上界。
- [速度环预报](../experiments/capacity_v4/+capacity_v4/preview.m) 与实际速度控制都使用 v + ρ² max(平均实测带速 − v, 0) 作反馈，避免转向紧张时仍持续追赶车身速度。路径预测保留真实测得的车身速度。价值学习与响应学习可独立冻结。
- [同状态经验试验](../experiments/capacity_v4/experience.m) 区分采集时长和完成验证所需时间。[逐弯分叉](../experiments/capacity_v4/diagnostics/isolate.m) 从同一入弯状态比较 60 s 响应、弯前响应和弯内更新，固定同一份价值参数。该分叉是留出后诊断。V4 在 24/24 个新工况降低了相对 V3 的全程 RMS，持续更新对 60 s 冻结仅 8/24 更准。[结果与边界](../experiments/capacity_v4/结果报告.md)

## 双履带 V5 长期动力学与短期修正

[学习器](../experiments/memory_v5/+memory_v5/Learner.m) 继承 ShadowValueRL。[仿真驱动](../experiments/memory_v5/memory_trial.m) 沿用 V4 的首拍共享、速度反馈与受约束预测。长期回归以过去状态、两次实发半差、常数项及其与滑移线索的乘积拟合下一拍响应。滑移线索取平均带速减车速，除以 0.25 m/s 后经 tanh 压缩。每 10 个实际转移求解一次长期矩阵。短期回归按 0.90 衰减，逐拍拟合相对当前读取的长期模型的偏差。[公式与方案名称](../experiments/memory_v5/README.md)

两种写入策略共用前 60 s。anchor 保护起步时学到的系数，查询和短期修正仍变化。adaptive 继续积累长期统计。前者在长时重复作业中平均跟踪更准，后者可以把第二种地面的响应也保留下来。两者均为独立研究入口。长期、短期和当拍部署分别保存在 memoryLog 和 paramsLog。继承的 modelUpdates 是十拍时钟，不能直接当作实际长期写入次数。

[独立测验](../experiments/memory_v5/retention.py) 在同一实发历史下检查遗忘，另用当拍部署矩阵评价适应时间。[反事实对照](../experiments/memory_v5/diagnostics/score_repeat.py) 复演到相同状态后分别替换长期矩阵、关闭短期修正。保留旧知识、当前能否正确取用和实际闭环误差分别报告。[V5 研究报告](../experiments/memory_v5/结果报告.md)

## 双履带 V6、V6.1 动作适用性与速度协调

新研究入口是 [action_v6](../experiments/action_v6/README.md)。保持 V5 的长期写回与短期在线拟合。[查询动作](../experiments/action_v6/+action_v6/support.m) 用当拍提案预测 16 个状态，比较最近 10 个实发样本的半差、增量、实际履带半差及横摆率，再结合长期回归杠杆，逐拍确定近期修正权重。[联合规划](../experiments/action_v6/+action_v6/geometry.m) 在每阶段使用相应响应。首拍保留绝对和增量约束，允许超出两支路提案之间的区间。请查看左右命令和 supportLog，旧 alpha 不表示这里的实际权限。

原 V5 在参考曲率降低后提前撤去速度反馈里的转向影响。V6 继续考虑滞后的实发转向占用。[V6.1](../experiments/action_v6/speed/+speed_v6/Policy.m) 用两类记忆都缺少证据的程度调整速度偏好。独立的[历史残差研究](../experiments/action_v6/risk6.py)只用当拍以前已经完整走过的窗口估计哪种动作可能受益，未闭环部署。

[图文结果](../experiments/action_v6/结果报告.html)从等比例轨迹和带符号横偏开始。请分别看末次软地长弧末至完整掉头末的转出、换地后的 6 s 窗、完整掉头后的正式回带与独立动力学考试。V6.1 的首次硬地过渡误差明显降低，初到软地仍有短时越界。整套改进的主要证据来自转向与速度配合，单独的动作覆盖权重效果较小。

## 双履带 V7 与 V7.1 的动作判断

[控制器](../experiments/uncertainty_v7/+uncertainty_v7/Policy.m) 继承 V6.1 的速度和转向联合规划。每拍在实发和测量回写后，另用[耦合模型](../experiments/uncertainty_v7/+uncertainty_v7/Model.m)学习横摆、横向速度、履带半差、车身纵速及两带平均速度的变化。同一动作分别由长期模型、叠加全部近期修正的模型和耦合模型推演 1 s。[判别](../experiments/uncertainty_v7/+uncertainty_v7/evaluate.m)利用耦合预测在两端之间的位置与样本支持程度，连续修正原计划前五步的短期模型权重。此权重不等于 RL 的转向占比。

[V7.1](../experiments/uncertainty_v7/slip/+slip71/features.m) 将 19 个特征简化为 14 个，保留带速与车身速度差相关项。两批新路线均显示末次软地第一弯转出改善，下一弯存在回退。固定动作的判断明显改善，但临时提案和最终实发半差不同。后续 V8 检验了优化后动作和预测状态的作用。[完整结果](../experiments/uncertainty_v7/结果报告.md) · [运行与复核](../experiments/uncertainty_v7/README.md)

## 双履带 V8 与 V8.1 按未来动作和状态调用记忆

V8 在[首轮优化](../experiments/lookup_v8/+lookup_v8/Policy.m)后，沿学习支路计划和选中的共同速度目标推演 1 s 的车辆状态。[逐步查询](../experiments/lookup_v8/+lookup_v8/update.m)依据预计带速与车身纵速之差取出长期响应，重评短期修正，并按当前状态与动作的数据覆盖程度融入横纵耦合模型的局部响应。保持原速度偏好和动作限制，复算一次，只执行当前命令。前五步查询的系数按预计状态变化，后十一步沿用原规划结构。

[V8.1](../experiments/lookup_v8/speed/+sync8/Policy.m) 在复算时让两支路的位置和曲率预测也使用上述耦合模型预计的纵速，数据支持弱时更多保留原速度预测。实发动作和新测量仍回写两边。没有给控制器地面、换地时刻或弯号。首批、独立复验和事后复查分别报告。控制器性能图、逐趟差异和持续性必须同时核对，当前默认入口不变。

[V8 与 V8.1 图文报告](../experiments/lookup_v8/结果报告.html) · [中文正文](../experiments/lookup_v8/结果报告.md) · [程序与复算](../experiments/lookup_v8/README.md) · [原始轨迹](../experiments/lookup_v8/记录索引.html) · [换地持续性图](../experiments/lookup_v8/figures/sustained.png)

## 双履带 V9 的近期动态与规划干预

[回归](../experiments/consistency_v9/+history9/conditional.m)在 V8.1 的 14 个量上，加入上一个完整转移的横摆率、车身纵速、实发速度半差和共同带速命令的变化。[解算](../experiments/consistency_v9/+history9/Policy.m)先比较三档速度的可行计划，再沿首轮计划 [推演](../experiments/consistency_v9/+history9/update.m) 各步的驱动状态。第 1 步读实测增量。第 2–5 步把预计横摆变化与转向增量写入 [约束优化](../experiments/consistency_v9/+history9/geometry.m)，纵向变化沿预览传播。V9 只在复算的前 1 s 学习支路直接采用局部响应。几何投影仍按查询的样本支持度融合纵速。用标准融合与直接调用、原输入与多一拍历史做四种配对。所有方法在线学习，默认控制入口不变。

[分项干预](../experiments/consistency_v9/contrast/+split9/align.m)用同一首轮计划，将预计响应、改变命令时的响应灵敏度与几何车速分开交换。软地换地收益和左转回退都随原计划上的预计响应改变而出现。下一步应在不同未来动作下检验近期修正对多步响应的偏差、时效和控制后果。左右方向及换地时刻仅供评分。

[V9 图文报告](../experiments/consistency_v9/结果报告.html) · [中文正文](../experiments/consistency_v9/结果报告.md) · [复核说明](../experiments/consistency_v9/README.md) · [原始记录索引](../experiments/consistency_v9/记录索引.html) · [逐对比较](../experiments/consistency_v9/summary/pairs.csv) · [同状态干预图](../experiments/consistency_v9/figures/split.png)

## 双履带 V10 系列的内部动力学与速度选择

V10 在 V9 的实验架构内将一拍增量输入换成因果的左右履带驱动记忆。根据实际下发的左右命令和已完成区间平均带速的差更新三个时间尺度。用既有转移估计两侧读出，结合原始 14 个耦合特征，先从全趟历史再从相似工况估计增量响应。预演时将每个候选动作、预计车速、带速和驱动记忆一起向前推。整个规划仍为 16 步、3.2 s，仅执行本拍。仿真真值独立记录供离线核对。

V10.1 保留前 5 步，从第 6–10 步按整段动作状态在历史数据中的覆盖度调节长预测的贡献。V10.2 把各速度方案逐档复算，用计划整体延后一拍时的代价评估转向余量。V10.3 在每个可能错过的动作之后允许按执行器变化率上限追赶。后两版仅在速度比较时评估假设，仿真中的命令仍按原流程正常执行。所有候选都保留 MHE、在线响应和价值更新。策略不接收真实载荷、换地时刻、路段标签或未来实发动作。

[在线状态辨识与递推](../experiments/latent_v10/+horizon10/update.m) · [V10.1 并行预演](../experiments/latent_v10/followup/+trust10/geometry.m) · [V10.3 限速恢复](../experiments/latent_v10/recovery/+recover10/geometry.m) · [实发历史的独立重算](../experiments/latent_v10/state10.py) · [同前缀闭环核验](../experiments/latent_v10/diagnostic/compare10.m)

[V10 系列图文报告](../experiments/latent_v10/结果报告.html) · [中文正文](../experiments/latent_v10/结果报告.md) · [复核说明](../experiments/latent_v10/README.md) · [原始记录索引](../experiments/latent_v10/记录索引.html) · [逐趟配对](../experiments/latent_v10/summary/pairs.csv) · [内部状态检验](../experiments/latent_v10/figures/force.png)

## 各阶段证据如何对应

| 定位 | 包含的研究 | 从这里读取 |
|---|---|---|
| 历史基线 | Fixed-MPC、定版 MHE-MPC、PPO15、三拍误差融合与后续跨工况在线学习，文件按各轮实验归档 | [历史总览](../../legacy_archive/README.md) |
| V1，共享控制分支及同场基线 | 266 趟、902 个计划出口；含单支路、固定 50%、三因子动态权限等。V2 复用相同物理模型和相关比较臂 | [V1 报告](../results/adaptive_shared_v1/结果报告.md) |
| V2，原仲裁对照 | 62 趟新方案及 12 趟旧规则复演。轮式默认仅预测仲裁。双履带原 E4 采用退化测量，另有微探测开关 | [当前成绩](CURRENT_STATUS.md) · [V2 报告与图](../experiments/counterfactual_v2/结果报告.md) |
| V2，正常测量与大失配 | 双履带 192 趟，8 种方案。配对原路线与独立新路线分别评价。含 48 个加卸载分叉、360 个降权分叉 | [报告与图](../experiments/normal_measurement_v2/结果报告.md) · [原始索引](../experiments/normal_measurement_v2/summary/evidence_index.csv) |
| V2，持续更新与 MPC 对照 | 双履带新增 120 趟，复用正常测量中的 72 趟。比较两种纯 MPC、限时学习与持续更新，另做分权和冻结时点对照 | [四组报告](../experiments/fourway/对比报告.md) · [记录索引](../experiments/fourway/summary/evidence.csv) |
| V3，双履带首拍反馈与联合调速 | 开发、留出与经验快照共 1,068 条评分记录，另有 24 条干预与 276 条复演 | [实验说明](../experiments/feedback_v3/README.md) · [原始索引](../experiments/feedback_v3/summary/records.csv) |
| V4，割台预测与转向能力 | 792 趟新增、72 趟复用，含留出 21 种方案 × 24 个工况。等预算采集、同状态分叉和复演另计 | [实验说明](../experiments/capacity_v4/README.md) · [原始索引](../experiments/capacity_v4/summary/records.csv) |
| V5，保留与适应 | 216 趟开发、888 趟留出、72 趟连续作业，另有 912 条事后分叉和 12 份独立动作记录 | [主索引](../experiments/memory_v5/summary/records.csv) · [长时索引](../experiments/memory_v5/summary/long_records.csv) |
| V6 与 V6.1，动作适用性和换地调速 | 1,470 趟，含开发、原例复查和各批独立检验。另有 384 条闭环分叉、192 条命令回放、两批独立动作试题 | [结果报告](../experiments/action_v6/结果报告.md) · [原始索引](../experiments/action_v6/记录索引.html) |
| V7 与 V7.1，近期修正适用性 | 开发 280 趟，首批 444 趟，追加新路线 324 趟。另有 1,128 条闭环分叉，164,628 条 1 s 动作分支 | [结果报告](../experiments/uncertainty_v7/结果报告.md) · [原始索引](../experiments/uncertainty_v7/记录索引.html) |
| V8 与 V8.1，动态调用动力学和车速预测 | 开发 84 趟、首批 588 趟、独立复验 216 趟、已见复查 132 趟。1,008 条闭环分叉，1,012,000 条 1 s 动作分支 | [控制器性能图](../experiments/lookup_v8/figures/performance.png) · [结果报告](../experiments/lookup_v8/结果报告.md) · [原始记录](../experiments/lookup_v8/记录索引.html) |
| V9，历史增量与规划响应 | 开发 48 趟、新路线 408 趟。108,363 条 1 s 动作分支、4,032 条同状态闭环分支，后两组干预为事后诊断 | [性能图](../experiments/consistency_v9/figures/performance.png) · [结果报告](../experiments/consistency_v9/结果报告.md) · [原始记录](../experiments/consistency_v9/记录索引.html) |

从外接工程或历史副本迁入时，可用归档的 [FUSION_IMPLEMENTATION.md](../../legacy_archive/fresh_path_following/docs/FUSION_IMPLEMENTATION.md) 追溯早期融合实现，用 [EXPERIMENT_MATRIX.md](../../legacy_archive/fresh_path_following/docs/EXPERIMENT_MATRIX.md) 查原始实验设计。归档的 HANDOFF_NEXT_TASK 和 RL_AGENT_HANDOFF 记录的是各自阶段的下一步。当前控制器入口见上表，当前任务见活动目录下的接手提示词。

## 阅读成绩时的四个分母

1. **每趟的精度。** 先对这一趟某阶段的真实割台横向误差求 RMS，再等权平均各趟。G–J 两弯合计使用该趟两段长弧的全部有效采样。轨迹图的 XY 等比例，误差图保留正负号。
2. **每个计划出口的恢复。** 从完整掉头结束观察 6 s，窗末连续处于 ±5 cm 至少 1 s 才算持续回带。没有到达或没有走全窗口的出口仍占分母。长弧出口与完整掉头结束各有独立里程。
3. **每次同状态短分叉的局部效果。** 从同一车辆、控制器、估计器状态出发，保持同一噪声和载荷，实际驶过随后 3.2 s。当前判据为立即降权相比暂缓 1 s 使 RMS 增加超过 1 cm。事件嵌套在路线和种子内，各规则触发的事件数不同。[逐弯表](../experiments/counterfactual_v2/summary/turns.csv) · [逐事件表](../experiments/counterfactual_v2/summary/withdrawal_forks.csv)
4. **从冷启动到确认表现的趟数。** 逐趟记录起步首次连续 1 s 在带、首次长弧 RMS ≤11.5 cm 且完整掉头后 6 s 窗末持续回带的确认时间、交互和更新次数。六弯全部通过的趟数另外统计。变载恢复从变载时刻重新起算 6 s，另做保持原载荷的同状态对照。[逐趟成绩](../experiments/normal_measurement_v2/summary/cases.csv) · [变载对照](../experiments/normal_measurement_v2/summary/shocks.csv)

新会话从[可复制的接手提示词](PROJECT_CONTINUATION_PROMPT.md)开始。
