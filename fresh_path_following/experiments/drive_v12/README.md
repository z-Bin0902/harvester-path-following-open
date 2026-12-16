# 带速与转向联合规划的代码与复核

[中文图文报告](结果报告.html) · [正文](结果报告.md) · [逐条原始记录](记录索引.html) · [正式计划](protocol.md) · [首次分叉](fork.md) · [拆分参数](parts.md) · [四组对照](interaction.md)

本目录为双履带研究入口。没有更改生产入口。主试验 720 趟，开发 80 趟，原起伏路线复查 48 趟，诊断 420 条。原始轨迹、日志保留在本机。外部校验只能核对仓库中的表、图与代码。运行时仍需同一工作副本中的 decision_v11、latent_v10 和先前的基础库。

## 1　名称与实现

| 文件中的标识 | 报告中的控制方式 | 实现 |
|---|---|---|
| linked | 带速与转向联合规划（持续学习） | 物理与学习两个模型共用平均带速计划和首个转向动作，对两拍转向需求的对数超额量取均方根生成速度参考 |
| freeze | 带速与转向联合规划（60 秒后停止学习） | 满 300 次交互后停止更新两路学习统计、价值和速度学习参数，保持物理估参、当前状态和按情境查询 |
| rl、rlhold | 独立强化学习转向（持续学习、60 秒后停止学习） | 直接执行模型和价值规划所得转向。先用随机小增益起步，未使用物理模型的转向提议 |
| mhe、fixed | 滚动估计转向参数、固定转向参数的模型预测控制 | 同一个受限规划器，用最近十拍拟合横摆增益和偏置或保持参数不变 |
| separate | 目标恒为 2 m/s、带速独立调节 | 同样使用双模型、滑移反馈和学习驱动预测，固定平均带速修正为零 |
| split | 预留转向余量、带速独立调节 | 同主方案速度参考规则，固定平均带速修正为零 |
| kinematic | 仅保留带速对进度的影响 | 保留平均带速对车速和路径进度的影响，取消带速到横向状态、转向到纵速的直接导数 |
| meanrisk | 按平均转向需求联合规划 | 超额量取算术平均，缓和预减速 |

[仿真驱动](trial12.m)负责施加场景和噪声。轮式车未纳入本目录。学习支路基于[转向响应学习](../decision_v11/+joint11/Learner.m)、[速度与价值规划](../decision_v11/+joint11/Core.m)和[带情境的局部驱动响应](../decision_v11/+joint11/identify.m)。快速修正逐拍计算，长期转向和速度回归每 10 个交互重新拟合。12 步价值目标最早第 40 个交互更新，以后每 10 个交互更新。五状态局部模型在每次双模型决策时按当前测量重新查询。

[控制器](+drive12/Policy.m)起步 21 拍使用物理基线，同时学习。随后先在 2 m/s 做前瞻，调用[转向余量与速度参考](+drive12/reference.m)，再形成名义序列。若局部增益固定且曲率随距离线性变化，转向变化需求近似随车速平方变化。对两拍净变化除以每拍可用的 0.105 m/s，取超过 1 的部分的半对数，按两模型近期可信度加权。15 个数的均方根记为 r，速度参考取 max(1.6, 2 exp(−r)) m/s。这是局部近似，不能保证下一拍一定可达。

[动力学线性化](+drive12/linearize.m)利用滚动测量、实发指令和左右驱动误差的三种衰减记忆，预测横摆率、横向速度、实际带速半差、车速和实际平均带速。每个候选动作都能改变未来驱动记忆。[跟踪代价](+drive12/cost.m)同时考虑速度引起的参考曲率与进度改变，按样本支持程度减小远期预测影响。[求解器](+drive12/plan.m)中两条 16 步转向计划共用本拍，另有 10 步平均带速修正，共 41 个变量。相对比例积分调速器的修正和变化率受罚，当前没有独立的全程工时硬约束。左右命令等于平均带速减、加速度半差，平均带速范围 1.3–2.7 m/s，每拍变化不超过 0.09 m/s，半差绝对值不超过 1.05 m/s，每拍变化不超过 0.105 m/s。

## 2　核验与重算

在本目录使用 Python 3.11 及以上版本，关闭优化模式。第一条不需要 MATLAB、科学计算库或本地原始轨迹。第二条增加本机原始轨迹、身份与散列校验。

~~~sh
python3 -B check.py
python3 -B check.py --raw
~~~

重算需要 NumPy、SciPy、pandas、Matplotlib 和中文字体。建议复制源码到临时目录并链接本机记录，这样保留原始汇总。分段重算依赖相邻 decision_v11 中的原始记录。仅重放本轮而没有历史轨迹时，可给 audit12.py 加 --skip-history 跳过历史重算。

~~~sh
export P="$(cd ../.. && pwd)"
here="$(pwd)"
work="$(mktemp -d)"
cp -R +drive12 +parts12 +both12 *.m *.py *.json *.sh *.css *.md *.mjs *.sha256 "$work/"
cd "$work"
mkdir -p figures summary
ln -s "$here/runs" runs
~~~

若从零生成 MATLAB 记录，跳过最后一行软链接。使用本项目已有的 MATLAB、Optimization Toolbox、C++17 MEX 编译环境或本机编译缓存。可按实际位置设置 MATLAB_BIN。主分析只需要 bench 和 test，以下完整链包含开发和诊断。仅在新目录运行。dev 的早期实现等价于使用 2 m/s 常量，不走新增的预减速分支。dev 与 risk 清单是已见的小样本开发对照。用于生成诊断专用驱动的脚本为 fork12.py、separate12.py、interaction12.py，生成后的源码已随目录保存。

~~~sh
bash launch.sh bench 8
bash launch.sh test 8
bash launch.sh repeat 2
bash launch.sh dev 4
bash launch.sh risk 4
bash fork.sh forks 5
bash parts.sh parts 5
bash both.sh combination 4
~~~

从原始轨迹重算汇总与图表。在已装 marked 的 Node.js 环境运行最后一步，可用 MARKED_PATH 指向本机的 marked.esm.js。结果正文对应归档的原始数据，重新运行的计时和文件散列会不同。

~~~sh
python3 -B audit12.py
python3 -B exam12.py
python3 -B aggregate.py
python3 -B score_forks.py
python3 -B score_forks.py --parts
python3 -B score_forks.py --both
python3 -B fig12.py
python3 -B detail12.py
python3 -B evidence12.py
node render.mjs
~~~

[主试验散列](registration.sha256)在四个独立控制器已知完程数后、六个双模型控制器开始前生成。本机记录只用于复核，未做外部登记。三批诊断均在观察到结果后追加，分别使用 fork.sha256、parts.sha256 与 interaction.sha256。不能将同一批起点的多次分叉视为新的车辆。

## 3　数据字典

- [每趟](summary/cases.csv) 的 raw 为本目录相对路径。每趟的 trajectory.mat 与 outcome.json 位于 runs/批次/工况/路线/种子/控制器/。记录中的 trace 以 names 对应列顺序，位置、站距和横偏用 m，速度用 m/s，时间用 s。汇总表中的误差均为 cm。全程误差字段只对完程有值。切换后固定距离窗每 0.1 m 插值。跨趟比较不按轨迹长度加权。
- [各组汇总](summary/performance.csv) 中 cm 为六种方法共同完程的 36 趟。full_cm 用各自完程的样本，分母不等时不可直接排名。stable 在每趟表仅指首次切换。[事件表](summary/events.csv)保留全部切换。[配对差值](summary/paired.csv)中误差和时长均为左侧方法减对照，负数代表更小。time_pct 为各自用时差除以该起点对照用时再乘 100。[汇总](summary/effects.csv)按工况、路线和种子拆开。
- drive 按 MATLAB 列号 1–8 是名义及最终平均带速、状态码、目标、迭代次数、上拍平均带速、基线和最终转向。9–18 为名义平均带速，19–28 为优化后平均带速，29–38 为样本杠杆值，39–48 为预测纵速，49–58 和 59–68 为计划变化方向上的纵速和横摆预测一阶变化，69–78 为混合纵速预测。choices 依次保留速度参考、物理模型可信度、15 个超额量和起始目标。可信度不等于实际转向权占比。
- [独立计算复核](summary/predictions.csv)在 432 趟双模型正式试验每趟取 35 个时点，从历史命令和测量重建局部响应及名义轨迹，再用非线性推进的中心差分校验所选方向上的预测导数。总计 15,120 个时点，对比浮点绝对容差 0.000003，加相对容差 0.00000002。它不验证真实车辆模型是否准确。
- [固定动作测验](summary/learning.csv)用独立测验轨迹，持续或停止学习的两种独立控制考查三维响应模型和预测车速，双模型方法考查五维驱动预测。只评估未来一秒的侧向位移，不能替代割台闭环成绩。测试动作固定平均带速 2 m/s，尚未覆盖所有纵向候选。
- [分叉复核](score_forks.py)逐点比较加载前缀、首次改变地面时的动作、下一拍响应和整段噪声。诊断只在仿真驱动中选择时刻。hold_drive 停止加驱动样本，hold_rl 停止强化学习和调速斜率更新，hold_mean 去掉平均带速优化，change_ref 改用均值。hold_fast、hold_slow、hold_slope、hold_value、hold_both 依次表示保留近期修正、长期转向映射、速度斜率、价值权重及两组转向参数。详情见[四格对照](summary/factorial.csv)。

## 总结

先查正式试验、共同完程精度与回带，再核对阶段误差、工时和分叉结果。原始控制器入口、既有记录与本次诊断分开保存。
