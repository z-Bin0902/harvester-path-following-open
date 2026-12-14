# 双履带 V7 与 V7.1 复核说明

[图文报告](结果报告.html) · [中文正文](结果报告.md) · [原始索引](记录索引.html) · [全部文件摘要](summary/raw_files.csv) · [V6 基础工作](../action_v6/README.md)

本目录为 fresh_path_following/experiments/uncertainty_v7。独立研究代码，项目默认控制器未变。测量正常，每趟新建学习器，实发命令回写。先看等比例割台 XY 和带符号横偏，再看分段成绩、完程、回带及计算成本。

## 从哪里复核

在本目录执行。静态核验仅用 Python 3 标准库。全量重算使用 NumPy、SciPy、pandas、Matplotlib 和中文字体。仿真沿用 MATLAB R2026b、Optimization Toolbox 和原工程 MEX。工作树外运行时可设环境变量 P 指向有相邻实验的 fresh_path_following。不要启用 Python 的 -O。

~~~sh
python3 -B check.py
python3 -B check.py --raw
python3 -B recompute.py
python3 -B recompute.py --simulate
~~~

依次为成果及链接核验、增加原始文件核验、从现有原始文件重建 107 张 CSV 并逐字节比较和重画 8 张图、在新临时目录从头仿真。最后两条不会写回本实验。重跑仿真时文件头与运行耗时会变化，不要求其文件字节相同。可以用 MATLAB_BIN 选择可执行文件。需要重新渲染本地 HTML 时，先用 Python 执行 inventory.py，再用 Node 执行 node render.mjs，需要 marked，可设 MARKED_PATH 指向 ESM 入口。

原始记录在本机 runs 下，沿用仓库忽略规则。要复算或仿真还需 V6 的 runs/speedtest 中同场 joint 轨迹和 runs/speed_exam 独立动作记录，以及相邻 V2–V6 依赖。完整命令见 [recompute.py](recompute.py)。静态核验只检查已归档的文件和约束，数值复算才会执行 Python 的独立控制审计。

## 两次冻结与边界

1. [V7 主协议](protocol.md) 与 [本地 SHA-256](registered.json) 记录控制代码、方法、开发及留出清单。开发组 dev、tune 和 fork 均使用先前已看过的工况。test 和 longrun 分别 396 与 48 趟。V7 先检验近期修正，调速沿用 V6.1。首次留出后追加的 [同状态复演](balance/replay7.m)、[结构消融](balance/compare.py)、实发序列复算及四种记忆读法均为诊断。
2. 结构简化后，在启动 extra 与 repeat 前另存 [V7.1 协议](slip/protocol.md) 和 [本地 SHA-256](slip/registered.json)。额外 252 与 72 趟。两批独立比较，路线和种子见 [lock7.py](lock7.py)、[lock71.py](slip/lock71.py)。哈希是本地一致性检查，无第三方时间戳。
3. [调度](batch7.m) 和 [追加调度](slip/batch71.m) 只写入新轨迹。训练过程只接收含小噪声的测量、路径、上一拍命令和时间。仿真驱动器拥有真值与切换站点。未来动作测试在整趟结束后从同一起点开分支，没有写回控制器。每个模型可利用本趟前缀，不能利用其他种子或以后的试题。

## 模型与控制接口

[主控制](+uncertainty_v7/Policy.m) 保留 [V5 持续记忆](../memory_v5/+memory_v5/Learner.m)、[V6.1 覆盖](../action_v6/speed/+speed_v6/support.m) 和 [首拍联合规划](../action_v6/+action_v6/geometry.m)。[V7 的耦合估计](+uncertainty_v7/Model.m) 与 [V7.1 的简化估计](slip/+slip71/Model.m) 只参与评估近期修正。它们与快慢模型用同一辆车的测量，预测误差可能相关。

- 状态取横摆角速度 r（rad/s）、横向速度 l、实测履带半差 d、纵速 v、实测两带平均速度 b。速度单位均为 m/s。命令为共同带速 m 和差速半差 u。令 X 为 r、l、d、u、前一半差五个量。9 项基础输入为 X、常数、b−v、m−v、上拍 m−v。V7 加 |d|X 与 (b−v)X，V7.1 只加后者。拟合一步五维状态增量。
- 当前驱动响应指标从 0 开始，每拍把上次值的 55% 和新观察的 45% 相加。新观察为上拍 m 减当前 b，再减 0.45 倍纵速增量。每个历史转移在末端测量到达后入库。以全部历史岭回归为先验，再用指标相似性的高斯权重拟合当前响应，宽度 0.03 m/s，正则为 0.002，常数项 5 倍。回归按原单位计算。该指标会混入加速和转向变化，不能直接解释为已知载荷。
- [在线计算](+uncertainty_v7/evaluate.m) 用上一拍共同命令和 RL 临时提案前 5 步推演。L、S 维持当前纵速，R 同时推演纵速和带速。以下长度用 m。令 D=S−L，投影 g=clip((R−L)D/(D²+ε),0,1)。5 步平均杠杆 h 为查询特征在带正则信息矩阵逆上的二次型。取 a=D²/(D²+0.01²(1+h))，前 5 步按 (1−a)λ+a g 调整，后 11 步仍用 λ。1 cm 是缩放尺度。判别裕量以 cm 表示，为 R 到两端中点的距离除以 √(1+h)，只作分层。杠杆和裕量均未经概率校准。
- 原权重 λ=K+(1−K)E，K 为最近十拍的动作与状态覆盖，E 为长期信息不足程度。V6.1 的速度偏好为 2−0.4 mean((1−K)E) m/s。按 2、1.8、1.6 m/s 三个目标比较后才执行首拍。控制端没有输入 A、B、C 或切换站点。[独立复算](audit7.py) 逐拍校验输入、记忆、计划、权重、限幅与调速，耦合估计按等距检查点和每次切换后 0、1、5、30、100 拍复算。[动作复验](assess.py) 在所有分叉起点再核对提案预测。

| 原始方法名 | 定义 |
|---|---|
| baseNom | V6，速度偏好 2 m/s |
| joint | V6.1，原覆盖权重加联合调速 |
| rate | V7，19 项耦合预测，只改前 5 步 |
| rateSlip | V7.1，14 项耦合预测，只改前 5 步 |
| full | 所有步加全短期修正，调速同 V6.1 |
| rateNom | V7 的动作判断，偏好 2 m/s |
| jointUnion、rateUnion | 按历史相似样本权重和两模型分歧缩减降速量。其余探索方法见 evaluate.m |

## 从表格回到原始轨迹

- [总成绩](summary/groups.csv)、[配对数](summary/pairs.csv)、[每对差值](summary/changes.csv) 以趟为单位。差值为 after 减 before。每组前缀 dev、tune、test、longrun、extra、repeat 后接 _records、_cases、_turns、_events 对应路径、逐趟、逐弯、逐次切换。
- 路径为 runs/组别/r路线号_工况/种子/方法/trajectory.mat，同目录有 outcome.json。示例为 [首次换地轨迹](runs/extra/r6180217_ABA/1101181/rateSlip/trajectory.mat)、[连续组](runs/repeat/r6737713_BABABABABAB/1180109/rateSlip/trajectory.mat) 与 [六路动作](runs/repeat/r6737713_BABABABABAB/1180109/joint/actions.mat)。
- MATLAB 行号从 1 起。trace 对应 names，列 1 为秒，2 为站距 m，3 为实际带符号横偏 m，5–6 为割台真值 XY，16 为实发半差，43–44 为实发双履带命令，62 为计算毫秒。supportLog 每 16 列分别为近期修正权重、临时提案、物理和学习分支的优化计划。decision 列 1–3 为 L、S、R 的 m 值，其后依次为 g、a、归一化分歧、原降速量、实际降速量、h、响应指标、有效权重和、新息、上拍半差、纵速、上拍共同命令。数值从第 22 行起有意义。
- [首批分叉](summary/actions.csv) 和 [追加分叉](summary/repeat_actions.csv) 的 branch 0–4 是固定增量，5 是提案。truth_cm 是位移，none_cm、all_cm、response_cm、slip_cm、used_cm、used2_cm 是相应预测减真值。weight 为原五步平均权重减 0.5。其他方向分数大于 0 表示预计有益。used 和 used2 是混合后预测的评分，不能当作实际控制的开关。[实发复盘](flow7.py) 单独使用之后实际发生的动作序列测量差距，未进入策略。
- [最初的同状态干预](fork.inc) 存在 runs/fork 下，Z 维度为时间、列、分支。[追加干预](balance/branch.inc) 存在 runs/matched 下的 branches.mat，Z 的第四维分别为首次换地、末次软地第一弯与第二弯。两类都核对未修改分支逐行重现原始非计时数据。独立考试见 [记忆读法](exams7.py)、[独立动作](runs/exam/6180217.mat) 和 [V5 计分](../memory_v5/retention.py)。

## 总结

先核对相同历史上的动作方向，再看整趟的闭环误差。控制器提案、实际优化命令、事后实发序列以及独立试题分别计分。V7 与 V7.1 均是本地研究候选。
