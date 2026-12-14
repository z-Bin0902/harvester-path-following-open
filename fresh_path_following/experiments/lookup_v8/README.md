# 双履带 V8 与 V8.1 复核说明

[图文报告](结果报告.html) · [正文](结果报告.md) · [控制器性能](figures/performance.png) · [软地持续性](figures/sustained.png) · [按路线查原始轨迹](记录索引.html) · [原始文件摘要](summary/raw_files.csv)

本地目录为 fresh_path_following/experiments/lookup_v8。独立仿真实验，未改项目默认入口。沿用相邻的 V2–V7.1 代码和同一测量条件。建议先看原向与镜像的等比例割台 XY、横偏、实发半差和速度，再查看各分母。原始轨迹保存在本机 runs，默认被 Git 忽略。

## 一　复查与重建

在本目录运行。静态检查仅需 Python 3 标准库，不要加 -O。重建使用 NumPy、SciPy、pandas、Matplotlib 和中文字体。MATLAB 仿真使用 R2026b、Optimization Toolbox 和原工程双履带 MEX。若移到工作树外，令环境变量 P 指向包含相邻实验的 fresh_path_following，MATLAB_BIN 可指定可执行文件。复算还需要 V7.1 本地 extra 和 repeat 对应的 12 趟旧记录。

~~~sh
python3 -B check.py
python3 -B check.py --raw
python3 -B recompute.py
python3 -B recompute.py --simulate
~~~

1. 校验三份本地清单与成果哈希，交叉核对场景、分母、停机、输出文件和链接。[校验器](check.py)
2. 追加核对 1,520 份 MAT 和 1,020 份 JSON 的 SHA-256、旧实验 12 份轨迹。没有 runs 时，第一条可以单独运行。
3. 只读原始档案，在新临时目录重建各程序、150 张 CSV 和 14 张图，逐字节比较所有 CSV。不同 Python 和数值库版本可能带来浮点末位差异。程序会输出新目录供核对。[重建脚本](recompute.py)
4. 另起新目录从头仿真，按相同流程评分。该命令开销较大，文件头和计时会改变。重建网页可在有原始记录时运行 python3 -B inventory.py 和 node render.mjs，需 Node 和 marked，或用 MARKED_PATH 指定其 ESM 入口。归档版本请保留原件。

## 二　实验批次

|批次|任务与趟数|控制器与用途|
|---|---|---|
|开发|dev 56、cycles 28|使用已见路线选择 V8，含 center 与 partial。基准复演 [8 趟](summary/dev_replay.csv) 与 [4 趟](summary/cycles_replay.csv)|
|首批|test 168、long 168、mirror 72、stress 180|短程、连续、连续镜像、单因素等。按 [主协议](protocol.md) 与 [清单](registered.json)|
|追加复验|follow 72、confirm 72、reversed 72|另选 8 条新路线检验 V8.1。见 [追加协议](speed/protocol.md) 和 [清单](speed/registered.json)|
|事后复查|review 132|V8.1 补跑首批全部 132 种场景。V7.1 和 V8 直接读旧档。通过 origin 字段区分长程与镜像。见 [复查说明](review_plan.md) 和 [清单](review_sha256.json)|

清单是本地一致性记录，无第三方时间戳。首批与追加的路线、种子不交叠，分别见 [首批生成程序](lock8.py) 和 [追加生成程序](speed/study81.py)。每个场景以路线、起始顺序、种子和镜像标记配对，镜像只反转参考 Y、航向和曲率。A 为硬地轻载，B 为软地重载，C 只改变 A 的侧向附着，H 和 S 为单独变载，轻重分别为 200、2100 kg。短程三段共六弯，交替连续十一段共二十二弯。几何、地面和真实参数仅驱动仿真与评分。

## 三　每拍计算

- [首批控制](+lookup_v8/Policy.m) 和 [追加控制](speed/+sync8/Policy.m) 共用 [长期与近期学习](../memory_v5/+memory_v5/Learner.m)、[动作支持度](../action_v6/speed/+speed_v6/support.m) 及 [横纵耦合模型](../uncertainty_v7/slip/+slip71/Model.m)。数据仅来自本趟已完成的命令与随后测得的状态。每 0.2 s 一拍，前 21 拍走基线。学习器逐趟重置。无微探测。
- joint、rate、rateSlip 分别是 V6.1、V7、V7.1。每拍用 2.0、1.8、1.6 m/s 三个共同速度目标各解一次 16 步规划，选定目标后等预算复算一次。基准复算保持首拍不变。半差绝对值上限 1.05 m/s，每拍最大增量 0.105 m/s。两支路共享首拍，后续分别受约束。最终命令回写两边。模型修正权重和 V2 的 RL 转向份额含义不同。
- [查询与重评](+lookup_v8/update.m) 中，query 用初始学习提案推算滑移，refine 用首轮优化动作重评近期权重，both 同时做两项。local 即 V8。模型对五个状态的增量作联合预测，包含横摆率、割台侧向速度、履带半差、车身纵速 v、两带平均速度 b。每步执行相同限速和积分逻辑以预测共同带速命令，用最近可见的转向占用估计反馈偏置。
- 记当前长期响应为 A，工况系数为 C，近期修正为 D。第 i 步先取 cᵢ = tanh((bᵢ − vᵢ)/0.25)，再取 Qᵢ = A + (cᵢ − c₀) C。用 Qᵢ、Qᵢ + D 与耦合模型分别预测同一计划的 1 s 横移 L、S、R。把 R 在两端之间的投影截到 [0,1]。令 d = S − L，每步杠杆 h = qᵀG⁻¹q 由当时特征与历史加权信息矩阵计算。按 d² / (d² + 0.01² × (1 + 平均 h)) 从原权重向投影值插值。d 用 m，分母中的 0.01 是 1 cm。高杠杆表示样本支持弱，不能当作校准概率。
- 给定预测的带速、车速和共同命令，耦合模型的前三个增量可写成局部线性响应 W。V8 从 Qᵢ + λᵢ D 向 W 插值，增益为 1 / (1 + hᵢ)，按步放入 [联合规划](+lookup_v8/geometry.m) 的学习支路。sync 即 V8.1，同一增益还用于两支路从原纵速预测向耦合模型步内平均纵速插值，限在 0.3–3.4 m/s。只改复算前五步，保留原速度目标。候选只滚动重评一次，最终优化动作可偏离重评序列。

## 四　数据、单位与审计

原始路径为 runs/批次/r路线号_顺序/种子/方法/trajectory.mat，镜像在顺序后加 _mirror。同目录 outcome.json 保存结束记录。按 names 读 trace，t 用 s，station、x、y、ey 用 m，yaw 用 rad/s，command 和左右带速用 m/s，controlMs 用 ms。横偏以左为正。stage1 和 supportLog 分别为首轮和终轮的 16 个权重、16 个初始提案、两支路各 16 个规划动作。lookup8 按顺序记录五步的工况量、共同命令、纵速、带速与纵速差、杠杆，三个末端横移，投影和插值系数，以及两个计划差异。trackSpeed 保存复算前后各五步车速。

[主评分](results8.py) · [逐拍核验](audit8.py) · [前缀模型重建](predict8.py) · [持续性](late8.py) · [独立题](assay8.py) · [汇总](tables8.py) · [复查](review8.py) · [画图](plots8.py)

逐拍检查测量、真实下发量、回写、限幅、更新次数、速度调节、候选及终轮结果。用换地前后、弯道和等间距采样点独立重建历史估计与五步滚动结果。V8.1 全拍复算原速度序列和修正后前四步，第五步在上述抽样点复核。未对每拍独立重解二次规划。完整掉头结束后的 6 s 回带窗与换地后 6 s 窗分别计分。hold 中 confirmed_s 是回看 20 s 内最后一次越界后再连续在带 1 s 的确认时刻，不是独立预测所需的学习时间。

[开环分叉](branches8.py) 使用四个连续批次下的 actions.mat。每个起点保留五档固定增量、初始提案、首轮和最终学习计划。[闭环干预](contrast/branch8.m) 读 runs/matched 内的 branches.mat。[纵向分叉](speed/velocity8.m) 写 runs/speed 内的 speed.mat。runs/exam 为 20 份独立测试序列。free_static、free_roll、free_local 共用预测纵速。没有 free 前缀的独立题诊断中，frozen、static、roll、local、coupled 在积分评分时使用试题实测纵速，不能与全预测分数混算。

[分组总表](summary/groups.csv) · [单趟差异](summary/changes.csv) · [复查总表](summary/review_groups.csv) · [前后干扰](summary/retention.csv) · [动作分叉例](summary/confirm_questions.csv) · [越界复核](summary/repeat.csv) · [完整报告](结果报告.md)
