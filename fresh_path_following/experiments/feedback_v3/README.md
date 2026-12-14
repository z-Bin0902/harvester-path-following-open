# 双履带首拍反馈与联合调速实验

[研究报告](结果报告.md) · [浏览器阅读版](结果报告.html) · [协议](protocol.md) · [本机记录浏览器](记录索引.html) · [试验核验程序](check.py)

研究原型位于 `fresh_path_following/experiments/feedback_v3`。正常测量，微探测关闭。V2 的原始类和入口保持不变。默认控制器仍为 V2。已有工作副本保留所有 MAT，Git 忽略 `runs/`。先看报告里的等比例 XY 和带符号横偏，再看完成情况、分段精度和回带。

## 只读核验

从本目录运行，Python 3.10 或以上的标准库即可。第一条核对原 V2 和历史实验，第二条核对本轮冻结输入、结果、表格计数、修订记录与链接。第三条还要求本地原始文件，核对全部 1,368 份 MAT 及对应结束记录的 SHA-256。

~~~sh
python3 -B ../verify_public.py
python3 -B check.py
python3 -B check.py --raw
~~~

[试验锁定快照](holdout_lock.json) 保留留出计算时的代码和协议摘要。复演发现早期五个开发方案的复现入口有重复分支，修复只删除该段。程序用[修订记录](diagnostics/lock_delta.json)和[当前清单](locked.json)还原原哈希，验证受影响的方案未进入留出清单。原始评分轨迹保持不变。[结果摘要](results_sha256.json)覆盖程序、数据表、图表和文档。该摘要供交付后比对，独立于留出前的锁定。

## 重算与重跑

已检验环境为 macOS Apple Silicon、Python 3.12.16、NumPy 2.3.5、SciPy 1.18.1、pandas 2.2.3、Matplotlib 3.11.2，图用 Hiragino Sans GB。原始仿真使用 MATLAB R2026b、Optimization Toolbox 的 quadprog 及 C++17 MEX。检查新快照和重算表格无需 MATLAB。

~~~sh
python3 -B recompute.py
~~~

[重算脚本](recompute.py)新建临时工作目录，用本地轨迹重算全部 CSV 和 PNG，对照交付表的字节内容并输出目录。CSV 浮点文本和 PNG 字形会受软件版本影响。脚本与本实验所在项目分离时，可指定 `--project` 为 `fresh_path_following` 的绝对路径。重算需要本轮全部记录、`normal_measurement_v2` 和 `fourway` 各 72 条复用记录。

要重新生成 924 条 V3 评分轨迹、24 条干预和 276 条复演，在同一目录改用下列命令。原有两组共 144 条基线仍需取自本地的原始工作副本。MATLAB_BIN 可换为本机路径，外部 JVM 按原 MATLAB 设置使用。重跑使用单进程，MEX 缓存写在临时目录。运行结束输出新目录，已有记录不被覆盖。

~~~sh
export MATLAB_BIN="/Applications/MATLAB_R2026b.app/bin/matlab"
python3 -B recompute.py --simulate
~~~

批次依次为 [早期开发](development.json)、[全时域约束](constrained.json)、[扩展](extensions.json)、[消融](ablation.json)、[留出](holdout.json)、[经验快照](snapshots.json)。每个批次调用 [feedback_batch.m](feedback_batch.m) 和 [feedback_trial.m](feedback_trial.m)。[同状态干预](diagnostics/intervene.m) 操作由 [build.py](diagnostics/build.py) 从主试验生成的独立副本。[复演入口](diagnostics/reproduce.m) 对照 72 条 V2 入口结果，另核对 60 条留出和 144 条开发记录。MAT 文件头及计算耗时随重跑变化，核对动作与物理轨迹时排除 trace 的第 36、37、62 列。

[评分](evaluate.py)读取原始 MAT，核对测量、场景、实发动作、限幅、参数版本、冻结前轨迹、纵向积分与速度选择，调用原正常测量评分函数。[汇总](aggregate.py)区分计划分母与共同完程。[诊断](diagnose.py)输出阶段、激励和饱和统计。[画图](plots.py)使用实际割台及速度数据。需要重新生成网页时，可运行 `python3 -B index.py` 及 `node render.mjs`。后者使用 Node.js 的 marked 包，也可用 MARKED_PATH 指定 marked.esm.js。报告文字对应交付时的试验，不由脚本自动推断。

## 原始通道与索引

| 查询内容 | 文件与口径 |
|---|---|
| 每趟原始记录 | [records.csv](summary/records.csv) 的 study 是 experiments 下的子目录，trajectory 相对此目录。MAT 同级为 outcome.json。主试验 1,068 条含 60 条快照分支 |
| 分母与逐趟精度 | [cases.csv](summary/cases.csv) 含退出原因、交互和耗时。[groups.csv](summary/groups.csv) 按方案分组。空白为未观测或不适用 |
| 计划弯和换载 | [turns.csv](summary/turns.csv) 每个计划弯一行。[events.csv](summary/events.csv) 分别以加卸载时钟开始观察，独立于出弯窗口 |
| 配对与重复性 | [pairs.csv](summary/pairs.csv) 对齐同一组别、路线和种子，差值为左侧方案减右侧方案。[comparisons.csv](summary/comparisons.csv) 按共同完程统计精度，联合达标差值使用全部计划弯 |
| 机制核对 | [snap_turn2.csv](summary/snap_turn2.csv) 是五份经验面对同一第二弯。[interventions.csv](summary/interventions.csv) 与 [replication.csv](summary/replication.csv) 的 mat 均相对本目录 |

本轮主试验原始路径模板为 `runs/组别/r路线号_shock/种子/方案/trajectory.mat`。例如 [318263 第六弯超标](runs/holdout/r318263_shock/127157/joint/trajectory.mat)、[同场 V2](runs/holdout/r318263_shock/127157/online/trajectory.mat)、[402107 第五弯通过](runs/holdout/r402107_shock/127157/joint/trajectory.mat)、[只改速度的分叉](runs/attribution/r226381_shock/51193/speedOnly/trajectory.mat)。原始文件的列名由 MAT 中的 names 给出。位置与路径里程单位 m，角度 rad，速度与左右带速半差 m/s。表中横偏和峰值已换算 cm。

- trace 中的 x、y、ey 是割台真值，向参考线左侧为正。uPrev 是上拍实发，uBase 与 uRL 为本拍提案，command 为发出的半差，actual 为执行器响应。末行计入计算耗时和观测，完成的交互次数按 transitions 读取。
- V2 的 alpha 是实际混合权重。V3 连续首拍解沿用旧权限记忆，**不能把 alpha 当成当前 RL 占比**。若首拍限在两个提案之间且差值绝对值超过 1e-8，可用 `(command-uBase)/(uRL-uBase)` 复算等效占比。两路同令时该比值无定义。无提案区间的 fork 不解释为分权。
- audit 前八列为物理模型权重、两模型回放误差、旧权限、选择序号、目标权限、记忆权限及直接动作标志。约束方案第 9–17 列为最优首拍、成功状态、迭代数、九档上下界和提案区间的最小最大值、预测最大增量及幅值。连续解的选择序号为 15。
- longitudinal 为平均带速指令、积分量和积分暂停标志。后期记录的 additional 为部署版本、速度目标、局部响应系数、三档代价及部署矩阵。早期开发的前 216 条没有 additional。paramsLog 的 1–18、19–34、35–36、37–44 列分别记录响应、价值、物理拟合与速度估计。gates 的四列为整弯起点、长弧起点、长弧终点和整弯终点。

## 总结

使用原工作副本可从交付快照追溯每趟实发命令、测量与成绩。核验和重算入口相互独立。试验分母、干预和复演分开保存，后续应另选未观察的路线和种子。
