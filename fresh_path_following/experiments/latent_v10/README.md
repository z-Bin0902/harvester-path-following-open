# 双履带 V10 系列复核说明

[图文报告](结果报告.html) · [中文正文](结果报告.md) · [两弯与换地](figures/performance.png) · [调速对比](figures/recovery.png) · [原始记录](记录索引.html) · [文件清单](summary/raw_files.csv)

位置为 fresh_path_following/experiments/latent_v10。保留原入口及 V2 到 V9 的各套方案。V10 系列仅在独立研究目录中供仿真验证。控制器、登记方案、逐趟分数、图和原始文件校验值随代码发布。runs 仅在本机保存。

## 1　执行

在本目录运行。前两项只需 Python 3 标准库，第二项还需本机 runs。不要启用 -O。第三项用现有原始轨迹从头重建表格和图，第四项重新进行 MATLAB 仿真。两种方式均写到新临时目录。

~~~sh
python3 -B check.py
python3 -B check.py --raw
python3 -B recompute.py
python3 -B recompute.py --simulate
~~~

复算需 NumPy、SciPy、pandas、Matplotlib 和中文字体。MATLAB 仿真使用 R2026b、Optimization Toolbox、项目双履带 MEX 及相邻上游实验。若未生成 MEX，按项目 [总览](../../docs/PROJECT_OVERVIEW.md) 准备。MATLAB_BIN 可指定 MATLAB 路径，P 可指定 fresh_path_following。完整重跑不依赖旧版 runs，耗时较长，需为新数据预留磁盘空间。轨迹中包含真实计算时间，新跑的散列值会变化。旧路线的 V8.1 和 V9 成绩直接取自 [V9 归档](../consistency_v9/README.md)，不重复计算它们的原始成绩。

复查代码见 [recompute.py](recompute.py)。它在干净副本依次重建冻结时刻的方案，随后才生成追加清单 plusstress.json。V10.1 登记器会将 plus 开头的所有清单纳入当时的集合。直接在完整归档运行旧生成器会多读这个后加文件。核验完整归档请使用 [check.py](check.py)，不要重新登记。网页可在副本运行 [inventory.py](inventory.py) 和 node render.mjs 生成，需安装 marked 或将 MARKED_PATH 指向其 ESM 入口。

## 2　代码和试验清单

| 问题 | 入口 |
|---|---|
| 如何更新驱动记忆并预测不同动作 | [命令和测量入库](+horizon10/Policy.m)、[投影、局部回归与预演](+horizon10/update.m)、[约束规划](+horizon10/geometry.m) |
| 如何评价远期状态的适用性 | [V10.1 控制器](followup/+trust10/Policy.m)、[并行短期参照与动态状态](followup/+trust10/geometry.m) |
| 如何让未来动作影响车速 | [逐档复算](reserve/+reserve10/Policy.m)、[整段延后](reserve/+reserve10/geometry.m)、[受限追赶](recovery/+recover10/geometry.m) |
| 如何隔离机制 | [五动作仿真分叉](diagnostic/drive10.m)、[五模型比较](response10.py)、[同状态干预](diagnostic/compare10.m)、[干预评分](branches10.py) |
| 如何复算 | [逐趟](score10.py)、[检查实际下发](common10.py)、[独立动态预测](state10.py)、[独立驾驶测试](exam10.py)、[适用性与保留](support10.py)、[配对](tables10.py)、[用时与速度](cost10.py)、[制图](plots10.py) |
| 三轮开发共 216 趟 | [初始](dev.json)、[投影](refine.json)、[时长](span.json) |
| 主验证 576 趟与旧路复查 60 趟 | [方案](protocol.md)、[短程](short.json)、[长程](long.json)、[镜像](mirror.json)、[硬地](load.json)、[反向](opposite.json)、[压力](stress.json)、[复查](review.json) |
| 急转轻重载 96 趟 | [单独登记](challenge.md)、[清单](sharp.json) |
| V10.1 共 336 趟 | [方案](followup/protocol.md)、[独立确认 108 趟](confirm.json)、[其余追加清单生成](followup/build.py)、[事后追加压力复查](stress10.py) |
| V10.2 共 132 趟 | [方案](reserve/protocol.md)、[独立急转 72 趟](hardtest.json)、[复查清单生成](reserve/build.py) |
| V10.3 共 144 趟 | [方案](recovery/protocol.md)、[另一批急转 96 趟](retest.json)、[复查清单生成](recovery/build.py) |
| 额外开环与闭环分支 | [诊断设计](diagnostic/design.md)、[闭环前缀](intervention.json)、[开环前缀](summary/probe_files.csv) |

方法名 sync、direct、observer、flat10、fixed10、deep、trust、reserve、recover 依次为 V8.1、V9、状态预测 1 s、2 s 去掉驱动记忆、2 s 固定衰减、V10、V10.1、V10.2、V10.3。这些对照都有在线学习。固定衰减指驱动状态的投影，不等同于冻结全控制器或 Fixed-MPC。旧四法可查 [四组对比](../fourway/README.md)。

## 3　记录和分母

- runs/试验组/场景/种子/方法/trajectory.mat 是整趟记录，旁边是 outcome.json。按 names 解释 trace 的列。rawNav 为仿真真值，trace 第 47–54 列为提供给控制器的测量，43–44 列为左右最终实发带速命令，16 列为命令半差，46 列为每拍变化，62 列为计算耗时 ms。列号从 1 算起。仿真驱动将不可见驱动力存为 truthForce，仅在事后读。
- stage1 与 supportLog 分别存复算前后计划，49–64 列为学习分支的 16 步候选。extended 的 1–16、17–32 为原车速和修正车速，33–48 为查询的转向序列，49–58 为前十步回归杠杆，65–134 逐步记录两项记忆贡献和五个预测状态。部分开发对照采用其他预测长度。第 21 拍结束后才启用复算。
- runs/probe/场景/种子/branches.mat 中 ix 为 MATLAB 起点行号。U 和 M 为转向半差和共同命令，out、force 是同状态分叉的仿真响应。每个起点的五动作依次为初始计划、复算计划、保持、正斜坡、负斜坡。runs/intervention/场景/种子/compare.mat 的 Z 为连续 151 个时点，R 为各支路速度目标，按 labels 读取。runs/exam 与 runs/examload 保存测试信号。各文件的相对路径和 SHA-256 均列在 [清单](summary/raw_files.csv)。
- [总计](summary/totals.csv) 按真实运行的不同试验组计数。每组的 _cases、_events、_turns 和 _records 分别为逐趟、逐事件、逐弯与来源。[汇总](summary/groups.csv) 和 [配对差](summary/pairs.csv) 为比较视图。seen_ 表示和历史归档配对，return_ 表示选同一批路线复查。它们会引用已有控制器成绩，禁止跨行加总。一个试验内按路线、种子、地面顺序和方向配对，差值为 mode 减 base。硬地加载在记录中记作 AHA。
- [独立预测确认](summary/exam_groups.csv) 的 sec 和 steps 为达标时长与交互中位数，确认只取前 10 s。新切换的 6–20 s 全窗与正式掉头后 6 s 回带分开报告。[逐趟异常](summary/failures.csv) 保留未完程和末次优化求解异常。未完程保留在计划分母，未覆盖的后续窗口不补零。全程指标若有中止，仅能反映已走部分。所有速度和耗时均以真实下发动作产生的记录计算。
