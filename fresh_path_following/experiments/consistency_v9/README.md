# 双履带 V9 复核说明

[图文报告](结果报告.html) · [中文正文](结果报告.md) · [控制器性能](figures/performance.png) · [同状态拆分](figures/split.png) · [原始记录索引](记录索引.html) · [文件摘要](summary/raw_files.csv)

本地实验目录为 fresh_path_following/experiments/consistency_v9。项目默认控制器不变。相邻的 lookup_v8 等上游实验和本地 V8.1 记录仍须保留。先看 [等比例 XY 与带符号横偏](figures/mirror.png) 和 [连续转出](figures/exit_mirror.png)，再看 [逐趟配对](summary/changes.csv)、[逐种子](summary/seed.csv) 和 [分组均值](summary/groups.csv)。

## 1　执行和校验

在本目录执行。校验器仅需 Python 3 标准库，勿用 -O。复算需 NumPy、SciPy、pandas、Matplotlib 和中文字体。原仿真使用 MATLAB R2026b、Optimization Toolbox 和项目双履带 MEX。若离开项目目录，用 P 环境变量指定 fresh_path_following，MATLAB_BIN 指定 MATLAB 可执行文件。

~~~sh
python3 -B check.py
python3 -B check.py --raw
python3 -B recompute.py
python3 -B recompute.py --simulate
~~~

1. [静态校验](check.py)检查注册文件、成果摘要、分母、相邻源文件与链接。第二条另查本地 848 个 MAT、456 个 JSON 和旧 V8.1 的 96 条原轨迹。
2. [复算脚本](recompute.py)默认在另建的临时目录读取现有记录，重建表和图，逐字节对比 77 份 CSV。此次在同一台机器上重建的 77 张表及 12 张图均与原件一致。其他版本的数值库、字体、绘图器可能引起尾数或排版变化。
3. 加 --simulate 则从头串行仿真并重新评分，仅使用既有 V8.1 原轨迹作旧前缀来源。该命令耗时较长，需预留数 GB 临时空间。文件头和墙钟耗时会不同，不能据此要求新仿真摘要和原件相同。本轮原始记录由多个单线程 MATLAB 进程分组产生，未另跑一次完整串行仿真。
4. [运行清单](lock9.py)和 [事前方案](protocol.md)在 408 趟新路线运行前登记，开发和旧记录参与了设计。校验用现有 [registered.json](registered.json)，不要在现有目录重建登记。附加的旧路线筛查、新路线同状态干预和预警分析按诊断解释。归档后 [成果摘要](results_sha256.json) 覆盖代码、报告、表和图，原始文件通过 [索引清单](summary/raw_files.csv) 校验。
5. 网页由 [inventory.py](inventory.py) 和 [render.mjs](render.mjs) 生成。需要 Node 和 marked，或设置 MARKED_PATH 指向 marked 的 ESM 入口。仅在新副本重建网页，以保留归档原件。

## 2　文件与代码

| 内容 | 路径或入口 |
|---|---|
| 48 趟开发与新路线 96 短、96 原向、96 镜像、120 压力 | [开发](dev.json)、[短程](short.json)、[原向](long.json)、[镜像](mirror.json)、[压力](stress.json) |
| 整趟仿真、学习、规划 | [驱动](trial9.m)、[控制](+history9/Policy.m)、[回归](+history9/conditional.m)、[动态调用](+history9/update.m)、[约束优化](+history9/geometry.m) |
| 核验和统计 | [评分](score9.py)、[共同审计](common9.py)、[模型复算](precheck9.py)、[独立试题](exam9.py)、[配对](tables9.py)、[绘图](plots9.py) |
| 旧 96 趟 | [旧源索引](summary/prefix_files.csv)、[同动作试验](prefix9.m)、[误差分解](first9.py)、[筛查](screen9.py)、[换地分叉](branch9.m)、[分叉评分](fork9.py) |
| 新路线诊断 | [同动作](contrast/force9.m)、[响应差](response9.py)、[转出重放](contrast/exit9.m)、[转出评分](exits9.py)、[分项](contrast/split9run.m)、[分项评分](split9.py)、[预报](warning9.py) |

原始文件在本机 runs。每行 CSV 的路径相对于本目录。所有运行的具体相对路径和 SHA-256 见 [完整清单](summary/raw_files.csv)。原始记录按项目原约定只在本地保留。

- 整趟为 runs/组名/场景/种子/方法/trajectory.mat 及 outcome.json。举例为 runs/mirror/r9510320_BABABABABAB_mirror/1783027/direct/trajectory.mat。组名 dev、short、long、mirror、stress。四种方法 sync、pure、history、direct，direct 即 V9。场景中的 A 硬地轻载，B 软地重载，C 只降侧向附着，H 硬地重载，S 软地轻载，mix 空间混合。
- trace 的列按 names 读取，时间单位 s，位置和横偏 m，正向为左，速度和半差命令 m/s，角度 rad。rawNav、gates、fieldLog 等用于核验。stage1 和 supportLog 第 49–64 列为首轮及复算学习支路计划。lookup8 保存上下文、预计共同带速、纵速、滑移和回归查询信息，trackSpeed 是投影车速变化。规划限制为半差幅值 1.05 m/s、每拍增量 0.105 m/s。0.2 s 一次决策，每拍只执行第一步。
- runs/exam/路线号.mat 是从未参与拟合的正弦驾驶。每时点在 156 个起点分别预测后续 5 步。起点使用该试题已知状态和过去一拍，命令序列已知。独立考试的动态读法是局部非线性推演，不等于约束优化器的闭环输出。旧固定读法和长期记忆评分沿用早期离线定义。
- runs/prefix/场景/种子/forks.mat 与 runs/contrast/场景/种子/方法/forks.mat 依次记录旧 18,034 和新 18,087 个起点。每个起点对应 U 中首轮、终轮、保持三套半差计划，M 为共同命令预览，out 保存三条真实 5 步响应。预测不读 out。预报表中 plan 表示当时计划，actual 仅用于事后分解，held 为固定计划下的真实分支，real 为继续滚动规划后的轨迹。
- runs/fork、runs/exits、runs/split 在各场景和种子下分别存 branches.mat、exits.mat、split.mat。Z 依次按时间、字段、方法、起点组织。labels 列出方法，starts 是从 1 开始的原轨迹行号。不同长度的空尾为 NaN。各次从相同状态深复制，复演核对跳过计时列。split 的 nominal 沿用 V9 预计路径和车速，动作灵敏度用 V8.1。sensitivity 做相反交换。闭环分叉之间高度相关。
- 逐趟、逐弯及逐事件为 summary/组名_cases.csv、组名_turns.csv 和组名_events.csv。RMS 和绝对峰值按 cm。末次转出从长弧结束算到掉头结束，不含终点。正式回带另从掉头结束计 6 s。换地持续性是 6–20 s 全窗 71 点。new6 和 rms620 只指首次变化。changes 的符号为 method 减 base。根据原始轨迹复核了 29,309 个首轮计划上的条件模型与速度预览检查点。

## 总结

先确认归档与原始文件，再从已完成的车辆响应重建模型、配对表及图。保持整趟、同状态干预和预测试题三个分母独立。
