# 双履带 V4 研究原型与复现

[研究报告](结果报告.md) · [图文版](结果报告.html) · [预先固定的检验](protocol.md) · [轨迹浏览](记录索引.html) · [全量文件摘要](summary/raw_files.csv)

实验目录为 `fresh_path_following/experiments/capacity_v4`。本轮新增代码独立运行，依赖相邻 V3、正常测量 V2 实验和原工程。V3 和 V2 的原始文件保持不变。脚本从所在路径推导项目根目录。移出项目时可用环境变量 P 指向 fresh_path_following 的绝对路径。

## 如何核验和重算

从本目录运行。第一项核对 V2 公开文件，第二项用标准库检查本轮的输入锁、成绩、报告、文档链接和分母，第三项检查本地所有原始数据摘要。复核原 V3 全部数据可另运行其 check.py。

~~~sh
python3 -B ../verify_public.py
python3 -B check.py
python3 -B check.py --raw
python3 -B ../feedback_v3/check.py --raw
~~~

[locked.json](locked.json) 在本轮留出轨迹生成前保存。包含协议、预设任务、控制器、仿真驱动、输入与旧依赖。事后新做的取消加卸载、逐弯切换和信息诊断位于 diagnostics 子目录，和评分程序、报告一起由 [results_sha256.json](results_sha256.json) 在运行后归档。完整性核查与留出前锁定有不同用途。

从 MAT 和 JSON 重新核算，先执行下列命令。程序新建临时目录并只读引用原始 runs，重建全部 CSV 和图片，比较 CSV 文件字节，输出目录路径。原始档案之外的 MAT 文件时间、MATLAB 计算耗时、Python 数值输出和系统字体因环境而异。

~~~sh
python3 -B recompute.py
~~~

重新生成本轮 MATLAB 仿真需要原始 V3 轨迹，特别是原版开发组的复用基线、调速分叉来源、hull 轨迹和经验快照。下列命令同样使用新的临时目录，单进程重跑，已有原始记录不被覆盖。MATLAB_BIN 默认取 PATH 的 matlab。按本机已有配置选择 MATLAB_JAVA。

~~~sh
export MATLAB_BIN="/Applications/MATLAB_R2026b.app/bin/matlab"
python3 -B recompute.py --simulate
~~~

核算环境为 macOS Apple Silicon、MATLAB R2026b、Optimization Toolbox、C++17 MEX、Python 3.12.16、NumPy 2.3.5、SciPy 1.18.1、pandas 2.2.3、Matplotlib 3.11.2。图中文字使用 Hiragino Sans GB，也可使用 Noto Sans CJK SC。重新生成原始索引使用 `python3 -B inventory.py`，Markdown 转 HTML 使用 `node render.mjs`，需要 marked 包，可通过 MARKED_PATH 指向 marked.esm.js。报告结论对应本次存档。

## 程序入口

| 内容 | 实现和依赖 |
|---|---|
| 整趟仿真 | [capacity_batch.m](capacity_batch.m) 根据清单调用原 V3 驱动或 [capacity_trial.m](capacity_trial.m)。MATLAB 入口为 capacity_batch(project,here,manifest,shard,workers)，最后两项使用 1、1 可运行完整批次 |
| 控制决策 | [Policy.m](+capacity_v4/Policy.m) 继承 V3 的状态、历史回放和两支路。通过 [governor.m](+capacity_v4/governor.m) 估计横摆能力，按 [preview.m](+capacity_v4/preview.m) 推进预测速度环，[geometry.m](+capacity_v4/geometry.m) 线性化割台路径坐标并求约束解 |
| 生成与对照 | [main_build.py](main_build.py)、[geometry_build.py](geometry_build.py)、[servo_build.py](servo_build.py) 从 V3 驱动和求解器生成有明确差异的版本。相同文件已经存在时校验文件内容 |
| 调速和变载干预 | [branches.m](branches.m) 从 V3 复制同状态开始实际仿真，保留载荷或回放平移后的速度目标。[confirm.m](diagnostics/confirm.m) 另在测试组做保持载荷对照及 16 组开发复演 |
| 采集与测试 | [experience.m](experience.m) 调用 [experience_trial.m](experience_trial.m) 运行交叉替换和等预算采集。模型、速度估计、MHE 及热启动的处理见 [experience.inc](experience.inc) |
| 事后逐弯分叉 | [isolate.m](diagnostics/isolate.m) 与 [turn_fork.inc](diagnostics/turn_fork.inc) 生成早期、入弯前、持续三组响应。每个弯都从 V4 原始状态重新分叉 |
| 成绩与验证 | [evaluate.py](evaluate.py) 检查噪声、参考线、车辆、载荷、更新和冻结、实发回写、约束与速度积分，沿用正常测量 V2 的 metrics 和 bandwindow。[aggregate.py](aggregate.py) 给出配对、逐路线和逐种子的统计 |

开发组分为 [6 种调速方案](development.json)、[6 种几何投影对照](geometry.json)、[4 种速度环反馈](servo.json)，每种 18 趟。另引用 V3 的 joint、hull、hull_anti、progress 各 18 趟。留出 [21 种方法](holdout.json)，每种 24 趟。复演只忽略 trace 中第 36、37、62 列计算时间。条件干预的时间表只在实验驱动中读取。

## 方案名称和单位

- joint 为 V3 联合调速，hull 固定原速度环，hull_anti 在原方案限制积分，progress 在 2 m/s 下按预测路程重采样。online、half、mhe、fixed 分别为 V2、固定 50%、MHE-MPC、Fixed-MPC。time 在原几何与反馈下统一降低标称目标，是按开发耗时确定的近似耗时对照。
- 新方案前缀 g 表示割台路径坐标投影。gmirror 只改投影，servo 只改速度反馈，gservo 同时启用。gused 用上拍半差占上限的比例，gnominal 用固定增益，gservo2 仅用 2 m/s 目标。coord 和 gcoord 修正速度上限。free、gfree 另取消首拍的两提案区间限制，仍保留执行器幅值和增量约束。cap 将速度上限作为唯一目标，act 改用上拍半差，prior 固定增益，slip 不按转向需求加权。gconstant 只改投影、目标恒为 2 m/s。
- gservo_10、gservo_60 分别在 50、300 次交互后冻结 RL 响应与价值。gservo_r60 只固定部署的响应矩阵，模型内部统计量仍积累。gservo_v60 只冻结价值。gservo_nv 关闭价值更新，初值为零。MHE、局部增益估计、速度响应、状态反馈继续运行。
- 轨迹的 names 标注每列。x、y 为实际割台 XY，ey 为向路径左侧为正的真值横偏，单位 m，汇总表内误差单位 cm。t 单位 s，姿态 rad，横摆率 rad/s，带速和速度 m/s。command 是带速半差实发值，actual 为实际半差。alpha 对 V4 仅为历史记忆，不应解释为本拍的分权。末行记录控制计算，不额外计入已完成的交互。
- resources 依次为局部增益、正向带速差、预瞄横摆需求、能力估计、需求占比、反馈权重、速度上限和三个候选目标。longitudinal 依次为平均带速命令、积分和积分暂停标志。additional 依次为部署版本、选中目标、速度局部增益、三个目标代价、部署矩阵。paramsLog 第 1–18、19–34、35–36、37–44 列依次为响应矩阵、价值参数、物理拟合和速度模型。比例和时间均按实际采样计算。

## 原始记录

[主比较索引](summary/records.csv) 的 mat 相对 experiments 下 study 所示目录，其余独立试验的 mat 相对本目录。原始文件仅保留本地，仓库忽略 runs。可用以下记录直接检查。

- [318263 第六弯 V4](runs/dev/r318263_shock/127157/gservo/trajectory.mat) 与 [同场 V3](../feedback_v3/runs/holdout/r318263_shock/127157/joint/trajectory.mat)。
- [602317 留出 V4](runs/test/r602317_shock/213019/gservo/trajectory.mat) 与 [同场 V3](runs/test/r602317_shock/213019/joint/trajectory.mat)。
- [双路径采集](runs/experience/r602317_shock/213019/training.mat)、[直线 20 s](runs/experience/r602317_shock/213019/line20.mat)、[提前入弯 20 s](runs/experience/r602317_shock/213019/bend20.mat)。采集的 acquired 和 coef 第三维依次是直线、提前入弯。
- [第三弯 60 s 模型](runs/isolate/r947243_shock/270371/turn3_early.mat)、[入弯前模型](runs/isolate/r947243_shock/270371/turn3_gate.mat)、[持续更新](runs/isolate/r947243_shock/270371/turn3_live.mat)。Z 为干预后逐拍记录，Q 为分支参数，g 为弯道里程界限。另见 [加卸载分叉](summary/conditional.csv) 和 [平移调速分叉](summary/shifts.csv)。

## 总结

主试验、同状态分叉、采集和复演独立编号。阅读控制效果时先对齐共同完程工况，再查看全部计划弯与事件分母。模型采集时长和车辆完成验证所需时长分开报告。
