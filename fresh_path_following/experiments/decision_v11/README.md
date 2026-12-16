# 同代控制器、内部动力学与作业内学习复核

[图文报告](结果报告.html) · [中文正文](结果报告.md) · [逐场对照](逐场对照.html) · [本机轨迹索引](记录索引.html) · [主方案](protocol.md) · [补充试验](secondary.md) · [同状态干预](fork.md)

本目录为独立研究入口。原有控制器和记录保持原样。所有 1,056 趟闭环成绩和 36 趟诊断分叉均在本次生成，所用车辆、规划内核和基础工具来自同一工作副本。仓库不跟踪 runs 和 MATLAB 日志。逐场对照页自带曲线数据，表格链接到本机原轨迹。小屏或浏览器需支持解压缩流。逐场曲线显示六弯组第三弯、连续组第十九弯、轮式第一弯，完整路线见原始记录。

## 1　先核查已有结果

在本目录运行。校验脚本需要 Python 3.11 或更新版本，不使用优化模式。第一项只需随代码保存的文件，第二项还需要本机原始轨迹。最后一项用 Node.js 22 或更新版本检查 96 种组合的选择逻辑、图形坐标和切换，不做浏览器像素比对。

~~~sh
python3 -B check.py
python3 -B check.py --raw
node test_viewer.mjs
~~~

[主试验清单摘要](protocol.sha256)、[轮式](wheel.sha256)、[补充](extra.sha256) 和 [干预](fork.sha256) 划分不同阶段的清单。主方案在独立 RL 组和基线试跑后、联合试验启动前写下，散列为本机复核用途，不作事前外部登记证明。补充和干预看过部分数据，不能作为独立确认。共同完程比较只计相同工况、路线和种子。配对表中差值为 measured 减 reference，误差和用时为负表示前者更低。未到达事件保留缺失，成功数按全部计划事件计分。各趟等权，原向和镜像有共同路线。

## 2　重新运行或复算

建议在新的临时目录运行，保留已归档的输出。需要 Python 的 NumPy、SciPy、pandas、Matplotlib 和中文字体，MATLAB R2026b、Optimization Toolbox、可用的 C++17 MEX 工具链及本项目相邻源代码。首次用 MATLAB 应先确保项目的 setup_adaptive_shared 与共享控制器可编译。按实际安装位置设置 MATLAB_BIN。实验脚本也能从已建立的本机 MEX 缓存运行。

~~~sh
export P="$(cd ../.. && pwd)"
here="$(pwd)"
work="$(mktemp -d)"
cp -R +joint11 sensitivity *.py *.m *.json *.sh *.template *.mjs *.css *.md "$work/"
cd "$work"
export MATLAB_BIN=/Applications/MATLAB_R2026b.app/bin/matlab
bash launch.sh bare 8
bash launch.sh solo 8
bash launch.sh main 8
bash wheel.sh wheel 2
bash extra.sh extra 8
bash fork.sh fork 4
~~~

只需从原始记录复算时，执行到 cd "$work" 为止，用下一行代替六批仿真。重新仿真时不要建立此软链接。

~~~sh
ln -s "$here/runs" runs
~~~

仿真或连接轨迹后，在临时目录依次执行。计算时间、归档时间和 MAT 字节散列可随重跑变化。网页排版依赖本机的 Node marked 包，可用 MARKED_PATH 指向其 marked.esm.js。图表源自原始轨迹及汇总表，图文正文数值对应本次归档。

~~~sh
mkdir -p summary figures
python3 -B score11.py
python3 -B exam11.py
python3 -B tables.py
python3 -B effects.py
python3 -B forkscore.py
python3 -B plots11.py
python3 -B failureplots.py
python3 -B viewer.py
node test_viewer.mjs
node render.mjs
~~~

## 3　代码与原始记录

- [控制策略](+joint11/Policy.m) 每拍采集历史，分别求解候选速度和共用首拍转向。[辨识](+joint11/identify.m) 和 [状态传播](+joint11/predict.m) 的输入只来自路径、传感器及实发命令。[约束几何和余量](+joint11/geometry.m) 用物理与学习两种连续计划计算动作延迟后不能立即追回的那部分偏差。速度代价为预测折扣和乘以 25 × (0.05 / 0.2)² × (目标速度 − 2)²。余量项影响候选速度的选取，未直接加入每个速度内部的二次规划。
- [双履带驱动](trial11.m)、[轮式驱动](wheel11.m) 负责真值、环境、终止条件和记录。独立支路由 [Core](+joint11/Core.m)、[履带学习器](+joint11/Learner.m) 和 [轮式适配](+joint11/Wheel.m) 构成。后两份实现仅类名及转向缩放不同。执行限制为履带半差 ±1.05 m/s、变化量 ±0.105 m/s 每拍，轮式 ±32°、每拍 ±3.2°。
- [清单生成](design.py) 先按偏移车辆的参数和参考曲率变化选路线。固定三颗种子 3200051、3200069、3200101。轮式复用 tests/adaptive_shared/protocol.json 中 E1 场景定义，采用本次种子和正常小噪声。[gen.py](gen.py)、[build_joint.py](build_joint.py)、[wheel.py](wheel.py)、[extra.py](extra.py)、[fork.py](fork.py) 为从共享源码生成对应适配文件的过程记录。重跑直接使用归档 MATLAB 源文件即可。补充实现位于 sensitivity，独立 MATLAB 进程切换到该目录并检查类路径。主试验不添加该目录。
- 闭环原始记录为 runs/工况/路线/种子/控制器/trajectory.mat 及 outcome.json。每趟的完整相对路径和散列见 [cases.csv](summary/cases.csv)。例如 [硬地联合在线](runs/hard/r22000024/3200051/joint/trajectory.mat)、[同起点独立 RL](runs/hard/r22000024/3200051/rl/trajectory.mat)、[原向长路](runs/long/r23002093/3200051/joint/trajectory.mat)、[独立 RL 中止](runs/mirror/r23150583/3200051/rl/trajectory.mat)、[轮式独立 RL](runs/wheel/s969937_r0002/3200051/rl/trajectory.mat)。[同状态分叉](runs/intervention/wave/r22000024/3200101/joint/trajectory.mat) 单独存放。测试序列在 runs/exam 和 runs/examload。
- 各方案训练时不访问真值力、载荷、切换点和轨迹评分。冻结仍允许模型依当前测量查询已有参数，故 paramsLog 的有效响应系数可变化。冻结的是数据和拟合参数。工时按仿真秒计，无真实作业面积测量。

## 4　字段和核查项

每个 MAT 文件内 names 对应 trace 各列。t 为秒，station、ey、x、y 为米，heading 为弧度，v 为车身纵速 m/s，command 为实发转向量，actual 为当拍实际带速半差或轮角。以 t / 0.2 计真实交互数，transitions 记录学习样本数，冻结时不再增长。轨迹终行是终止时点，不再向前积分。

| 数据 | 含义 |
|---|---|
| gates、reference | 每弯的开始、长弧入口、长弧终点、完整掉头终点，以及参考站距、XY、航向和曲率 |
| trace、rawNav、noise | 含实际轨迹与实发量的时序表，传感器边界真值和噪声样本 |
| fieldLog、truthForce | 环境及仿真驱动力，仅用于仿真和事后核查 |
| paramsLog | 1–18 响应，19–34 价值权重，35–36 履带 MHE，37–44 速度拟合 |
| memoryLog、checks | 慢响应、快速修正、上下文和冻结证据。checks 前 5 列检查局部样本数、交叉量、速度斜率统计及拟合次数，9–14 列检查响应、速度、价值参数或统计量范数 |
| choices | 依次为目标 2、1.8、1.6 m/s，每档记录首拍、名义代价、余量代价、速度代价、选速总代价、求解状态。无须评估的档位空缺 |
| stage1、supportLog、extended | 各自保留选中速度下的初始计划、重算计划、纵速预览、支持度及潜在状态预测 |
| [独立考试](summary/exam_groups.csv) | 156 个重叠起点各自预测 5 拍。独立 RL 使用部署的三维响应和速度回归，联合组考查五维内部状态预测器，未使用未来实测速度 |
| [预测抽查](summary/predictions.csv) | 每个联合试验 51 个时点，从原始测量和动作独立重建投影、支持度、驱动历史和速度。重算采用浮点绝对与相对容差，检查选中的计划 |
| [逐事件](summary/events.csv) | 变化后 0–6 s、6–20 s 和 10–30 m。固定距离按 0.1 m 插值，起点取首次越过切换位置的样点 |
| [干预明细](summary/intervention.csv) | normal 为正常控制，hold 为暂缓共同带速增大。peak_cm 保留符号，where_m 相对掉头终点，dv 为峰值前 1.6 s 车速变化 |

## 总结

先核对主试验与追加试验的分母，再查共同完程精度、回带、工时和反例。结论适用于本次正常测量的两种仿真底盘，未建立跨趟记忆或田间保证。
