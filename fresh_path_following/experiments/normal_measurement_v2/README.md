# 正常测量下的双履带动力学大失配

[中文报告](结果报告.md) · [浏览器阅读版](结果报告.html) · [预先固定的协议](protocol.md) · [192 趟原始索引](summary/evidence_index.csv) · [360 次分叉图册](分叉图册.html) · [逐拍审计汇总](summary/audit.json)

本实验位于 `fresh_path_following/experiments/normal_measurement_v2`。使用本地 V2 代码，保留原 E4 条件作为独立压力对照。正常测量通过本目录中的 [normal_trial.m](normal_trial.m) 显式选择。不要把原 `counterfactual_v2` 的 E4 入口当成正常测量入口。当前双履带以关探测九档仲裁为主对照，guard3 为试验臂。

## 只读复核

从 `fresh_path_following` 目录执行。Python 3 标准库即可。需要原始本地工作副本，单独的 Git 基准提交不含 V2 和 runs/。

~~~sh
cd experiments/normal_measurement_v2
python3 -B check.py
~~~

[check.py](check.py) 核验原 V2 注册文件、本轮运行输入、分析脚本、图表与报告摘要，并按索引核对 192 份新 MAT、192 个结束记录、12 份旧 MAT 和相应结束记录。预登记摘要在 [registered_sha256.json](registered_sha256.json)，运行后生成的报告快照摘要在 [result_sha256.json](result_sha256.json)。两类摘要用途不同。原始轨迹仅留在工作副本，受仓库现有忽略规则保护。

## 只重算成绩，或从头重跑

本地验证环境为 macOS Apple Silicon、MATLAB R2026b、C++17 MEX、Python 3.12.16、NumPy 2.3.5、SciPy 1.18.1、pandas 2.2.3、Matplotlib 3.11.2。图中文字使用系统中文字体。直接查看 CSV、PNG、HTML 无需 MATLAB。以下在本目录执行，在临时目录生成输出，保持已有结果不动。

~~~sh
project="$(cd ../.. && pwd)"
work="$(mktemp -d)"
cp *.py *.m protocol.md registered_sha256.json schedule.json 结果报告.html 结果报告.md README.md "$work/"
python3 -B "$work/study.py" "$project"
ln -s "$PWD/runs" "$work/runs"
python3 -B "$work/score.py" "$project"
python3 -B "$work/review.py"
python3 -B "$work/draw.py"
python3 -B "$work/atlas.py"
echo "$work"
~~~

如需实际重跑，用下面这段替换上面的 `ln -s` 一行，确保使用新建的空目录。MATLAB 可执行文件默认从 PATH 读取，也可通过 MATLAB_BIN 指定绝对路径。若本机配置要求外部 JVM，使用已适配 MATLAB 的 MATLAB_JAVA。

~~~sh
export MATLAB_BIN="/Applications/MATLAB_R2026b.app/bin/matlab"
"$MATLAB_BIN" -singleCompThread -batch "addpath('$work');replay_check('$project','$work')"
python3 -B "$work/study.py" "$project" --workers 3
~~~

[replay_check.m](replay_check.m) 用旧测量档复演 102181、46337，逐点核对 1,841 拍、参考路径、分段、九档审计、载荷和降权分叉，忽略两个耗时列。运行三进程时，首次编译可先用此命令准备 MEX。调度脚本仅跳过轨迹与结束文件均在的趟次，日志在 `runs/_workers/`。新文件包含实际耗时与 MAT 头，哈希只核对交付快照。复跑比较物理轨迹和动作时排除 totalMs、mheMs、controlMs。若用新记录评分，需要保留原 12 份对照及其索引。报告文字和观察性诊断针对本次固定工况，程序不自动改写结论。随附 HTML 为中文报告的静态阅读版。

## 表格和原始通道

- [groups.csv](summary/groups.csv) 给出每组分母、全体已走轨迹和完程子集。[cases.csv](summary/cases.csv) 按趟记录首次在带与首次验证的时间、交互、更新次数，first_joint 为首次同时满足长弧和回带。[turns.csv](summary/turns.csv) 每个计划弯一行，未到达保留。[stages.csv](summary/stages.csv) 按加卸载切段。
- [paired_cases.csv](summary/paired_cases.csv) 与 [pair_groups.csv](summary/pair_groups.csv) 以 online 减对照计算。精度汇总使用共同完程子集，回带和达标以全体为分母。[measurement_pairs.csv](summary/measurement_pairs.csv) 仅对齐原 E4 关探测 12 趟，使用 [historical_index.csv](summary/historical_index.csv) 核对历史档。
- [shocks.csv](summary/shocks.csv) 两次阶跃全保留，只有 online 建立取消当次变化的副本。entry 为最终在带段起点，confirm 为连续 1 s 的确认时刻。空白表示未观测、未恢复或不适用，绝不按零用时处理。[shock_groups.csv](summary/shock_groups.csv) 汇总各组。[shock_curves.csv](summary/shock_curves.csv) 为 48 × 31 逐点实走对照。
- [withdrawals.csv](summary/withdrawals.csv) 为 360 个事件，marked 为候选信号，harm 和 help 只用于事后分类。[withdrawal_curves.csv](summary/withdrawal_curves.csv) 为 360 × 17 点。[withdrawal_groups.csv](summary/withdrawal_groups.csv) 分路线、种子、弯号。[guard_actions.csv](summary/guard_actions.csv) 是另跑 guard3 的全部候选机会。
- [score.py](score.py) 从 MAT 独立评分和核验控制链。[review.py](review.py) 补充分组、变载后首次连续在带、触限时序和单例复核。第五弯诊断为事后探索。[draw.py](draw.py) 与 [atlas.py](atlas.py) 重建图表，图册沿用旧诊断的静态曲线绘制函数。
- 每趟文件名为 `runs/{paired,new}/r<路线>_shock/<种子>/<方案>/trajectory.mat`，同目录 outcome.json 记录结束原因和阶跃秒数。[新路线示例](runs/new/r208127_shock/51193/online/trajectory.mat) · [首趟配对示例](runs/paired/r102181_shock/46337/online/trajectory.mat)

MAT v7 中 trace 的列名为 names，audit 的列名为 auditNames。t 单位 s，station、x、y、ey 为 m，正横偏朝路径左侧。uBase、uRL、command、actual 为带速半差，单位 m/s。alpha 为实发 RL 比例，proposal 为 V2 拟用比例，physicalWeight 为预测的物理模型评分权重。实际权限被试验强制时，九档审计仍保留原提案。transitions 是到当前观测已完成的交互，冻结后仍为速度预测保留时钟，实际参数更新看 modelUpdates、valueUpdates。

| 数组 | 列与单位 |
|---|---|
| reference / gates | 里程、X、Y、航向 rad、曲率 1/m。每弯四个里程为完整掉头起点、长弧起点、长弧终点、完整掉头终点，单位 m |
| rawNav / noise | 割台 X、Y、航向、纵速、割台侧速、横摆率、左右履带速度。原始量与标准正态噪声分存，传感器输出在 trace 各 Meas 列 |
| fieldLog / veh | 左右附着、侧向附着、滚阻、纵横坡、负载 kg、分配偏差。veh 是本趟仿真车辆参数，控制器看不到 |
| paramsLog | 第 1–18 列为响应参数，19–34 为价值，35–36 为基线估计，37–44 为速度预测 |
| forks | 取消阶跃分支的起点时间、当前时间、相对时间、里程、真实横偏、实发命令、载荷、X、Y、权限 |
| retreatForks | 分叉起点时间、当前时间、弯号、近期权限峰值、立即与暂缓横偏、立即与暂缓权限、暂缓 X、Y、里程、命令与实际响应。立即分支 XY、命令与响应按当前时间对齐 trace |

仿真器和内核在原工程内加载。执行器约束与 V2 一致，带速半差幅值 1.05 m/s，每拍最大改变量 0.105 m/s，权限每拍最多变化 15 个百分点。图表展示的是闭环仿真，尚未实车验证。
