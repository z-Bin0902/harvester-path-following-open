# 四组同场比较的复核和复现

[中文报告](对比报告.md) · [浏览器版报告](对比报告.html) · [试验口径](protocol.md) · [逐趟原始记录](原始记录.html) · [SHA-256 索引](summary/evidence.csv)

这是独立的补充试验，复用本仓库内的 V2 代码与记录。GitHub 收录代码、成绩与索引，原始记录在本机。下列数据路径与复现实验说明适用于拥有原始记录的工作副本。本目录 `runs/` 保存补跑的 120 趟，原工程 `experiments/normal_measurement_v2/runs/` 保存复用的 72 趟。目录均按 `组别/r路线号_shock/种子/方法/trajectory.mat` 排列，旁边为 `outcome.json`。网页索引提供每个 MAT 的直接链接。CSV 的 from_study 列标明相对路径起点。原始数据保留在本机。

## 只读校验

从本目录运行 `python3 -B ../verify_public.py` 可仅核验公开文件。下列命令还需要本地正常测量、原 V2 和四组对照的原始记录，使用 Python 标准库。复核输入清单、原项目的预登记文件和对照数据、结果表、报告及每个原始文件的 SHA-256。

~~~sh
python3 -B check.py
~~~

若四组对照目录移至项目外，传入 fresh_path_following 绝对路径作为第一个参数。校验通过表示当前文件与交付快照一致。历史试验的文件注册与本次试验设计分开。对本轮而言两组路线均已观察过。

## 从原始 MAT 重算

评分使用原工程锁定的 score.py 中 metrics 和 shocks，在另一个目录生成报表。脚本检查测量与噪声、配对条件、实发指令、权限与更新次数、冻结前对应关系、实际参数冻结及 MHE 复演一致性。图表与成绩核算用 Python 3.12、NumPy、SciPy、pandas 和 Matplotlib，中文字体可使用 Hiragino Sans GB 或 Noto Sans CJK SC。

~~~sh
project="$(cd ../.. && pwd)"
work="$(mktemp -d)"
cp *.py *.m protocol.md locked.json schedule.json "$work/"
ln -s "$PWD/runs" "$work/runs"
python3 -B "$work/analyze.py" "$project"
python3 -B "$work/plot.py" "$project"
echo "$work"
~~~

如要重新仿真，新开一个空工作目录，使用下面两行替换上面的 ln 命令。这样不会向原来的 runs 目录追加日志。验证环境为 Apple Silicon、MATLAB R2026b、Optimization Toolbox、C++17 MEX。使用原工程配置的 MATLAB_JAVA。正常评分仍需本地 V2 数据。各次计时与 MAT 文件头会不同，复演按数值序列核对。

~~~sh
export MATLAB_BIN="/Applications/MATLAB_R2026b.app/bin/matlab"
python3 -B "$work/run.py" "$project" --workers 3
~~~

## 口径和表格

- [分组成绩](summary/groups.csv) 中 whole_RMS_cm 对所有已走片段逐趟平均，full_mean_cm 只含该方法完程趟次，common_mean_cm 和 common_arc_cm 只取四个主方法同时完成的路线与种子组合。原路线组 9 个共同完程组合，新路线组 12 个。peak_cm 是全体记录最大绝对横偏。joint 和 returned 保留全部计划弯。
- [逐趟](summary/cases.csv)与[逐弯](summary/turns.csv)中 late_arc_RMS_cm 在逐趟表计算，合并第 2–6 个长弧的真实横偏。每趟独立计算后再等权汇总。新组 MHE、10 s 冻结和持续更新的首个联合达标确认中位数相同，表示到达试题的时间接近。未达标的时间为空，必须同时看分母。
- [逐对差值](summary/pairs.csv)和[路线、种子分组](summary/pair_groups.csv)中 A 减 B，精度只取两者共同完程的组合。lower 表示 A 全程 RMS 更低的趟数。late_wins 表示 A 的第 2–6 长弧 RMS 更低的趟数。达标数、回带数差按全体计划弯计算。
- [加卸载](summary/shocks.csv)从当次变载起观察 6 s，变载控制与原测量保持一致。只有原 online 有同状态取消变载分叉。其他空白列表示不适用或缺少完整恢复，不能视为零。
- [逐趟检查](summary/checks.csv)中 verified_rows 表示相同的采样点数。pure MHE 对齐原 mpc 全趟，fixed 只需同起点及初次发令相同。四个有限学习组核对从起点到冻结拍，包含起点。相同计时索引不表示耗时相同。6 个超时均出现在进程首拍。
- [补充试验入口](comparison_trial.m)沿用原 normal_trial 的地面扰动、车辆、时钟和路径投影。fixed 及 mhe 无学习支路，trace 中相关字段为空，paramsLog 第 35、36 列为横摆增益和偏置。其余三组 half10、freeze30、freeze60 使用 V2 控制器，不额外保存九档预测矩阵。原数据 online、freeze10、half 仍含完整审计。
- trace 列名在 names。时间 t 单位 s，xy 位置、里程 station 和带符号横偏 ey 为 m，向路径左侧为正。command 和 actual 为左右带速半差的命令与响应，单位 m/s。alpha 为 RL 在实发命令中的比重。gates 为完整掉头入口、长弧入口、长弧出口、掉头出口的参考里程。
