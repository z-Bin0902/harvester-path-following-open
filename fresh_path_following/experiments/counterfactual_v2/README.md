# 九档预测仲裁与条件微探测

[中文结果与轨迹图](结果报告.md) · [实验方案](protocol.md) · [逐场成绩](summary/cases.csv) · [逐弯成绩](summary/turns.csv) · [逐趟轨迹和 SHA-256](summary/evidence_index.csv)

本目录在上级工程 fresh_path_following 中使用。MATLAB 从公共测量与参考路径构造候选命令，使用低先验 MHE-MPC 和从头在线学习的 ValueTrack。Controller.m 负责因果回放、未来 16 拍规划、条件探测和实际动作回写。cf_rollout.cpp 积分两种假设响应。counterfactual_trial.m 使用 V1 的原生轮式及履带物理仿真，额外保存预测审计和同状态分叉。

## 直接看成绩或核对已有文件

运行目录为 `fresh_path_following/experiments/counterfactual_v2`。[逐场配对](summary/paired_cases.csv)用于对照同几何、同种子的成绩。[组别表](summary/groups.csv)列出全程、长弧、首弯及出口分母。[短分叉表](summary/withdrawal_forks.csv)给出立即降权与暂缓降权的实走差值。[新会话提示词](../../docs/PROJECT_CONTINUATION_PROMPT.md)

下面的只读检查使用 Python 标准库。它先检查既有预登记摘要，再按索引逐一比对 74 份轨迹和对应的 74 份结束记录，无需启动 MATLAB。

~~~sh
test -f registered_sha256.json && python3 freeze.py ../..
python3 - <<'PY'
import csv
import hashlib
from collections import Counter
from pathlib import Path

with Path("summary/evidence_index.csv").open(encoding="utf-8-sig") as source:
    rows = list(csv.DictReader(source))
assert Counter(row["stage"] for row in rows) == {"1": 14, "2": 48, "3": 12}
for row in rows:
    for file_key, hash_key in (("trace", "sha256"), ("outcome", "outcome_sha256")):
        path = Path(row[file_key])
        assert hashlib.sha256(path.read_bytes()).hexdigest() == row[hash_key], path
print(f"{len(rows)} 趟，{2 * len(rows)} 个原始文件校验通过")
PY
~~~

## 独立重跑 V2

MATLAB 需要 Optimization Toolbox 及可编译 C++17 MEX 的工具链。两种底盘的仿真都用原生物理核。评分和绘图另需带 NumPy、SciPy、Matplotlib 的 Python 环境。可用 `python3 -c "import numpy, scipy, matplotlib"` 检查已选环境。若使用虚拟环境，请在下列命令前激活它。本机 MATLAB R2026b 的启动配置如下，其他机器按安装位置设置。

~~~sh
export MATLAB_BIN="/Applications/MATLAB_R2026b.app/bin/matlab"
export MATLAB_JAVA="$HOME/.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home"
~~~

评分会从项目的 `results/adaptive_shared_v1/runs` 读取 G–J、large 和 E4 的配对基线。本机已有这些记录。若在新环境复现，可用 V1 的 E2 和 E4 入口先生成相应基线。[V1 入口](../../../README.md)

原入口会跳过已有 `trajectory.mat` 和 `outcome.json` 的工况。下面从本实验目录将代码与协议复制到新的空记录目录，再执行物理闭环。所有新日志、图和成绩写到这个副本中，便于和正式证据比较。

~~~sh
PROJECT=$(cd ../.. && pwd)
REPLAY=$(mktemp -d "${TMPDIR:-/tmp}/harvester-v2-XXXXXXXX")
rsync -a --exclude 'runs/' --exclude 'summary/' --exclude 'figures/' ./ "$REPLAY/"
cd "$REPLAY"
export PROJECT
"$MATLAB_BIN" -singleCompThread -batch "smoke_cf(getenv('PROJECT'),pwd)"
python3 run_jobs.py "$PROJECT" 1 4
python3 run_jobs.py "$PROJECT" 2 4
python3 run_jobs.py "$PROJECT" 3 4
python3 score_experiment.py "$PROJECT"
python3 audit_results.py "$PROJECT"
python3 plot_experiment.py "$PROJECT"
~~~

已有原始记录时，也可在带记录的实验副本中只运行末三条命令以重新评分、审计和绘图。`audit_results.py` 会生成新的索引；核对归档文件应使用上面的只读校验，以保存比对依据。

阶段 1 为 14 趟轮式仲裁，阶段 2 为 48 趟探测开关配对。阶段 3 的 12 趟复演用于验证旧控制器及其回撤分叉。程序跳过同目录已有完整记录的趟次；从空的 runs 目录可重新生成全套记录。make_experiment.py 从原版协议构建已登记的 schedule.json，并由原版物理仿真入口生成带日志的试验入口。freeze.py 校验 17 项预登记文件或源代码摘要。

## 单位及观测

- 轮式 uBase、uRL、command、actual 和预测执行量均为后轮 rad。双履带使用左右目标带速的半差，单位 m/s。轮式规划把 RL 原生半差坐标按 −32°/1.05 换为物理角。
- trajectory.mat 包含 trace 与 names、reference 与 gates、audit 与 auditNames、两种分叉记录。gates 的四列为完整弯入口、长圆弧入口、长圆弧出口和完整弯出口。原始真实横偏 ey 以米计，成绩表按厘米计。
- physicalWeight 表示历史回放确定的物理模型权重；alpha 表示实际混入的 RL 转向权。两者逐拍独立保存。probeRequested、probeDelivered 与 mixed 用于核对限幅后的实际下发量。J_0 到 J_8 对应目标权限 0/8 到 8/8。forecastEyM/R 是两模型对选中开环命令的割台横偏预测，实际车每 0.2 s 重新选命令。
- shock_forks.csv 记录同状态取消负载阶跃的影响。withdrawal_forks.csv 中 harm_cm 为实际回撤的 RMS 减去暂缓回撤 1 s 的 RMS，正值表示本次回撤增加了横偏。legacyReplay 单独列出，物理和控制主线逐拍复核，汇总时与原动态基线只计一次。
