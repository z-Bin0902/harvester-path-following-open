# V6 与 V6.1 的实现与复核

[研究报告](结果报告.md) · [图文版](结果报告.html) · [原始记录索引](记录索引.html) · [主协议](protocol.md) · [动作复验协议](transfer/protocol.md) · [速度复验协议](speed/protocol.md)

本目录为 fresh_path_following/experiments/action_v6。独立研究入口，双履带 shifted，无微探测。使用相邻 V5、V4、V3、V2 与原有仿真，不更改默认入口。原始 runs 由现有 Git 规则忽略。在本机按[索引](记录索引.html)逐趟打开。文件传出本工程时，用环境变量 P 指向有依赖的 fresh_path_following 根目录。

## 如何复查

在本目录使用 Python 3，不能加 -O。静态核验只需标准库。重算需要 NumPy、SciPy、pandas、Matplotlib 与中文字体。仿真使用 MATLAB R2026b、Optimization Toolbox 和原项目 MEX。以下命令分别核对公开部分、原始文件摘要、创建临时目录从原轨迹重算所有表与图、在临时目录重跑仿真。

~~~sh
python3 -B check.py
python3 -B check.py --raw
python3 -B recompute.py
python3 -B recompute.py --simulate
~~~

重算从原始记录读取，比较 93 份 CSV 的字节。完整重跑会更换计时和 MAT 文件头，故不作文件相同的断言。重新仿真 V5 同状态分支须有 [V5 旧连续组](../memory_v5/README.md) 的 24 份 adaptive 原轨迹，复演核对另须 V5 开发轨迹。原记录不会被覆盖。配置 MATLAB_BIN 可以选择 MATLAB 可执行文件。报告从 Markdown 用 Node 和 marked 渲染，运行 node render.mjs，可用 MARKED_PATH 指定 marked 的 ESM 入口。

## 控制器如何读写知识

每拍 0.2 s，测量量为割台坐标（m）、航向（rad）、纵速和割台侧速（m/s）、横摆率（rad/s）、两侧带速（m/s），附带公共路径和交互时钟。坐标噪声标准差各 4 mm，航向 0.0014 rad。仿真事件、载荷、地面、几何段号、真值只在驱动和评分中使用。转向半差 u 的范围为 ±1.05 m/s，相邻拍变化不超过 0.105 m/s。左右指令为共同带速减、加 u。

1. [V5 响应学习器](../memory_v5/+memory_v5/Learner.m) 的 z 是实测横摆率、割台侧速、履带半差。已完成的转移使用 x = [z, 本拍实发半差, 上拍实发半差, 1] 和下一拍 z 的增量。以 c = tanh((平均带速−纵速)/0.25) 作为上下文。长期特征为 [x, cx]，全部历史计入，每 10 次交互求一次系数。当拍读出长期 W。近期修正 Δ 每拍用遗忘因子 0.90 的残差岭回归。价值按原实发反馈规则继续学习。
2. [规划入口](+action_v6/Policy.m) 保持原 RL 提案使用 W+Δ，保存其 16 个未来动作。按这条可见提案用 W+Δ 推进 z。对第 j 个提案动作，按 [u、增量、当前履带半差、横摆率] 对比最近 10 个转移。四个尺度依次为 0.21 m/s、0.105 m/s、0.21 m/s、0.105 rad/s。取最小标准化平方距离 d²，K = exp(−d²/2)。这些是开发设定的尺度，不代表跨车标定。
3. [适用性](+action_v6/support.m) 以查询 q = [x, cx] 和长期统计矩阵 G 计算 R = Nf qᵀ(G+Λ)⁻¹q。Λ 沿用长期岭正则，Nf 是近期指数样本权重之和，上限 10。读出当拍可见的 G，它逐拍更新，即使长期系数尚未到十拍写回时刻。定义 E = R/(1+R)，近期权重 λ = K+(1−K)E。高杠杆表示长期信息也弱，不能单凭 K 低就信任长期模型。杠杆是信息覆盖的代理，不是经校准的预测方差。
4. [联合优化](+action_v6/geometry.m) 在每个阶段用 W+λΔ。物理支路的横摆与侧速仍取 MHE，只有共享的履带响应随 λ 改变。16 个权重固定一次，三个速度候选共用，联合优化的两个后续动作序列可以不同，只有首拍共享。下一拍以实际命令和新测量重算。可靠度回放和 RL 提案保留完整当拍响应。这里并未对每个优化变量迭代更新权重。Free 允许首拍在两支路提案区间外，同时保留全部动作和速率约束。trace 的 alpha 沿用旧接口，不是 V6 实际动作权限。直接查看 uBase、uRL、command 及 supportLog。
5. [速度反馈](+action_v6/Policy.m) 保留 V4 的标称转向利用率 ρ，将实发半差以 0.55 旧值和 0.45 上拍值平滑，再除以 1.05 取绝对值得 b。用 max(ρ²,1−(1−b)²) 乘上正的带速与车速差，加至速度反馈。V6.1 的 [速度偏好](speed/+speed_v6/Policy.m) 取 2−0.4 mean((1−K)E) m/s，只改变规划代价内速度偏差的中心。三个候选目标、执行器、实发回写和学习不变。指令在当前共同带速基础上每拍最多改变 0.09 m/s。

## 方法与文件

| mode | 读法 |
|---|---|
| adaptive、anchor、context、step | V5 持续写回、保护起步 60 s、纯长期、每拍求解 V4 |
| both、adaptive_reserve、both_reserve | 只改适用性、只改速度反馈、同时改二者但保留首拍提案区间 |
| allFree_reserve、coverFree_reserve、noneFree_reserve | 已改速度反馈与首拍可行域。联合预测分别全修正、只看 K、仅长期，原 RL 提案不变 |
| bothFree_reserve、bothFree_reserve_nv | V6 和同一方案关闭价值更新 |
| joint、average、maximum、constant | 速度试验 V6.1、按 E 均值、按 E 最大值、恒定偏好 1.6 m/s |
| fixed、mhe、freeze、v4 | Fixed-MPC、MHE-MPC、300 次交互后冻结 V4 响应与价值、V4 持续学习 |

### 路径与分母

- 主轨迹为 runs/批次/r路线_顺序/种子/方法/trajectory.mat，旁有 outcome.json。trace 按 names 读列，t 为秒，ey 为割台横偏（m），yaw 为横摆率（rad/s），controlMs 为毫秒。gates 每行分别为完整弯起点、长弧起点、长弧末、完整掉头末里程，单位 m。rawNav 仅供真值评分。paramsLog 前 18 列为完整响应，第 19–34 列为价值参数。memoryLog 前 18 列是 W，再 18 列是 Δ，均按 MATLAB 列优先展开。第 55 列为 c，第 56 列为近期拟合次数。modelUpdates 是继承的十拍时钟。
- supportLog 每 16 列一组，依次为 λ、原 RL 提案、物理与学习两个优化后序列。前 21 拍沿用 MHE 首拍。速度试验另存 caution，每拍速度偏好等于 2−0.4 caution。trace 的左右原始命令取均值得共同带速指令。
- [同状态分叉](diagnostics/branch_trial.m) 的 point1 在第一处换地共享第一拍后分叉，point2 在末次 B 第一弯长弧末前约 6.4 m。每份 Z 跟随 names，Q 为完整学习参数，startX 记录共同状态。[交叉回放](diagnostics/rewire.m) 的 streams.mat 含 4 种差速与 2 种共同带速。强制提前差速从共同状态后开始并投影回限幅，绝不作为控制器输入。
- [试题生成](diagnostics/action_test.m) 对同一车辆状态施加六种动作。[预测评分](predict6.py) 只用起点测量、实发历史与已知试题动作。车身局部横移以起点姿态为基准，状态从实测值起步，纵速保持常数，横摆与侧速随模型变化。固定增量分类时，若起点与终点命令异号算反向，幅度下降算减小，零增量算维持，其余含触限的非零加大请求算增大。六条动作、同趟时间窗均相关。
- [历史残差评分](risk6.py) 用状态、滑移、动作变化、纵速与共同指令差的高斯相似度。历史项 j 仅接纳 j+5 ≤ 当前拍的实测窗口。将相似度加权的历史残差与一票先验 mean(λ)D 合并估计 r。以平方误差预计收益 2Dr−D² 排序，将 r 投影到 0 和 D 之间给出连续预测。分数有正有负，没有作为转向权使用。密集历史距离在离线计算，尚未验证实时预算。
- [独立输入测试](action_exam.m) 沿用 V5 正弦叠加命令，取 156 个重叠 1 s 窗口，最大半差约 0.65 m/s。这里用独立样本的真实纵速和真实起点考响应模型，控制器看不到考试。模型在某时刻通过不保证随后保持。五次访问的长期考试取新地面首个响应到来前的长期系数，配上试题各起点上下文。
- [逐拍验证](audit6.py) 和 [独立权重重建](query6.py) 核验实发历史、测量噪声、时钟、学习矩阵、首拍与预测约束。[调速复查](speed_score.py) 再核验速度偏好和匹配条件。[恢复与超时](recovery.py) 保留失败与超时。约束求解的首拍计算时间不含离线评分。

### 试验清单

| 批次 | 趟数 | 原始路径表 |
|---|---:|---|
| pilot、drive、design、adapt | 108+96+144+72 | [初试](summary/pilot_records.csv) · [速度](summary/drive_records.csv) · [覆盖](summary/design_records.csv) · [长期](summary/adapt_records.csv) |
| test、longrun、recheck | 648+72+18 | [主留出](summary/test_records.csv) · [连续](summary/longrun_records.csv) · [旧例](summary/recheck_records.csv) |
| transfer | 48 | [连续复验](summary/transfer_records.csv) · [动作分叉](summary/confirmation_trials.csv) |
| timing、speedtest、continued | 72+168+24 | [速度开发](summary/timing_records.csv) · [短程确认](summary/speedtest_records.csv) · [连续复查](summary/continued_records.csv) |

[新路线 V6.1](runs/speedtest/r4179529_ABA/813137/joint/trajectory.mat) · [配对 V5](runs/speedtest/r4179529_ABA/813137/adaptive/trajectory.mat) · [连续 V6.1](runs/continued/r3458311_ABABABABABA/683213/joint/trajectory.mat) · [动作试题](runs/confirmation/r3458311_ABABABABABA/683213/bothFree_reserve/actions.mat) · [文件摘要](summary/raw_files.csv)

## 总结

从原始实发与测量核对学习过程，从同状态分支判断因果，从独立驾驶比较实际跟踪。动作评分旁路不干预驾驶，主方案与追加方案的选择和验证分开记录。
