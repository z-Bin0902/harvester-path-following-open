# V5 仿真与复现

[中文研究报告](结果报告.md) · [图文版](结果报告.html) · [原始轨迹浏览](记录索引.html) · [主协议](protocol.md) · [长时协议](extended/protocol.md)

在 fresh_path_following/experiments/memory_v5 运行。代码依赖相邻 capacity_v4、feedback_v3 和 V2、原工程。没有改动默认控制器。MAT 与 JSON 原始运行记录由仓库的 runs 忽略规则保留在本机。报告和汇总表可单独阅读。移出项目时以环境变量 P 指向原 fresh_path_following 目录。

## 核验和重算

~~~sh
python3 -B check.py
python3 -B check.py --raw
python3 -B recompute.py
~~~

第一行仅使用标准库核验输入、结果、文档链接和分母。第二行还核对本地 2,100 个 MAT、1,272 个 JSON 和 12 个 V4 源文件。第三行在新临时目录只读引用 runs，复算所有 CSV 和图，逐字节比较 41 张表。留出前的 [registered.json](registered.json) 与 [扩展登记](extended/locked.json) 锁定各自的控制器、协议和清单。事后分叉、评分和文字与结果一起列入 [最终摘要](results_sha256.json)。成绩包含运行时间，重新生成仿真时计时和文件哈希会变化。

~~~sh
export MATLAB_BIN="/Applications/MATLAB_R2026b.app/bin/matlab"
python3 -B recompute.py --simulate
~~~

这条命令在新的临时副本单进程重跑所有仿真，需要足够磁盘空间及 MATLAB 许可证。可按本机配置设置 MATLAB_JAVA。原始记录中 12 趟 V4 基线的核对需要本地 V4 轨迹。首次运行自动在临时缓存编译 MEX。实测环境为 macOS Apple Silicon、MATLAB R2026b、Optimization Toolbox、C++17、Python 3.12、NumPy 2.3.5、SciPy 1.18.1、pandas 2.2.3、Matplotlib 3.11.2。绘图需中文字体。需要重建 HTML 时使用 node render.mjs，依赖 marked，可用 MARKED_PATH 指定 marked.esm.js 文件。

## 控制方法

[响应学习器](+memory_v5/Learner.m) 继承原工程的 ShadowValueRL，[仿真驱动](memory_trial.m) 只在控制器首次调用前装入这个学习器。沿用 [V4 首拍规划和速度反馈](../capacity_v4/+capacity_v4/Policy.m)，原速度与价值估计、执行器、状态测量和实发回写不变。入口只见测量、实发量、路径和本趟交互时钟。分叉的强制比较只在独立诊断脚本中启用。

每 0.2 s 一次转移。z 为横摆率、割台侧速、实际履带半差。x 为转移开始时的 z、该拍半差实发命令、上拍命令和常数 1。y 为下一次 z 与起始 z 之差。c 为 tanh((平均实测带速 − 车速)/0.25)，速度单位 m/s。拟合历史时使用转移开始的 c。作出新决策时使用刚测得的 c。

~~~text
f = [x, c x]
长期统计 G = Σ f fᵀ，B = Σ f yᵀ
长期矩阵 C = (G + D₁)⁻¹ B
当前读取 W = C[1..6] + c C[7..12]
短期统计 Gf ← 0.90 Gf + x xᵀ，Bf ← 0.90 Bf + x yᵀ
短期修正 Δ = (Gf + D₂)⁻¹ (Bf − Gf W)
当拍响应预测 z_next = z + (W + Δ)ᵀ x
~~~

上式采用列向量。D₁ 对角为 (0.012, 0.012, 0.012, 0.004, 0.004, 0.035, 0.05 × 5, 0.5)，D₂ 对角为 (0.10 × 5, 5)。控制器每 10 次交互重估长期矩阵，短期修正逐拍计算，第 10 次交互才开始部署，前 20 次交互仍直接用基线。固定长期矩阵后，W 仍随测量变化。短期解会把最近的样本按当前 W 重新解释。0.90 的权重半衰期约 1.32 s。各回归仅保存定长统计矩阵，不向控制器传递未来状态。

| mode | 对照定义 |
|---|---|
| v4、freeze、step | 原 gservo、从 60 s 起冻结原 RL 响应与价值、原遗忘回归从第 10 次起每拍求解 |
| anchor、read | 两者前 300 次交互完全一致。之后都停止写入长期矩阵，前者逐拍修正，后者只检索 |
| adaptive、context | 持续写入长期矩阵，前者加短期修正，后者只检索 |
| short、dual | 在持续写入和短期修正的基础上，前者将长期统计也按 0.989 衰减，后者从长期特征中去掉 c x |
| novalue、fixed、mhe | anchor 从起步关闭价值更新、Fixed-MPC、MHE-MPC |
| long、batch、aligned | 开发组专用。单一无遗忘回归、dual 每 10 拍部署修正、按各转移自身的 c 计算长期预测残差 |

## 轨迹与分母

- [完整驾驶清单](summary/records.csv) 和 [长时清单](summary/long_records.csv) 的 mat 均相对当前目录。每份 trajectory.mat 的 trace 按 names 读列。x、y、ey 单位 m，横偏左正。t 为 s，yaw 为 rad/s，command 为实发半差 m/s，actual 为实际半差 m/s。末行有计算记录，无新的交互。alpha 沿用 V4 的历史量，不能解读为当拍分权。
- paramsLog 的第 1–18 列为已部署的 6 × 3 响应矩阵，按 MATLAB 列优先展开。第 19–34 列为价值参数。memoryLog 的第 1–18 列为当前读取的 W，第 19–36 列为短期修正，第 37–54 列为长期矩阵中对应 c x 的部分，第 55–58 列为 c、累计短期求解次数、里程和时间。原控制器两侧的 modelUpdates 是继承的十拍计数，不能当作 anchor 持续改写长期矩阵的次数。anchor 最多写入 30 次。step 不使用 c，记录的是首值，原 V4 和纯 MPC 无 memoryLog 有效值。
- [独立考试](exam.m) 的 nav 为 181 个时点 × 8 通道 × 3 种地面。按照输入限制生成独立动作，不给学习器。每次排除起步 20 拍，取 156 个重叠的 1 s 窗口。[重建拟合](identify.py) 复查实际部署矩阵。[独立评分](retention.py) 区分本车历史 own 与共同历史 v4。每次用窗口首状态、过去命令、未来已指定命令和固定矩阵滚动 5 拍。横向位移用实测纵速及预测横摆率、割台侧速做梯形积分，对照实际割台 XY 在窗首横轴上的位移。使用真实传感器通道的无噪声版本，只用于离线考查转向响应。横摆率终点和割台侧速终点另计。
- [完整评分](scoring.py) 独立核对车况、起点、噪声、载荷、参数、输入约束和速度积分。[汇总](aggregate.py) 按趟、路线和种子配对。new 与 back 在 ABA、BAB、ACA 指进入新工况和回到原工况，在 AAA 指同位置的空切换，mix 的两个事件指加载和卸载，arc3 与 arc5 仅表示弯号。
- [长时实验](extended/score_long.py) 从第 2 对弯开始计访问。pair 为第一弯入口至第二弯出口之间所有点，包含中间路段。每次访问的长期考试使用换地当拍已存知识和独立测试窗首测量。deployed_cm 使用换地当拍正在用的矩阵，当时尚未见到新地面的第一份响应。
- [换地分叉](diagnostics/fork.inc) 与 [末段分叉](diagnostics/score_repeat.py) 的 Z 按 names 读列，Q 为每拍模型和价值，startX 为第一条共享命令执行后的车辆状态。前者 live、read、fixed、write、recent 依次为保留起步模型并修正、移除修正、锁死切换当拍部署矩阵、用截至当拍的全部历史重拟合长期矩阵、仅用过去 300 个转移重拟合。后两者仍保留短期修正。末段 live 表示持续写回，latest 与 read 固定分叉当拍最新长期矩阵，early 与 earlyread 恢复第 60 s 长期矩阵，名称含 read 时撤掉短期修正。point 1 为入口前约 6.4 m，point 2 为长弧结束前约 6.4 m。出弯分叉的完整弯成绩补上分叉之前共享的原轨迹，转出成绩完全来自实际分支。

## 本地记录示例

[硬地返回原 V4](runs/test/r1094117_ABA/351061/v4/trajectory.mat) · [同场保留起步模型](runs/test/r1094117_ABA/351061/anchor/trajectory.mat) · [独立响应](runs/exam/1094117.mat) · [长时持续写回](runs/longrun/r1883759_ABABABABABA/448013/adaptive/trajectory.mat) · [转出前最新模型加修正](runs/exit/r1883759_ABABABABABA/448013/point2_latest.mat) · [相同状态只读](runs/exit/r1883759_ABABABABABA/448013/point2_read.mat)

## 总结

完整驾驶、同状态干预和独立动作预测分别计数。保留期内的学习过程全部来自单趟实际交互。
