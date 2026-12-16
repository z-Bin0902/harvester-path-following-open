# 液压命令与持续学习的仿真复核

[中文结果](结果报告.html) · [本机原始记录索引](记录索引.html) · [逐起点配对](summary/locked_paired.csv) · [原接口记录核查](summary/input_audit.csv)

## 1　范围与入口

研究目录独立于原控制器。没有车上驱动程序、毫安换算或硬件标定。`api.hpp` 只向控制器提供割台位置、航向、前进速度和已发命令。`main.cpp` 管理模拟器、测量及记录。`hydraulic.hpp` 实现渐进制动和轮式转向链，`lock.py` 实现单侧锁止，`minimum.py` 增加过短脉冲失效对照。`build.py` 从项目 `src/+dualtrack/advance.cpp` 和 `src/+wheeled/wheel18.cpp` 拿取底盘导数，替换履带速度伺服，保留接地力和轮式后桥执行器。原文件不改。

`policy.hpp` 与 `drive.hpp` 为控制器源码。近期的 11 拍实发动作预测横摆角速度，车速情境项、累积回归和遗忘因子 0.91 的近期修正共同作用。车速取该条响应区间起点的实测值。纵向用 5 拍前进电流与绝对通电占比、速度和速度差预测。误差平方、航向误差平方的非负价值权重由 12 步折扣回报加慢更新的自举目标估计。优化窗口 14 拍，即 2.8 秒。控制器每趟重置，有粗略的响应先验，没有跨趟网络训练，也没有随机权重冷启动。

联合规划先用初始转向序列预测五种电流修正下的车速，再分别解转向序列，兼顾进度、横向误差和指令变化。未来速度对新转向序列的反馈只作一轮近似，转向响应系数在窗口内按当前车速查询。先前速度乘子、去除乘子和全序列离散搜索的改动集中在 `supplement.py`。默认规划只在发出前把首拍取整。时长正号为左，负号为右，0 为直行。每 200 毫秒最多发一个方向，默认假定底层可在拍内定时释放。轮式直接规划方向盘目标角及其增量。后轮等效角不参与反馈。

## 2　怎样识别每个控制器

| 文件名中的标识 | 实现与学习状态 |
|---|---|
| unscaled | 前进电流与开关时长联合规划，持续学习车辆响应及后续代价。转向通道不预乘车速，保留车速条件 |
| unscaledhold | 同一控制器在第 300 次交互后固定模型与价值参数，实发历史、车速查询和比例积分调速继续 |
| unscaledmodel | 同一联合规划，学习转向和速度响应，终端价值恒为零 |
| unscalednow | 近期修正改为以当前车速重新解释历史 |
| proportional、p_hold | 加回转向的车速乘子，持续学习或 60 秒后停更 |
| discrete、discretehold、discretemodel、discretenow | 对全序列作有限次离散坐标搜索，依次为持续学习、停更、只学响应、以当前车速解释历史 |
| colearn、cofreeze、comodel、conow | 渐进制动初试的电流与转向联合规划，预乘车速，依次采用上列四种学习设置 |
| online、freeze、response、currentcontext | 独立转向规划，持续学习、60 秒后停止、仅学响应、按当前车速重算。轮式给方向盘目标角，履带给开关时间，速度另调 |
| fixed | 固定响应模型做滚动转向规划，从不学习，速度另调 |
| pursuit、valvepd、twist | 几何纯追踪、速度补偿与航向比例微分本地适配、超螺旋滑模本地适配。独立调速，参数全程固定，详见 `tune.py`、`gains.json` |
| blind、grid40、control40 | 持续学习的联合规划。20 毫秒发令网格且短于 40 毫秒被忽略、改为 40 毫秒网格、40 毫秒网格且无额外忽略 |

## 3　试验批次和复现

按本机阶段记录划分为[初试](protocol.md)、[模型检查](supplement.md)、[单侧锁止](lock.md)和[最短生效时间](minimum.md)。各有本地清单与散列，非外部预注册。共 4,792 份闭环记录、7,048,854 个控制间隔。含重复运行、相同动作和成对反事实，文件内容散列共 4,528 种。不能将运行数当作独立样本量。开发、调参和单动作探针均不计入此数。原始记录由项目忽略规则保留在本机。

| 批次前缀 | 含义 |
|---|---|
| locked、lockfast | 单侧锁止四弯，1.2 和 2.0 m/s，各用相同 48 个起点 |
| lockgrid、lockdelay、minimum | 时长分辨率、队列时延、过短指令被忽略。前两者以 locked 中种子 55163 的 16 趟为共同参考 |
| locklit | 单侧锁止，论文公开速度组合，本地路线及算法适配 |
| field、fast | 轮式主试及提速，另含渐进制动履带组。field 也是模拟，无田间采集 |
| wheellane、literature | 轮式缓弯和双移线、渐进制动的低速文献工况 |
| delay、granularity、repeat、pulse、extra、strong | 初试时延与时长、原起点复核、模型敏感性、追加路线、制动力加倍 |

在本目录用 Python 3、NumPy、pandas、SciPy、Matplotlib、C++17 编译器和中文字体。本机为 macOS、clang++，其他平台浮点或随机分布的实现可能不逐字节相同。生成网页另需 Node.js 和 marked，或设置 `MARKED_PATH` 指向 marked.esm.js。编译成果位于 `build/`，无需 MATLAB。使用已封存的 `paths/` 和 JSON 清单重放，不依赖前代的原始轨迹。仅重新提取历史路径或重新运行 `audit_interface.py` 时需要前代本机记录。

~~~sh
python3 -B check.py
python3 -B replay.py --smoke
python3 -B replay.py locked lockfast lockgrid lockdelay minimum locklit
python3 -B score.py locked lockfast lockgrid lockdelay minimum locklit
~~~

重放默认只补缺失，`--replace` 会覆盖选中批次现有的轨迹。完全复算时先生成所有批次，再运行以下步骤。`score.py` 复核实发与取整、信息更新次数、停更前一致性、航向差、割台横偏和窗口定义。

~~~sh
python3 -B replay.py field fast delay granularity literature wheellane repeat extra strong pulse locked lockfast lockgrid lockdelay minimum locklit
python3 -B score.py field fast delay granularity literature wheellane repeat extra strong pulse locked lockfast lockgrid lockdelay minimum locklit
python3 -B probes.py
python3 -B verify_physics.py
python3 -B aggregate.py
python3 -B recovery.py
python3 -B figures.py
python3 -B records.py
node render.mjs
python3 -B check.py --raw --docs
~~~

本轮复核了 1,376 份模拟锁止记录的 2,077,705 拍，包括延迟、跨拍持续、过短脉冲和终点截断。另对 132,829 个履带、42,298 个轮式间隔，从相同状态与延迟队列各用正常步长和半步长积分一拍。最大割台位置差分别为 0.534 和 0.0224 mm。它只检查单拍数值敏感性，不证明动力学已被实车验证。[履带检查](summary/locked_step.csv) · [轮式检查](summary/wheel_step.csv)

## 4　数据字典

- 每趟原始记录为 `runs/批次/三位编号/控制器.csv`。对应 `summary/批次_cases.csv` 提供原始路径、SHA-256、工况、轨迹指标和终止原因。有完整弯道时另存 `summary/批次_turns.csv`。编号只在各自批次有意义。`paths/*.txt` 五列为弧长、X、Y、航向和曲率，`*.gates` 为弯道起点、长弧起止与完整出口，位置单位 m。
- `time` 单位 s，`s` 为参考线里程 m，`ey` 为割台带符号横偏 m，左正右负。`x,y,psi,v` 是仿真割台位置 m、车身航向 rad 和前进速度 m/s，`mx,my,mpsi,mv` 为控制器可见值。独立高斯噪声标准差为 4 mm、4 mm、0.0014 rad 和 0.008 m/s。
- `current` 为无量纲电流，区间 0–1，每拍变化不超过 0.075。`side` 左 1、右 −1、直行 0，`ms` 为通电毫秒数。`hand_target_deg` 为方向盘目标角。`signed_action` 是实际下发命令编码，`unconstrained` 为接口最终量化前的计划。控制器看不到 `kg,soft`、履带速度、制动状态、上一拍真正锁住的毫秒数、`steering_wheel_deg,rear_deg,pressure_diagnostic`。
- `yaw_predict` 为对随后一拍的横摆角速度预测，`measured_yaw` 是前一拍的航向差估计，单位 rad/s。终止行未调用控制器，预测和计数沿用上次值，实发列为零，不能计入动作。`updates,drive_updates,critic_samples` 分别记录响应更新样本、纵向样本、价值样本，模型求解并非每个样本一次。
- `stop` 为 0 时继续，1 完程，2 连续六个采样点越界（横偏超过 2 m 或航向差超过 90°），3 超时，4 积分失效。全程误差仅对完程统计，比较用共同完程，未达事件或出口在相应成功率中记失败。`summary/matched.csv` 中误差差为研究方案减对照，负值表示降低。`summary/input_audit.csv` 是旧接口的独立核查，带速列后缀 ms 代表 m/s，和开关毫秒字段不同。

## 总结

先核查动作接口和最短有效指令，再比较逐趟跟踪、加载恢复和学习。所有原始轨迹、未完成案例和研究阶段均可独立追溯。
