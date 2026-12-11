# 双履带收获机仿真模型

这个模型用于检验控制器初次遇到一种新底盘时能否边开边学。车辆用两条独立驱动的履带转向，跟踪点在机体前方的割台中心。控制器与评分程序各有自己的路径投影。控制器使用导航和编码器，评分程序用仿真真值重建割台轨迹。[Simulink 模型](../models/DualTrackHarvester.slx) · [结构与信号图](../results/dualtrack_20261208/figures/双履带结构与控制器信息边界.png)

## 打开和运行

在 MATLAB 中将当前目录设为 fresh_path_following，运行下面的命令。入口会添加项目路径，在需要时用本机 C++17 MEX 编译器构建动力学模块。直接点 Simulink 的运行按钮可重放 12 秒示例，先直行再以左右不同的带速转弯。

```matlab
open_dualtrack_harvester
```

如要在 Simulink 回放本轮第一条恶劣六 Ω 路线，可运行下式。输入为实际送到两侧履带的命令及逐拍地面条件。入口把数据加载到内存中的模型工作区。

```matlab
open_dualtrack_harvester('results/dualtrack_20261208/runs/r17333_6/adverse/io/34123/run.mat')
```

也可以单独推进一个控制周期。左右顺序固定，速度单位是 m/s。下面的两条履带起初均以 2 m/s 转动，随后下发左慢右快的命令。

```matlab
addpath('src')
dualtrack.prepare();
p = dualtrack.vector(dualtrack.vehicle("base", 0));
x = [0; 0; 0; 2; 0; 0; 2; 2; 0; 0];
field = [.73; .73; .45; .032; 0; 0; 0; 0];
[xNext, navIdeal, contact, headerTrace] = ...
    dualtrack_step(x, [1.7; 2.3], field, p, 0.2, 0.01);
```

运行 `run_dualtrack_study('all')` 可生成路线、运行开环校验和闭环试验、回放 Simulink。多进程运行使用 `python3 tests/dualtrack/launch.py --workers 5`。在 Python 装有 NumPy、h5py、Matplotlib 的环境中，依次运行 `tests/dualtrack/readout.py` 与 `tests/dualtrack/figures.py` 可从 MATLAB 原始记录重建成绩和图像。[实验登记](../tests/dualtrack/protocol.json) · [已运行的版本指纹](../results/dualtrack_20261208/implementation_lock.json)

## 车辆与地面

车辆状态为 $[X,Y,\psi,u,v,r,b_L,b_R,D_L,D_R]$。前三项是质心平面位姿，接下来三项是机体前向速度、侧向速度和横摆角速度。$b_i$ 是带速，$D_i$ 是经过液压响应滞后后作用于履带的等效驱动力。机体系前向为正 $x$，左向为正 $y$，逆时针横摆为正。割台位置为 $(X+a\cos\psi,Y+a\sin\psi)$，割台在机体系的侧向速度为 $v+ar$。[可执行动力学](../src/+dualtrack/advance.cpp)

每条履带有前后两个接地点。对坐标为 $(x_j,y_i)$ 的接地点，纵向滑动速度为 $b_i-(u-r y_i)$，横向擦地速度为 $v+r x_j$。两项速度经过平滑饱和后乘以分配到该接地点的法向载荷和对应附着系数，再投影到各向异性的摩擦椭圆内。四个接地点产生的力和力矩驱动车体。$F_x^{\rm ext},F_y^{\rm ext}$ 包含坡面重力分量和行驶阻力。

$$
\begin{aligned}
m(\dot u-rv)&=\sum F_{x,ij}+F_x^{\rm ext},\\
m(\dot v+ru)&=\sum F_{y,ij}+F_y^{\rm ext},\\
I_z\dot r&=\sum(x_jF_{y,ij}-y_iF_{x,ij}),\\
\tau_i\dot D_i&=\operatorname{sat}\!\left(K_i(b_i^{\rm cmd}-b_i)\right)-D_i,\\
m_b\dot b_i&=D_i-\sum_jF_{x,ij}-c_b b_i .
\end{aligned}
$$

下表给出两组私有车辆配置。参数为本次压力试验的工程假设。质量、惯量与液压滞后尚待真实车辆标定。接地模型描述平面滑移与擦地，适用范围限于这一层级。稻田中的履带滑移和实际转向半径偏差，在实车研究中有观测依据。[车辆参数源](../src/+dualtrack/vehicle.m) · [履带联合收获机田间转向研究](https://www.sciencedirect.com/science/article/pii/S153751102100218X) · [履带收获机底盘转向试验](https://doi.org/10.3390/agriculture14010065)

| 私有量 | 基础车辆的设计范围 | 机械失配车辆的设计范围 |
|---|---:|---:|
| 空载质量 | 5,840–6,360 kg | 6,700–7,500 kg |
| 空载横摆惯量 | 10,050–10,950 kg·m² | 14,550–16,050 kg·m² |
| 履带中心距 | 1.88–2.00 m | 2.08–2.26 m |
| 割台超前距离 | 1.97–2.13 m | 2.37–2.57 m |
| 左侧液压时间常数 | 0.115 s | 0.21–0.25 s |
| 右侧液压时间常数 | 0.125 s | 0.365–0.435 s |

恶劣工况沿固定的世界坐标土壤图改变左右附着和滚阻，同时引入纵横坡、左右法向载荷不均以及 0–1,900 kg 的时变载荷。导航噪声、缓慢偏置和失锁单独生成。在失锁期间，陀螺仪和带速编码器继续工作，位置用上一拍可用的割台速度和当前角速度递推。故障注入发生在传感器边界，评分一直使用真实割台位置。[地面与负载](../tests/dualtrack/track_field.m) · [导航与失锁](../tests/dualtrack/track_nav.m)

## 模型对控制器可见的信息

控制器可见公开参考路径、2.0 m/s 目标速度、5 Hz 采样周期、发过的命令、命令限幅、割台导航估计、横摆角速度和左右带速。试验规定左右履带速度指令的半差限于 ±1.05 m/s，半差变化率不超过 0.525 m/s²。各方法共用纵向调速器。私有质量、转动惯量、履带间距、附着、坡度、载荷、原始真值和接地力只用于仿真与评分。[控制器的唯一逐拍输入](../tests/dualtrack/TrackController.m)

本次独立输入输出学习器从随机的小幅转向系数开始。预测器初始采用上一拍响应作为下一拍预测，模型修正系数为零。记 $z_k=[r_k,v_{{\rm 割台},k},(b_{R,k}-b_{L,k})/2]^\top$，$d_k$ 是实际下发指令的半差。每个新转移用 $\phi_k=[z_k^\top,d_k,d_{k-1},1]^\top$ 拟合 $\Delta z_k=z_{k+1}-z_k$。以固定遗忘系数 0.989 更新样本充分统计量，每 10 个有效转移求解一次带初始正则的最小二乘系数。预测时 $\hat z_{k+1}=z_k+\hat\Theta^\top\phi_k$。规划器用该响应模型评估未来 28 拍的可行履带速度命令。跟踪代价继承横偏、航向误差、横偏变化率和命令增量四项。起步探索持续 4 秒，后续数据均来自正在执行的作业。[实测响应拟合](../tests/dualtrack/TrackController.m) · [规划器](../tests/dualtrack/io_rollout.cpp)

另一组把上一轮轮式车辆的 ForecastOmega 保留下来，用已知指令范围将等效转角映射为左右履带速度半差，并用两条履带编码器的实测差值反馈。这个对照沿用原来的学习参数和规划器。新旧两套方法均从各自的随机初态开始，均采用同一 0.2 秒控制周期。它们的预测模型、遗忘系数与寻优实现有差别，因此两套系统的成绩代表整套方案的差异。[原方法](../tests/continual_omega/forecast/ForecastOmega.m)

## 信号与验收

| 模型端口 | 内容与顺序 |
|---|---|
| 左右命令 | 左履带线速度指令、右履带线速度指令 |
| 环境输入 | 左纵向附着、右纵向附着、侧向附着、滚阻系数、世界 $X$ 向下坡分量、世界 $Y$ 向下坡分量、附加载荷、左右静载分配偏量 |
| 理想导航与编码器 | 割台 $X,Y$、机体航向、机体前向速度、割台侧向速度、横摆角速度、左带速、右带速 |
| 接地诊断 | 左右纵向滑动速度、左右纵向反力、左右侧向力、最大摩擦利用率、总质量、实际输入的两条命令 |

开环验收包括静止、等速直行、左右命令镜像、地面附着变化、摩擦椭圆和积分步长减半。正式闭环在 MATLAB 使用与 Simulink 块相同的原生动力学，每次掉头之间保留完整车辆与控制器状态。另将硬地与恶劣工况各一趟的每拍指令和环境重放进 Simulink，并只用已记录的导航、编码器和公开路径重放五种策略。原始数据包括 100 Hz 割台真值、5 Hz 测量与下发命令、环境、接地力、两条履带实际带速及学习计数。[物理验收](../results/dualtrack_20261208/physics_check.json) · [Simulink 与输入隔离复核](../results/dualtrack_20261208/replay_check.json) · [原始记录](../results/dualtrack_20261208/runs/)
