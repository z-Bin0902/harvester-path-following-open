# 三个失配 Plant 的入口与使用边界

本次按用户批准新增三个独立可选的 Plant 配置，共用原 `plant_known_18state_sfun` 十八状态物理方程。保留原基准入口及结果；不修改 MPC 核心、MHE 算法、RL 策略、奖励、预测方程或物理限位。

## 三个入口

| Plant | 构造函数 | 必须显式提供的数值 | 实验结果分类目录 |
|---|---|---|---|
| 固定参数失配 | `plant_fixed_parameter_mismatch(nominalPFCS,payloadKg)` | 与名义初始值不同的恒定载荷 | `results/plant_mismatch/fixed_parameter_mismatch/` |
| 时变参数失配 | `plant_time_varying_mismatch(nominalPFCS,timeS,payloadKg)` | 从未知初值出发的非恒定载荷曲线 | `results/plant_mismatch/time_varying_mismatch/` |
| 时变失配与扰动 | `plant_time_varying_disturbed_mismatch(nominalPFCS,timeS,payloadKg,disturbance)` | 相同载荷曲线及侧向外力时间表、作用高度 | `results/plant_mismatch/time_varying_disturbed_mismatch/` |

载荷单位 kg，时间单位 s；`disturbance` 包含 `time_s`、`lateral_force_n`（车体系侧向力，N）、`application_height_m`（距地面高度，m）。外力从零开始、最终回到零，节点间线性插值；载荷使用现有准静态线性插值和端点保持。仿真时长必须覆盖全部预定载荷／外力节点，不得静默截掉尚未发生的变化。

没有默认实验载荷、变化率、外力幅值或时序。三个分类目录已包含 2026 年 9 月分别运行的失配跟踪结果，入口见下文。载荷受调用者名义 PFCS 的 `mass_model.payload` 所声明范围约束，当前工程为 0–2300 kg；范围检查通过不代表任意变化率或外力都有实测依据。

## 名义配置与真实参数隔离

构造函数接收固定的名义 PFCS 配置，保存其初始名义载荷，并将该配置独立留给控制器。实际 Plant 只改变载荷曲线，由现有质量模型统一计算质量、质心、轴距分配、高度和横摆惯量；轮胎等原始参数不随意改写。

本阶段应继续使用已采用基准的名义配置。对应当前空载、侧偏刚度倍率 1.10 的准备与核验示例为：

```matlab
nominalPFCS = init_pfcs18_params();
nominalPFCS.plant.Calpha0 = 1.10 * nominalPFCS.plant.Calpha0;
[~, nominalAudit] = fixed_mpc_initial_parameter_snapshot(nominalPFCS);
assert(strcmp(nominalAudit.sha256, ...
    'df5c341aa2aaca23dee6fa1ecb2771f631c3331584d0bdcf9ef4e542c50ebc6f'));
```

三种 Plant 应使用同一份 `nominalPFCS`；固定失配载荷应等于另外两类的初始载荷，后两类应使用完全相同的载荷时间表。两套 MPC 继续使用原温和组权重、周期、时域和约束；权重仍由既有测试上下文显式传入，没有更改默认值。RL 使用已最终采用的 `small_joint_20260914_212745_527/final_state.mat`。

在新分支中，Fixed-MPC 和 MHE-MPC 分别通过自己的名义模型函数读取独立名义配置；前者保持参数固定，后者允许现有测量驱动的更新。原来“从当前场景 Plant 复制真实初值参数”的策略仅保留于旧基准调用。控制器输入端口保持 Sensor 来源；载荷曲线、外力时序不进入控制器。RL 新分支拒绝探索噪声。

## 接入场景运行器

新分支必须同时使用 `loadId="variant"` 和空的 `plantOverride`，避免旧空载／满载开关或二次参数覆盖把新配置抵消。旧调用签名及旧默认行为继续有效；可选参数为空也走旧基准分支。

```matlab
% variant 由上面的三个构造函数之一产生；其数值须预先确定。
% ctx 使用已采用的 MPC 权重；rlContext 关闭探索并明确 ode15s。
runFixed = fixed_mpc_scenario_runner(path,vxRef,"variant",sensorProfile, ...
    seed,initialErrors,struct(),tEnd,ctx,[],variant);
runMhe = mhe_mpc_scenario_runner(path,vxRef,"variant",sensorProfile, ...
    seed,initialErrors,struct(),tEnd,"M4",ctx,"JOINT_PAPER",variant);
runRl = rl_td3_scenario_runner(path,vxRef,"variant",sensorProfile, ...
    seed,initialErrors,tEnd,frozenPolicy,struct(),rlContext,variant);
```

运行器仍只返回记录，不自动写实验文件。新记录附带 `meta.plant_variant`，保存类别、载荷、外力、名义来源声明；`logs.environment` 保存 Plant 实际八维外部输入。真实载荷及质量属性仍通过原 Truth 字段进入 Analysis。后续实验驱动应在对应分类目录下创建独立运行子目录并按既有生命周期机制封存，禁止覆盖原结果。

## 验证与资格

`run_mismatch_plant_validation` 运行配置／隔离单元检查及原基准、三个失配 Plant × 三种控制器的三秒接口检查。测试夹具采用 300 kg 恒定载荷、300→301 kg 缓变及最大 100 N 的侧向力，仅用于检查接口，**不是用户已确定的实验强度**，也不构成完整路径性能比较。

验证包括原基准与既有记录的早期命令／测量一致性、载荷生效、外力生效、名义参数未随真实载荷变化、RL 冻结输出和真值接线隔离。核心源码与已采用策略文件在检查前后核对哈希。首次集成失败即停止并保留已保存原始数据。

2026-09-15 实际验证完成：十一份文件静态检查无提示，十七项配置检查、十二项三秒闭环检查全部通过。三条原基准在 0–2.8 s 控制采样点的命令及测量序列与既有记录差为零；九条失配记录的载荷、侧向外力核对误差均为零。两套 MPC 保留原名义参数，RL 冻结动作复现及真值隔离通过，受保护源码与策略哈希前后不变。三秒时限结束不代表完整路径跟踪完成。

证据保存于 [接口验证目录](../results/mismatch_plant_validation/interface_20260915_175538_023)，共二十九个文件，已封存、完整性匹配、无写锁；内容树 SHA-256 为 `f0020a2ef3704d539b3d162872e152c7fd64a38cc7a37a99e180cd6913d62115`。该目录与三类完整实验结果目录分开保存。

三类工况随后各执行四条路径、三档车速和三种当期控制器的 36 次跟踪仿真，合计 108 次。9 月工作包中的 RL 使用当时的第 30 次 Actor 更新策略，名义配置、载荷与外力按各包登记复现。[1200 kg 恒载](../results/plant_mismatch/fixed_parameter_mismatch/payload_1200kg_20260915_181617_848/README.md) · [递增载荷](../results/plant_mismatch/time_varying_mismatch/payload_ramp_1200_to_2300_20260915_201604_868/README.md) · [递增载荷及侧向力](../results/plant_mismatch/time_varying_disturbed_mismatch/payload_ramp_force_1000N_20260917_205346_358/README.md)

## 定版控制器的结果入口

12 月 1 日在同一 18 状态车辆上，以定版 Fixed-MPC、MHE-MPC 和 PPO 第 15 轮独立 RL 复验了含载荷、轮胎、执行器及外力变化的工况。查对应场景时应保留控制器版本、速度、参数变化和完成状态。[定版工况索引](../results/final_three_matrix_20261201/scenario_index.csv) · [跟踪与失败记录](../results/final_three_matrix_20261201/结果报告.md)

12 月 2 日的提前交接复验限定为空载、轮胎及转向参数匹配的高速双 Ω。车速波动由纵向外力引入。融合在转向响应失配下的证据另见当日首轮开发试验。[交接试验登记](../results/fusion_handoff_20261202/protocol.json) · [首轮融合结果](../results/fusion13_pilot_20261202/结果报告.md)
