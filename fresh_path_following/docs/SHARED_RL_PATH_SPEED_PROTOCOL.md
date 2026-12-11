# 冻结修复后 Actor 的全路径三速度对照

所属“MHE 自适应控制系统／核心系统补齐”。用户批准先声明方案后直接测试；本包为探索性诊断回归，conclusion_allowed=false，不推进正式 Gate。

对象为首三拍教师修复主组 FIRST_THREE 的 first_three_state.mat（2300步BC，check_20261018_225105_985）。冻结全部权重、归一化、观测、命令映射与配置；真实训练、TD Actor、Critic及仲裁更新均0，默认控制器不替换。

新增独立入口 run_shared_rl_path_speed_comparison.m、src/shared_rl_path_speed_protocol.m、src/shared_rl_path_speed_runner.m、tests/shared_rl_redesign/sharedRlPathSpeedTest.m。本协议及CURRENT_STATUS维护，新证据仅写 results/shared_rl_path_speed_comparison。读取当前共享策略/控制器、Plant/Sensor/Reference/Analysis、独立两套MPC和指定封存来源；原控制器与学习器、物理模型、旧结果及历史归档不改。

矩阵为直线60m、左弯、右弯、双Ω，分别0.8、1.25、2.0m/s，逐场运行Fixed-MPC、MHE-MPC（M4、JOINT_PAPER）及修复Actor，共36次新轨迹。路径及仿真时长采用封存tracking_matrix_20260912_183857_680的12项声明。空载、无外扰、理想同步传感、侧偏刚度倍率1.1、初始s=2m、横向0.4m、航向0、种子2026082501、5Hz、ode15s、最大步长0.01s、相对/绝对误差1e-6/1e-8。完整18维初态、首帧Truth/Sensor逐场核对；Truth仅用于Analysis。MPC权重沿用封存值。

预算从首次MATLAB启动起90分钟，绝对截止写在execution_window.json，不重新计时；36次轨迹尝试，不重试或追加。单条仿真≤600秒、墙钟≤900秒，累计仿真≤9000秒，实际按每条封存时长。保留失败结果；策略性能失败继续其余预声明工况，环境/来源/一致性错误停止。最小验证集为12项离线预检、逐场配置与初态核对、共享Actor逐拍推理重放、前后来源哈希及封存核验。

流程验收要求36份记录齐全、来源保持、配对条件一致、推理复算一致、更新0。运行验收要求Actor 12/12到达PATH_END，无故障、回退或命令/实际执行器边界违规。

新声明诊断性能线逐工况判断：全程及参考进度s≥15m段横向RMSE分别≤两套MPC同项较优值×1.25+0.01m；全程横向绝对峰值≤两套MPC较优值×1.25+0.05m。全部三项通过才算该工况性能通过；必须三控制器均完成全路径才可比较。另报告航向误差、命令/实际角及速率、总变差、饱和计数。失败前缀不与全路径排名，不删峰或延长/填补轨迹。各路径输出三速度六项响应图。

本验收不替代此前教师动作拟合剩余未达标项，不证明未知载荷、噪声、扰动、随机种子泛化或TD3稳定性。测试后只报告结果、限制和下一建议，不自动优化或训练，Critic继续不动。

执行前来源核验记录：9月封存的28份非测试源码中，26份与当前一致；Fixed/MHE场景运行器两处为后来已有的可选失配Plant装配扩展，当前SHA分别b39692a019bb1273d1db5c86489a392edd234610844d10e86de5400fa314e447、05114b8fb1618d72668a4534462e2b51098c2d82a50fab75abff4dad898ecc80。此次使用原空载默认分支、不传Plant变体，冻结这两份当前源码，重跑全部MPC，不声称装配源码与9月逐字相同。首次来源检查退出发生在任何轨迹之前。

预检12/12通过。第一条Fixed-MPC新轨迹已完成并保存后，报告层调用range()因本机缺少对应工具箱退出；仅将该统计量改为等价max-min，不改控制、指标定义或阈值。原结果check_20261018_234926_837封存保留，后续从其raw_01_1.mat只读恢复，第一条不重跑；绝对截止时间保持。

随后MHE-MPC首条也完成。首个Actor在保存模型后、sim调用的模型解析阶段因名称被save_system改变而退出，尚无Actor Plant时序；仅使新评估模型的内部名与保存文件名一致。两条MPC结果封存于check_20261018_235051_799并继续只读恢复，不重跑；无Actor性能失败重试，不重置时间。

最终执行与验收：36条实际新轨迹、3762.654323秒Plant，单条最长墙钟229.214067秒；12项预检通过、64项受保护来源保持、12组初态/推理复算误差0、36条指标/下发命令独立复算误差0。两套MPC各12/12完成，Actor7/12完成、1/12性能通过，passed=true、accepted=false。5条Actor失败均参考无效；1个命令速率数值超限计数保留，不放宽阈值。当前进度表及封存报告包含详细数字与启动恢复过程。

最终四张三速度六项响应PNG及PDF已导出并目视检查：[直线](../results/shared_rl_path_speed_comparison/check_20261019_003224_391/tracking_1.png)、[左弯](../results/shared_rl_path_speed_comparison/check_20261019_003224_391/tracking_2.png)、[右弯](../results/shared_rl_path_speed_comparison/check_20261019_003224_391/tracking_3.png)、[双Ω](../results/shared_rl_path_speed_comparison/check_20261019_003224_391/tracking_4.png)。白底黑字版本另行SEALED/MATCH封存，原图和原数据保留；PDF使用栅格内容，原矢量版本保留于首次白底导出目录。主程序与独立审计、图表进程退出均0。收尾时自原首次启动4597.267秒（76.62分钟），仍在90分钟窗口内；无新增仿真或训练。
