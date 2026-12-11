# 收获机路径跟踪与在线共享控制

该项目比较少先验 MHE-MPC 与作业中在线学习的共享转向控制器。18 状态后轮转向收获机和 10 状态双履带收获机共用学习器与权限规则。每 0.2 秒，两支路各自产生候选命令，仲裁器合成后，把真正下发的命令同时写回两边。所有公开成绩来自闭环仿真。

## 控制效果

| 工况 | 动态权限 | 同场对照 |
|---|---|---|
| 轮式 G–J 连续双 Ω，8 趟 | 16/16 出口持续回带，长弧 RMS 55.10 cm | 固定 50% 同为 16/16，长弧 11.79 cm |
| 轮式复合大失配，6 趟 | 3/6 完程，1/10 出口回带 | 固定 50% 完程 6/6，回带 4/10 |
| 履带泥地、定位失锁与载荷阶跃，12 趟 | 12/12 完程，44/72 出口回带，全程 RMS 11.10 cm | 独立响应学习 38/72，全程 RMS 7.65 cm |

一个出口只有在完整掉头后 6 秒观察窗内进入 ±5 cm 且连续保持至少 1 秒直到窗末才算回带。未到达的出口计入分母。

[中文结果及验收报告](fresh_path_following/results/adaptive_shared_v1/结果报告.md) · [266 趟逐场成绩](fresh_path_following/results/adaptive_shared_v1/summary/cases.csv) · [902 个计划出口](fresh_path_following/results/adaptive_shared_v1/summary/turns.csv) · [项目状态](fresh_path_following/docs/CURRENT_STATUS.md)

![两次掉头的实际割台轨迹与带符号横偏](fresh_path_following/results/adaptive_shared_v1/summary/turns_xy_error.png)

## 从 MATLAB 复现

在 MATLAB 中进入 `fresh_path_following` 后运行下列函数。实验使用 MATLAB、Optimization Toolbox 和支持 C++17 的 MEX 编译器，在 macOS Apple Silicon 的 MATLAB R2026b 验证。Simulink 用于打开两套示例模型。画图与计分使用 Python 3.10 或更高版本及 NumPy、SciPy、Matplotlib。可用 `setenv('HARVEST_PYTHON','...')` 指向已安装这些库的解释器。

| 入口 | 输出 |
|---|---|
| [run_exp1_coldstart_safety](fresh_path_following/run_exp1_coldstart_safety.m) | 72 趟冷启动实测、横偏和权限曲线 |
| [run_exp2_wheeled_large_mismatch](fresh_path_following/run_exp2_wheeled_large_mismatch.m) | 56 趟匹配对照与 42 趟全载复合失配，逐趟及分段成绩 |
| [run_exp3_authority_ablation](fresh_path_following/run_exp3_authority_ablation.m) | 六种权限规则与 Fixed-MPC 的轨迹、带符号横偏、分权及价值曲线 |
| [run_exp4_dualtrack_generalization](fresh_path_following/run_exp4_dualtrack_generalization.m) | 96 趟履带时变载荷与阶跃工况、同状态加卸载对照 |

```matlab
cd fresh_path_following
setup_adaptive_shared
check_adaptive_shared
run_exp1_coldstart_safety
run_exp2_wheeled_large_mismatch
run_exp3_authority_ablation
run_exp4_dualtrack_generalization
```

E2、E3 复用同一组闭环仿真。四个入口均支持传入自选输出目录，默认写入 `results/adaptive_shared_v1`，只有已写完整结束记录的工况会跳过。每趟的 55 通道数据保存在 `runs/<实验>/<场景>/<种子>/<控制器>/trajectory.mat`。生成的数据保留在本地，公开索引列出正式记录的 SHA-256。耗时列也包含在原始文件内，在其他机器上复现时可按轨迹和命令进行数值对照。[记录索引](fresh_path_following/results/adaptive_shared_v1/evidence_index.csv)

全部仿真结束后，可在 `fresh_path_following` 目录运行以下命令生成总成绩和执行器审计。安装示例为 `python3 -m pip install numpy scipy 'matplotlib>=3.8'`。

```sh
python3 tests/adaptive_shared/summarize_shared.py results/adaptive_shared_v1 0
python3 tests/adaptive_shared/audit_shared.py results/adaptive_shared_v1
```

## 代码与归档

- [四个控制模块与 MEX 内核](fresh_path_following/src/+adaptive_shared) 实现滑窗 MHE、异策略辨识、12 步 TD 价值和三因子权限。
- [轮式物理核](fresh_path_following/src/+wheeled/wheel18.cpp)、[双履带物理核](fresh_path_following/src/+dualtrack/advance.cpp) 和 [Simulink 模型](fresh_path_following/models) 提供两套被控对象。
- [实验协议](fresh_path_following/tests/adaptive_shared/protocol.json) 固定路径、负载、采样、种子、初始条件及对照臂。
- [封存项目](legacy_archive/README.md) 包含原有试验入口、定版权重与结果，包括 PPO15、同策略微调、连续学习与双车共享价值研究。归档内原路径关系和文件内容完整保留。
- [文件清单](文件清单.csv) 列出当前公开文件的路径、字节数和 SHA-256。
- [MIT 许可证](LICENSE) 规定再分发条件。
