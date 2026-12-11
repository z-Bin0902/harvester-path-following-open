"""Write the authorized evidence report from completed, audited records."""
from pathlib import Path
import csv
import json
import sys
import time
import numpy as np

root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'tests/mhe_parameter_residual_ablation'))
from read_mat_v5 import loadmat
out=root/'results/mhe_arrival_relinearization_20261022'
base=root/'results/mhe_input_prior_repair_20261021'
old=root/'results/mhe_parameter_residual_ablation_20261022'

def tab(path):
    with path.open(newline='') as f:return list(csv.DictReader(f))

rows={(r['mode'],int(r['sequence'])):r for r in tab(out/'summary.csv')}
components={(r['mode'],int(r['sequence']),int(r['component'])):r for r in tab(out/'components.csv')}
oldrows={(r['mode'],int(r['sequence'])):r for r in tab(old/'authorized_completion/summary.csv')}
execution=json.loads((out/'execution_report.json').read_text())
audit=json.loads((out/'audit.json').read_text());assert audit['passed']
attribution=json.loads((out/'prior_change_attribution.json').read_text())
diagnostics=json.loads((out/'prior_diagnostics.json').read_text())
start=json.loads((out/'started.json').read_text())['start_unix']
drift=[];truth_feasible=True
for n in range(1,13):
    q=loadmat(out/f'synthetic_relinearized_{n:02d}.mat');s=q['s'];r=q['r'];cfg=s['cfg']
    Y=np.asarray(s['Y']);ref=np.asarray(s['referenceRho'])
    truth_feasible &= bool(np.all(Y>=np.asarray(cfg['stateLower'])-1e-12) and np.all(Y<=np.asarray(cfg['stateUpper'])+1e-12))
    truth_feasible &= bool(np.all(ref>=np.asarray(cfg['runtime']['parameterLower'])-1e-12) and np.all(ref<=np.asarray(cfg['runtime']['parameterUpper'])+1e-12))
    if n in (3,7,11):
        b=loadmat(base/f'synthetic_combined_{n:02d}.mat')['result']
        t=np.asarray(s['t']).reshape(-1);j10=int(np.flatnonzero(t>=10)[0]);mask=t>=15
        dr=ref[:,-1]-ref[:,j10]
        drift.append({'sequence':n,'speed_mps':float(np.asarray(s['speed']).item()),
            'baseline_final_parameter_error':(b['rho'][:,-1]-ref[:,-1]).tolist(),
            'candidate_final_parameter_error':(r['rho'][:,-1]-ref[:,-1]).tolist(),
            'candidate_last5s_signed_parameter_error_mean':np.mean(r['rho'][:,mask]-ref[:,mask],axis=1).tolist(),
            'baseline_last10s_parameter_increment_fraction':((b['rho'][:,-1]-b['rho'][:,j10])/dr).tolist(),
            'candidate_last10s_parameter_increment_fraction':((r['rho'][:,-1]-r['rho'][:,j10])/dr).tolist(),
            'interpretation':'Bias and lag are confounded; increment response is reported, not an identified time delay.'})
assert truth_feasible
finished=time.time();assert finished-start<3600
assessment={'execution_passed':True,'preflight_passed':True,'audit_passed':True,'performance_passed':False,
    'candidate':'Relinearized leaving-transition arrival prior, all original weights retained',
    'constant_cases_passed':execution['constant_pass_count'],'constant_cases_required':3,
    'individual_parameter_tests_passed':sum(int(rows['relinearized',n]['parameters_passed']) for n in (1,5,9)),
    'individual_parameter_tests_required':12,'complete_sequences':12,'optimization_calls':1200,
    'optimization_limit':1200,'execution_seconds':execution['elapsed_seconds'],
    'numerical_preflight_fit_and_analysis_seconds':finished-start,'numerical_window_limit_seconds':3600,
    'numerical_work_closed_unix':finished,'truth_candidates_within_original_bounds':truth_feasible,
    'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0,'production_changed':False,
    'conclusion_allowed':False,'default_promoted':False,'stop_gate_applied':True,
    'startup_failure_preserved':True,'explicit_startup_recovery_approved':True,'automatic_retry':False}
(out/'assessment.json').write_text(json.dumps(assessment,ensure_ascii=False,indent=2)+'\n')
(out/'drift_response_diagnostics.json').write_text(json.dumps(drift,ensure_ascii=False,indent=2)+'\n')
(out/'numerical_work_closed.json').write_text(json.dumps({'start_unix':start,'closed_unix':finished,'elapsed_seconds':finished-start,'calls':1200,'additional_numerical_work_authorized':False},indent=2)+'\n')

lines=['# 到达先验重新线性化：单候选离线验证报告','',
'所属“MHE 自适应控制系统／核心系统补齐”，兼顾“正式实验、结果审计与论文”。用户批准单候选、1200次MHE优化、60分钟，并在快照属性复制失败后明确批准原预算内恢复。', '',
'**验收结论：实现核验、执行与独立审计通过；参数恢复性能未通过。三个速度恒参激励条件通过0/3，逐参数通过1/12。单独重新线性化不能解决当前问题，已执行停止门，生产默认不切换。**','',
'## 实际范围和预算','',
'唯一候选保持测量/过程权重、初始联合先验、参数盒约束、均值投影、2秒窗口、种子与求解器，只在移窗时用上一拍可用解的最旧区间重新线性化动力学，并保留完整仿射修正。只吸收离窗观测，不直接回灌整个重叠窗口的后验。此为局部高斯近似，不是精确非线性边缘后验，也不是新的稳定性证明。','',
f'完成十二段已有20秒辨识数据，每段100次，共1200/1200次优化；无重复数值运行。数值预检和拟合完成用时{execution["elapsed_seconds"]:.2f}秒，连同保存数组的独立复核和归因分析为{(finished-start)/60:.2f}分钟，未超过60分钟。新增车辆轨迹、训练和Critic更新均为0。十二段数据是三速度×恒参/缓变×非零输入/零输入，不是十二条全路径跟踪试验。','',
'首次准备阶段因shutil.copy2复制macOS文件属性失败而停止，当时MATLAB未启动、优化0次、数值时钟未开始。原失败、进度快照与用户恢复授权保留；恢复仅改为复制文件内容并核验哈希。恢复后无异常重试，不重置已开始的数值窗口。生产src、默认配置、MPC、Actor/Critic、融合、论文及旧证据保持。','',
'## 三速度恒参激励结果','',
'下表参数误差为末五秒26点、四参数综合RMSE，以名义增益幅值的百分比表达；逐参数均须≤2%，综合均值不替代门限。预测为原评价时刻的一秒无过程残差条件预测，按四个观测通道的原尺度归一化，不是米或车辆跟踪RMSE。条件预测使用随后记录的输入，不能称为在线自主预测。','',
'| 速度 m/s | 基准参数RMSE % | 候选参数RMSE % | 基准预测误差 | 候选预测误差 | 候选相对基准预测变化 | 通过参数数 | 工况验收 |',
'|---|---:|---:|---:|---:|---:|---:|---|']
for n in (1,5,9):
    b=rows['baseline',n];r=rows['relinearized',n];change=(float(r['mhe_prediction_rmse'])/float(b['mhe_prediction_rmse'])-1)*100
    lines.append(f'| {r["speed_mps"]} | {100*float(b["rho_rmse"]):.4f} | {100*float(r["rho_rmse"]):.4f} | {float(b["mhe_prediction_rmse"]):.8g} | {float(r["mhe_prediction_rmse"]):.8g} | {change:+.4f}% | {r["parameters_passed"]}/4 | 未通过 |')
lines+=['','三条候选条件预测仍优于名义参数；阻止验收的是逐参数误差。该结果不证明复杂车辆原先高速预测问题已解决。','',
'| 速度 m/s | 前轮横向增益误差 % | 后轮横向增益误差 % | 前轮横摆增益误差 % | 后轮横摆增益误差 % |',
'|---|---:|---:|---:|---:|']
for n in (1,5,9):
    v=[100*float(components['relinearized',n,k]['rho_rmse']) for k in range(1,5)]
    lines.append('| '+rows['relinearized',n]['speed_mps']+' | '+' | '.join(f'{x:.4f}' for x in v)+' |')
lines+=['','四参数对应Cf/m、Cr/m、lf·Cf/Iz、lr·Cr/Iz的归一化偏移；不是分别识别质量、惯量和轮胎刚度。低/中速四项都未过线，高速仅后轮横摆增益通过。','',
'## 十二段完整对照','',
'| 速度 m/s | 参数变化 | 输入 | 基准参数RMSE % | 候选参数RMSE % | 基准预测误差 | 候选预测误差 | 判定 |',
'|---|---|---|---:|---:|---:|---:|---|']
for n in range(1,13):
    b=rows['baseline',n];r=rows['relinearized',n];d=bool(int(r['drifting']));u=bool(int(r['nonzero_input']))
    verdict='恒参门未通过' if u and not d else ('不计恒参门；报告偏置/变化跟随' if u else '保持初值；无参数收敛证据')
    lines.append(f'| {r["speed_mps"]} | {"缓变" if d else "恒参"} | {"非零" if u else "零"} | {100*float(b["rho_rmse"]):.4f} | {100*float(r["rho_rmse"]):.4f} | {float(b["mhe_prediction_rmse"]):.8g} | {float(r["mhe_prediction_rmse"]):.8g} | {verdict} |')
lines+=['','六条零输入序列的参数保持初值，预测误差为零；这是没有数据支持时没有凭空辨识，不能记为参数恢复通过。缓变数据每个窗口仍拟合一个常参数，参数偏置和滞后不可由这些结果唯一分离。以下列出候选末端有符号偏差及10–20秒估计增量/真值增量，表征变化跟随；比例不是时间延迟，也不是收敛率。完整基准对照见drift_response_diagnostics.json。','',
'| 速度 m/s | 候选末端四参数误差 | 候选10–20秒变化跟随比例 |',
'|---|---|---|']
for d in drift:
    lines.append('| '+str(d['speed_mps'])+' | '+', '.join(f'{x:+.5f}' for x in d['candidate_final_parameter_error'])+' | '+', '.join(f'{x:.3f}' for x in d['candidate_last10s_parameter_increment_fraction'])+' |')
lines+=['','## 与上一轮消融证据的关系','',
'下表全部使用已有保存结果，旧组没有重新优化。参数指标仍为综合归一化RMSE（%）。','',
'| 设置 | 0.8 m/s | 1.25 m/s | 2.0 m/s | 严格工况通过数 |',
'|---|---:|---:|---:|---:|']
for mode,name in [('baseline','联合修复基准'),('no_process','仅固定过程残差'),('no_parameter_prior','仅取消参数先验'),('neither','同时取消两项'),('relinearized','本次重新线性化')]:
    selected=[rows[mode,n] if mode in ('baseline','relinearized') else oldrows[mode,n] for n in (1,5,9)]
    lines.append('| '+name+' | '+' | '.join(f'{100*float(x["rho_rmse"]):.4f}' for x in selected)+' | '+str(sum(int(x['constant_gate_pass']) for x in selected))+'/3 |')
lines+=['','删除参数先验显著改善仍是有效的归因证据；本轮否定的是“仅改变这一处线性化位置就足够”的候选，不是否定全部先验修复方向。也不能把删除先验的诊断结果直接部署为车辆算法。','',
'## 为什么本候选没有解决问题','',
'先验并非永远固定在名义值，也没有证据表明此处协方差已全部异常塌缩。它从历史观测递推更新，但参数模型仍假设恒定，保留原始先验惩罚和原观测/过程尺度。新的线性化点改变了局部传播，并未移除这些取舍。','',
'| 速度 m/s | 历史参数先验均值相对基准变化RMSE | 协方差相对变化平均值 | 真值方案平均总成本 | 保存解平均总成本 | 成本比 | 真值到达成本中参数条件项占比 |',
'|---|---:|---:|---:|---:|---:|---:|']
for d in attribution['cases']:
    if d['sequence'] in (1,5,9):
        lines.append(f'| {d["speed_mps"]} | {d["prior_rho_change_rmse_last5s"]:.8g} | {100*d["prior_covariance_relative_frobenius_change_mean_last5s"]:.4f}% | {d["truth_total_cost_mean_last5s"]:.8g} | {d["actual_total_cost_mean_last5s"]:.8g} | {d["truth_to_actual_mean_cost_ratio"]:.2f} | {100*d["truth_parameter_fraction_of_arrival_mean_cost"]:.2f}% |')
lines+=['','在三条恒参序列末五秒全部78个窗口中，“真实状态+真实参数+零过程残差”均在原边界内，并精确重现观测，测量项成本为0。但其总成本仍高于保存解。联合高斯先验分解为状态边缘项与给定状态的参数条件项后，98.55%–99.64%的真值到达成本来自后者。分解数值误差≤2.23e-16。','',
'因此，当前目标允许以很小的观测偏差换取更小的参数历史惩罚。重新线性化只让先验均值与协方差略变，未改变这种目标取舍。这个可行候选成本比较证明精确真值方案不是当前目标偏好的方案，不等于已求得全局最优，也不证明每一种固定真值参数但调整初态/过程项的方案都更差。','',
'低速候选的四个参数条件标准差中位数约0.349–0.400，仍接近初始0.4；不能将失效简单归结为先验“方差缩得过小”。局部观测信息、允许的过程补偿与历史惩罚的相对强度才需要进一步分离。上一轮去参数先验有效、只去过程项改善有限，本轮78窗成本对照与之相符。','',
'有限窗口的灵敏度受速度影响，但不存在本轮已证明的“全局不可辨识”结论。所有1200次保存解均有限可行、正退出，末五秒失败无法归为本轮求解器触及迭代上限。参数恢复失败与条件预测优于名义可同时发生，二者必须分开验收。','',
'## 核验与保护','',
'旧先验、末窗状态/成本、基准预测复现误差均0；候选退回原线性化点的均值/协方差误差均0；独立仿射二次型消元成本相对误差6.44e-16。移窗前十次估计与基准逐点相同。1080次移窗均使用上一拍对齐解，观测吸收计数一致。','',
f'保存数组独立复核24行汇总、96行分项及1200个独立调用记录通过；指标最大绝对差{audit["maximum_metric_error"]:.3g}，仿射均值/协方差复算最大差分别{audit["maximum_affine_mean_error"]:.3g}/{audit["maximum_affine_covariance_error"]:.3g}。最大约束违反0，非正退出0，最大单次优化{max(float(rows["relinearized",n]["max_solve_ms"]) for n in range(1,13)):.3f}毫秒；不据此宣称整套闭环部署实时性。','',
'535项生产/检查点/契约等保护对象、3548项旧封存证据及5项冻结执行源码保持。正式结果资格conclusion_allowed=false。原启动失败记录、用户恢复授权、源代码快照和所有调用保存并封存。','',
'## 最小下一建议（未执行）','',
'先用同一批既有数据、同一初始先验和噪声权重，对照完整历史目标与压缩到达目标，判断原目标本身的有限数据正则偏差与历史压缩误差各占何种作用。这一步需要另列有界预算批准，不自动运行。','',
'若完整历史目标同样偏离真值，应依据测量/过程噪声及可用辨识信息重新审查目标的统计设定，再设计有依据的信息更新或冻结规则；若完整历史明显更好，则针对离窗消元和历史信息近似做最小修复。现有证据不足以直接指定一个新的遗忘率、膨胀倍数或噪声权重，也不支持扩大轮胎模型或改动RL来掩盖这项问题。','',
'## 证据入口','',
'- [执行与预算](assessment.json)、[数值窗口关闭](numerical_work_closed.json)、[原协议](../../docs/MHE_ARRIVAL_RELINEARIZATION_PROTOCOL.md)。',
'- [十二段汇总](summary.csv)、[逐参数及预测通道](components.csv)、[独立审计](audit.json)。',
'- [先验变化与成本分解](prior_change_attribution.json)、[先验及信息诊断](prior_diagnostics.json)、[缓变响应](drift_response_diagnostics.json)。',
'- [首次准备失败](launch_failure.json)、[恢复授权](startup_recovery_authorization.json)、[运行前核验](preflight.json)。','',
'## 总结','',
'已完成唯一候选与十二段对照，严格性能门0/3，修复无实质收益。参数历史惩罚与有限数据拟合之间的取舍仍在；仅重新线性化不足。已停止，不推广生产、不追加试验或调参，Critic保持。','']
(out/'REPORT.md').write_text('\n'.join(lines))
print(json.dumps(assessment,ensure_ascii=False,indent=2))
