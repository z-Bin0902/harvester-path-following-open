"""Summarize already completed comparisons; never runs a solver or vehicle."""
from pathlib import Path
import csv,json,math,statistics,hashlib,datetime
root=Path(__file__).resolve().parents[2];out=root/'results/mhe_input_prior_repair_20261021'
def read(name):return list(csv.DictReader((out/name).open()))
def num(r,k):return float(r[k])
rows=read('comparison_summary.csv');components=read('component_errors.csv');replay=read('replay_48_summary.csv');physical=read('physical_reference_comparison.csv')
execution=json.loads((out/'execution_report.json').read_text());integrity=json.loads((out/'integrity_report.json').read_text())
assert len(rows)==60 and len(components)==240 and len(replay)==192
assert sum(int(r['optimization_calls']) for r in rows)==5520
calls=list(csv.reader((out/'calls.csv').open()));assert [int(r[0]) for r in calls]==list(range(1,5521))
assert all(num(r,'usable_fraction')==1 for r in rows)
variants=['original','input_only','prior_only','combined'];names={'original':'原版','input_only':'仅修输入','prior_only':'仅修先验','combined':'联合修复'}
vehicle={(r['variant'],float(r['speed_mps'])):r for r in rows if r['kind']=='vehicle'}
param={(r['variant'],float(r['speed_mps']),int(r['component'])):r for r in components if r['kind']=='vehicle'}
changes=[];degradations=[]
for speed in [.8,1.25,2.]:
 a=vehicle['original',speed];b=vehicle['combined',speed]
 changes.append({'speed_mps':speed,'prediction_change_vs_original_percent':100*(num(b,'common_mhe_scaled_rmse')/num(a,'common_mhe_scaled_rmse')-1),'prediction_change_vs_nominal_percent':100*(num(b,'common_mhe_scaled_rmse')/num(b,'common_nominal_scaled_rmse')-1),'rho_reference_rmse_change_percent':100*(num(b,'rho_reference_rmse')/num(a,'rho_reference_rmse')-1)})
 for i in range(1,5):
  a=param['original',speed,i];b=param['combined',speed,i]
  for metric in ['rho_reference_rmse','prediction_mhe_rmse']:
   if num(b,metric)>num(a,metric):
    degradations.append({'speed_mps':speed,'component':i,'metric':metric,'original':num(a,metric),'combined':num(b,metric),'change_percent':100*(num(b,metric)/num(a,metric)-1)})
counts=[]
for v in range(1,5):
 rr=[r for r in replay if int(r['variant'])==v]
 counts.append({'variant':variants[v-1],'records_with_prior_outside':sum(int(r['prior_outside_count'])>0 for r in rr),'samples_outside':sum(int(r['prior_outside_count']) for r in rr),'valid_samples':sum(int(r['valid_samples']) for r in rr),'prior_max':max(num(r,'prior_rho_max') for r in rr)})
orig={int(r['sequence']):r for r in rows if r['kind']=='synthetic' and r['variant']=='original'}
non_time=['rho_reference_rmse','rho_reference_max','state_rmse','common_nominal_scaled_rmse','common_mhe_scaled_rmse','parameter_boundary_fraction','prior_outside_fraction']
synthetic_delta=max(abs(num(r,k)-num(orig[int(r['sequence'])],k)) for r in rows if r['kind']=='synthetic' for k in non_time)
assessment={'implementation_consistency_passed':True,'aggregate_original_regression_passed':True,'synthetic_summary_max_difference':synthetic_delta,'all_parameter_components_non_degrading':False,'identification_problem_resolved':False,'closed_loop_ready':False,'default_promoted':False,'conclusion_allowed':False,'execution':execution,'vehicle_changes':changes,'component_degradations':degradations,'prior_replay':counts,'maximum_observed_solve_ms':max(num(r,'solve_ms_max') for r in rows),'nonpositive_exits':sum(int(r['nonpositive_exit_count']) for r in rows),'source_integrity_passed':True,'acceptance_interpretation':'The declared implementation and aggregate regression checks passed. Remaining channel and parameter degradations are disclosed and not uniquely attributed; no automatic closed-loop advancement. High-speed superiority to nominal remains an unmet research objective, not a newly imposed 10% gate.'}
(out/'assessment.json').write_text(json.dumps(assessment,ensure_ascii=False,indent=2)+'\n')
lines=['# MHE输入与先验一致性修复：四组离线对照报告','',
'2026-10-22完成。所属“MHE 自适应控制系统／核心系统补齐”；结果审计属于“正式实验、结果审计与论文”。', '',
'**结论：实现一致性、约束及原结果回归检查通过；高速预测明显改善，但辨识问题尚未解决，暂不推进新的闭环融合测试。** 当前默认配置未切换，`conclusion_allowed=false`。没有恢复或另设固定10%收益门槛。', '',
'## 执行边界与过程', '',
f'完成四版本×（十二段合成序列＋三段既有车辆日志）共60个估计案例，实际{execution["optimization_calls"]}次MHE优化，低于6000次上限。从第二窗口开始至数值对照完成{execution["wall_seconds"]/60:.2f}分钟，低于180分钟。48条已有日志只进行输入/先验回放；新车辆轨迹、训练和Critic更新均为0。5520个解全部可用，非正退出码0，最大单次求解{assessment["maximum_observed_solve_ms"]:.2f}毫秒；这不是部署实时性证明。', '',
'第一窗口的11项旧检查通过后，新增积分检查失败，未进入优化，随后会话中断并超时。用户于10月22日明确批准新180分钟窗口。首个窗口记录保留。重启清除了临时Java运行时；恢复了原官方固定版本并校验同一SHA-256，未安装系统默认Java，第二窗口未再重置。', '',
'## 修改与可复现性', '',
'- 已知过去区间内，实际转角/速度按两个已到达测量端点重建；曲率仍左端保持，不读取当前时刻之后的测量。',
'- 新连续输入分支使用20子步RK4，原常值输入分支保持10子步。原压力算例保留：10子步对高精度ODE误差2.4634e-6，同子步独立实现差6.94e-18；20子步误差1.2900e-7，满足未放宽的2e-7门槛。该压力算例的输入变化快于车辆转向速率限值，不冒充实际工况。',
'- 先验测量更新后、动力学传播前，按原协方差的马氏距离将参数均值投影回[-1,0.8]，同时修正耦合状态；保留原测量更新协方差再传播。该方法不是精确截断后验，也不证明参数收敛。',
'- 未改MHE权重、过程残差正则与幅值、MPC、Actor/Critic、融合或正式契约。默认仍用原配置，修复由显式选项启用。',
'- 11项旧非优化检查及新增积分、导数、投影、缺端点拒绝检查通过。原版十二段合成及三段车辆重估满足预定复现容差。车辆最大参数重估差8.48e-7、状态差4.94e-8；48条原版窗口和条件预测重建误差均为0。',
'- 48条原始车辆文件哈希与封存来源一致；531项受保护对象中，仅4个获批MHE源文件改变，其余527项保持。测试期间冻结代码未变化。', '',
'## 三速度车辆片段：统一输入的一秒条件预测', '',
'三段均为旧基准双Ω记录的[30,42)秒，每段60次连续重估。后续实测输入仅在Analysis中用于条件预测评价；各组从相同测量状态出发，以统一的连续输入重建比较名义/估计参数，不使用过程残差。数值按原四个传感量尺度归一化，越小越好。**名义参数是控制器预设参数，不是仿真车辆真值。**', '',
'| 配置 | 0.8 m/s | 1.25 m/s | 2.0 m/s |','|---|---:|---:|---:|']
lines.append('| 名义参数 | '+' | '.join(f'{num(vehicle["original",sp],"common_nominal_scaled_rmse"):.8g}' for sp in [.8,1.25,2.])+' |')
for v in variants:lines.append('| '+names[v]+' | '+' | '.join(f'{num(vehicle[v,sp],"common_mhe_scaled_rmse"):.8g}' for sp in [.8,1.25,2.])+' |')
lines+=['',f'联合修复相对原版分别改善{-changes[0]["prediction_change_vs_original_percent"]:.2f}%、{-changes[1]["prediction_change_vs_original_percent"]:.2f}%、{-changes[2]["prediction_change_vs_original_percent"]:.2f}%；相对名义参数，前两段仅改善{-changes[0]["prediction_change_vs_nominal_percent"]:.2f}%、{-changes[1]["prediction_change_vs_nominal_percent"]:.2f}%，高速仍差{changes[2]["prediction_change_vs_nominal_percent"]:.2f}%。', '',
'联合修复与仅输入修复在三个片段的性能指标相同，因此本轮没有证明先验约束在输入修复之后还有额外性能收益。原高速片段参数贴边比例93.33%，仅先验修复后仍为93.33%；输入/联合修复后为0。', '',
'**片段限制：0.8与1.25 m/s在这段时间的参考曲率均为0；2.0 m/s才经过正负弯道。** 低、中速微小改善不能写成低速弯道改善，也不能由三段日志推导十二工况的全路径闭环收益。该诊断集针对已知问题预选，尚非独立留出验证。', '',
'## 参数与预测分量的剩余退化', '',
'车辆参数比较使用静态载荷物理参考，并按控制器名义参数幅值归一化；它不是实际复杂Plant的唯一等效真值。总体参数参考RMSE如下：', '',
'| 配置 | 0.8 m/s | 1.25 m/s | 2.0 m/s |','|---|---:|---:|---:|']
for v in variants:lines.append('| '+names[v]+' | '+' | '.join(f'{num(vehicle[v,sp],"rho_reference_rmse"):.7g}' for sp in [.8,1.25,2.])+' |')
lines+=['','总体改善不能掩盖以下分量退化。预测通道顺序为横向误差、航向误差、横向速度、横摆角速度；参数按ρ1至ρ4排列。','','| 速度 | 指标 | 原版 | 联合修复 | 相对变化 |','|---|---|---:|---:|---:|']
for d in degradations:
 label=f'参数ρ{d["component"]}参考RMSE' if d['metric']=='rho_reference_rmse' else ['横向误差预测RMSE','航向误差预测RMSE','横向速度预测RMSE','横摆角速度预测RMSE'][d['component']-1]
 lines.append(f'| {d["speed_mps"]:g} | {label} | {d["original"]:.8g} | {d["combined"]:.8g} | +{d["change_percent"]:.3f}% |')
lines+=['','高速联合修复相对原版四个预测通道均改善；但与名义参数比，横向速度和横摆角速度预测仍分别差148.02%和54.22%，横向/航向误差预测则分别改善25.95%和3.77%。这是通道间的取舍，不能仅凭总误差下降声称模型全面改善。', '',
'## 48条记录的输入与先验回放', '',
'| 配置 | 有先验越界的记录 | 越界时刻/有效时刻 | 最大先验ρ |','|---|---:|---:|---:|']
for r in counts:lines.append(f'| {names[r["variant"]]} | {r["records_with_prior_outside"]}/48 | {r["samples_outside"]}/{r["valid_samples"]} | {r["prior_max"]:.6g} |')
lines+=['','仅输入修复降低越界但不能保证约束；两个含先验投影的版本均无越界。此处是离窗历史先验的重放，不是48条车辆重新闭环运行或重新优化。', '',
'固定旧参数、仅修正输入重建时，旧MHE参数在44/48条总体预测与45/48条车身动态预测中仍差于名义参数。名义参数的车身动态预测在48/48条改善；总体四状态预测47/48条改善，2.0 m/s缓变载荷左弯恶化0.495%。全部结果保留，不能只报道改善记录。', '',
'## 合成辨识与弱信息', '',
f'十二段20秒合成序列使用原来的区间常值输入；四组关键非耗时汇总指标最大差为{synthetic_delta:g}。输入修复按数据语义保留ZOH，先验未触发投影，所以这里只证明原结果未退化，不能证明辨识能力增强。恒参激励序列的参数归一化RMSE仍为0.08711、0.07920、0.05181；零输入即使预测误差为0，也不能证明参数已收敛。', '',
'联合修复车辆窗口中，消除初始状态和过程残差影响后的局部信息保留比例中位数分别为0.000354%、0.00972%、0.00477%。这是局部灵敏度诊断，不是全局可辨识性定理；不能直接把比例降低解释成修复使真实辨识能力变差。全部5520个窗口的最弱方向、原始/消除干扰项后的最小奇异值及加入过程正则后的奇异值已导出。零输入时整个参数方向都缺信息，单个数值零空间方向不具有唯一物理意义。', '',
'## 根因与验收结论', '',
'- 输入在采样区间内的时间处理确实是高速异常的重要来源：重新估计后，高速预测误差由12.98降至3.24，而只约束先验为9.22。该比较同时包含达到既定精度所需的新分支积分细化，不将75%改善全部归因于插值本身。',
'- 原到达先验可能落在估计器不允许的参数区域，是已证实的一致性问题；投影消除了该问题，但边界一致性不等于参数物理正确。',
'- 参数、初始状态和过程残差仍可互相补偿；模型与复杂车辆的结构差异也仍存在。总体拟合改善而单参数/动态预测通道变差，与这些机制相容；本轮不能唯一归因每个退化分量，不能直接删去过程残差或自动调权。',
'- 工程核验、原结果复现和合成回归通过，完整比较已交付。由于高速相对名义仍有预测缺口，且逐参数/通道退化尚未充分归因，完整研究目标未通过，本包不自动进入闭环或提升正式结论资格。高速优于名义是未解决目标，非事后新增百分比门槛。', '',
'下一项建议仅为：依据现有结果明确哪些参数组合可辨识、哪些结构误差需要由过程项描述，并针对高速横向速度/横摆角速度预测提出单独最小工作包。当前没有追加测试、调参、训练或闭环授权；不转入Critic。', '',
'## 证据导航', '',
'- [预算与完整执行](execution_report.json)、[预检](preflight.json)、[数值失败原因](input_diagnostic.json)、[来源与代码保护](integrity_report.json)、[结构化判定](assessment.json)。',
'- [60组汇总](comparison_summary.csv)、[240行参数/预测分量](component_errors.csv)、[48条回放](replay_48_summary.csv)、[物理参考对照](physical_reference_comparison.csv)。',
'- [5520个弱方向](weak_directions.csv)、[过程残差与正则信息](process_information_summary.csv)、[片段曲率与转角](selected_segment_geometry.csv)、[逐次调用账本](calls.csv)。',
'- `source_before/`保留原四函数，`source_tested/`保留实际测试源码；各合成/车辆MAT保留全部估计量、原始配置、预测误差及先验。`partial_*.mat`保存每段最后可用诊断现场。', '',
'## 总结', '',
'最小修复显著降低了已知高速片段的预测异常，并消除了先验参数越界；它尚未解决高速动态预测和物理参数解释问题。默认控制配置、Actor和Critic保持冻结，不追加实验。','']
(out/'REPORT.md').write_text('\n'.join(lines))
print(json.dumps({'cases':len(rows),'calls':len(calls),'component_degradations':len(degradations),'report':str(out/'REPORT.md')},ensure_ascii=False))
