"""Document and seal the completed bounded run; saved arrays only."""
from pathlib import Path
import csv
import hashlib
import json
import sys
from datetime import datetime, timezone
import numpy as np

root=Path(__file__).resolve().parents[2]
test=Path(__file__).resolve().parent
out=root/'results/mhe_full_history_diagnosis_20261022'
sys.path.insert(0,str(root/'tests/mhe_parameter_residual_ablation'))
from read_mat_v5 import loadmat

assert not (out/'seal_manifest.json').exists(), 'Do not change a sealed result.'
audit=json.loads((out/'audit.json').read_text())
assert audit['passed']
execution=json.loads((out/'execution_report.json').read_text())
closed=json.loads((out/'numerical_work_closed.json').read_text())
rows=json.loads((out/'summary.json').read_text())
assert execution['optimization_calls']==434 and execution['prediction_calls']==90
assert closed['elapsed_seconds']<7200
lookup={(r['mode'],r['sequence']):r for r in rows}

def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda:f.read(1024*1024),b''):h.update(data)
    return h.hexdigest()
def write(name,value):
    (out/name).write_text(json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def val(x):return float(np.asarray(x).reshape(-1)[0])
def fmt(x):return '—' if x is None else f'{x:.8g}'

checks={}
for name in ('protected_before.json','old_evidence_before.json','frozen_source.json'):
    entries=json.loads((out/name).read_text())
    changed=[x['path'] for x in entries if digest(root.parent/x['path'])!=x['sha256']]
    assert not changed,(name,changed)
    checks[name]={'files':len(entries),'changed':changed}

prior_attribution=[]
for n in (5,9):
    q=loadmat(out/f'group_prior_only_{n:02d}.mat');s=q['s'];r=q['r']
    selected=np.asarray(r['selected'],dtype=object).reshape(-1)
    std=np.asarray(s['cfg']['initialStd']).reshape(-1)
    parts=np.array([[np.sum((a['z'].reshape(-1)[:4]/std[:4])**2),
                     np.sum((a['z'].reshape(-1)[4:8]/std[4:])**2)] for a in selected[75:]])
    costs=np.sum(r['cost_parts'][:,75:],axis=0)
    truth=np.sum(r['truth_cost_parts'][:,75:],axis=0)
    assert np.max(np.abs(np.sum(parts,axis=1)-r['cost_parts'][0,75:]))<1e-12
    assert np.all(truth>costs) and np.all(s['Y'][:,0]==0)
    prior_attribution.append({'sequence':n,'speed_mps':val(s['speed']),
        'mean_initial_state_prior_cost':float(parts[:,0].mean()),
        'mean_parameter_prior_cost':float(parts[:,1].mean()),
        'mean_measurement_cost':float(r['cost_parts'][1,75:].mean()),
        'mean_total_cost':float(costs.mean()),'mean_truth_cost':float(truth.mean()),
        'truth_more_expensive_windows_last5s':int(np.sum(truth>costs)),
        'interpretation':'The initial parameter penalty makes the feasible truth more expensive than a biased fitted solution, without any history compression.'})

low=[]
for cid in (65,66):
    c=loadmat(out/'calls'/f'call_{cid:04d}.mat');sol=c['sol']
    low.append({'call':cid,'time_s':.2*(val(c['j'])-1),'start':int(val(c['k'])),
        'rho':sol['rho'].reshape(-1).tolist(),'cost':val(sol['cost']),'exitflag':int(val(sol['exitflag'])),
        'iterations':int(val(sol['iterations'])),'function_count':int(val(sol['functionCount'])),
        'optimality':val(sol['optimality']),'message':sol['solverMessage']})

negative=[]
for n in (2,6,10):
    for mode in ('basic','prior_only','process_only','full'):
        q=loadmat(out/f'group_{mode}_{n:02d}.mat');r=q['r'];pair=[]
        for cid in r['call_ids'][:,100].astype(int):
            sol=loadmat(out/'calls'/f'call_{cid:04d}.mat')['sol']
            pair.append({'rho':sol['rho'].reshape(-1).tolist(),'cost':val(sol['cost'])})
        negative.append({'sequence':n,'mode':mode,'starts':pair})

assessment={'execution_and_audit_passed':True,'full_diagnostic_matrix_completed':False,
    'performance_passed':False,'conclusion_allowed':False,'stop_gate_applied':True,
    'optimization_calls':434,'optimization_limit':1077,'unspent_calls_not_reallocated':643,
    'prediction_calls':90,'prediction_limit':216,'numerical_and_independent_audit_seconds':closed['elapsed_seconds'],
    'time_limit_seconds':7200,'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0,'production_updates':0,
    'basic_parameter_and_prediction_passes':3,'basic_reliability_passes':2,
    'prior_only_nonzero_completed':2,'prior_only_nonzero_parameter_passes':0,
    'process_only_nonzero_completed':0,'process_only_nonzero_stopped':2,
    'full_nonzero_completed':0,'rolling_warm_calls':0,'zero_input_endpoint_pairs':12,
    'prior_attribution':prior_attribution,'low_speed_start_sensitivity':low,
    'zero_input_controls':negative,'manifest_checks':checks,
    'confirmed':'Initial parameter regularization can prevent accurate recovery even in full history with w fixed to zero; basic data allow recovery in all three matched-model sequences, with one low-speed start-sensitive solve.',
    'unresolved':['Complete process-residual allocation effect','Full joint objective versus rolling history compression',
                  'Global identifiability or global solver optimality','Complex-plant high-speed prediction deficit and real-time control benefit']}
write('assessment.json',assessment)

names={'basic':'基础辨识','prior_only':'仅保留先验','process_only':'仅保留过程项','full':'完整原目标',
       'rolling_baseline':'原两秒移窗（复用）','rolling_relinearized':'重新线性化（复用）'}
table=['|组|速度 m/s|完成时刻|新增优化|四参数RMSE（各≤0.02）|一秒预测 / 名义|判定|',
       '|---|---:|---:|---:|---|---|---|']
for mode in ('basic','prior_only','process_only','full','rolling_baseline','rolling_relinearized'):
    for n,v in ((1,.8),(5,1.25),(9,2.0)):
        r=lookup.get((mode,n))
        if r is None:
            why='低速基础可靠性门停止' if n==1 else '过程组求解停止后未进入'
            table.append(f'|{names[mode]}|{v}|未运行|0|—|—|{why}|')
            continue
        if not r['complete']:verdict='6秒两起点均达80迭代上限，停止；不能验收末段性能'
        elif mode=='basic' and n==1:verdict='参数/预测通过；双初值可靠性门未通过'
        elif r['performance_pass']:verdict='参数/预测通过'
        else:verdict=f"参数未通过（{r['parameters_passed']}/4）；预测优于名义"
        prm=', '.join(fmt(x) for x in r['parameter_rmse'])
        table.append(f"|{names[mode]}|{v}|{r['completed_times']}/39|{r['new_calls']}|{prm}|{fmt(r['prediction_rmse'])} / {fmt(r['nominal_prediction_rmse'])}|{verdict}|")

nonpositive=['|调用|速度|时刻 s|起点|迭代/函数评估|目标成本|一阶最优性|',
             '|---:|---:|---:|---:|---|---:|---:|']
for r in audit['nonpositive_calls']:
    nonpositive.append(f"|{r['call']}|{r['speed']}|{r['time']}|{r['start']}|{int(r['iterations'])}/{int(r['function_count'])}|{r['cost']:.8g}|{r['optimality']:.8g}|")

report=f'''# 完整历史、先验与过程残差诊断结果

已按批准的停止门结束。新增 **434/1077次优化**、90/216次条件预测；数值核验、计算和独立审计共 **{closed['elapsed_seconds']/60:.4f}分钟**，未超过120分钟。余下643次优化没有使用或转移。生产控制代码、Actor/Critic、旧结果和论文不变；新车辆轨迹、训练均为0。

执行及保存结果审计通过，**诊断矩阵未全部完成，整体性能未验收通过**。低速基础组的一个初值敏感点、中高速过程组的求解终止分别触发停止门；完整原目标和条件移窗暖启动未在非零输入数据上执行。所有未完成项明确保留，不将空项当作通过或零误差。

## 最重要的结论

本批模型匹配、无噪声、恒参数数据可以支持参数恢复；原先验却会让偏离真值的解具有更低目标成本。这个矛盾在**保留全部历史、固定过程残差为零**时依然存在，因此不能继续把当前参数偏差全部归到两秒窗口的信息压缩或那一个线性化点上。

另一方面，数值终止和估计正确性需要分开：低速有一次错误参数解因步长条件退出；过程组在参数已接近真值时仍达到迭代上限。两者都不能只用“返回了有限解”概括为可靠收敛。

## 各组结果

参数RMSE使用末五秒26点，归一化参数本身的无量纲误差；一秒预测是按原测量尺度归一化后的四通道RMS，不是米制跟踪误差。每个完整新拟合组39时刻×两个固定初值=78次。名义预测直接复用，同一18时刻、同一记录输入和初始测量。真值只用于解选择完成后的Analysis。

{chr(10).join(table)}

基础组按原定数值有效性及目标成本选择后，三速度参数和预测均通过，逐参数12/12；中、高速通过双初值可靠性门，低速未通过。仅先验组中速0/4、高速2/4参数通过，严格工况0/2；高速第三项0.020597仍高于0.02，未四舍五入为通过。两组一秒预测仍优于名义，说明“预测有改善”和“参数已准确恢复”是不同结论。

零输入四组×三速度共24次，仅在t=20拟合。去先验的两组从rho=0和rho=-0.2出发分别保留不同参数，两个成本都为0；保留先验的两组均回到rho≈0。这是没有参数信息时的负对照，既不证明恢复真值，也不支持以后不分工况地彻底删除先验。

## 根因归属与证据

### 初始参数先验的目标偏差已得到直接证据

中速基础组综合参数RMSE为2.604e-10，加回原先验后升至0.0746117；高速从1.113e-10升至0.0356483。两个初值在末段的参数差分别仅5.263e-9、2.541e-9，支持这是当前目标稳定地选择了有偏解，而非只撞到某一个坏初值。两初值仍不是全局最优性证明。

真实参数为[0.1,-0.1,0.08,-0.08]，原参数先验均值为0、标准差均为0.4，因此真值本身承担0.205的参数先验成本。数据无噪声，真值轨迹的测量和过程成本均为0；初始真实状态也是0，初始状态先验成本为0。

|速度|拟合解的状态先验成本|参数先验成本|测量成本|拟合总成本|真值总成本|
|---:|---:|---:|---:|---:|---:|
|1.25|{prior_attribution[0]['mean_initial_state_prior_cost']:.8g}|{prior_attribution[0]['mean_parameter_prior_cost']:.8g}|{prior_attribution[0]['mean_measurement_cost']:.8g}|{prior_attribution[0]['mean_total_cost']:.8g}|0.205|
|2.0|{prior_attribution[1]['mean_initial_state_prior_cost']:.8g}|{prior_attribution[1]['mean_parameter_prior_cost']:.8g}|{prior_attribution[1]['mean_measurement_cost']:.8g}|{prior_attribution[1]['mean_total_cost']:.8g}|0.205|

两个速度各26个末段窗口均如此。即使给优化器真实参数，它也会因当前目标的取舍而偏向一个总成本更低的有偏方案。这足以否定“真值必然是当前目标的最优解”，不需要声称已经证明全局最优。初始状态先验在保存解中只贡献约1e-9量级，主要惩罚确来自参数项。

这是本批数据、时长、权重下的**初始参数正则与有限数据信息不匹配**。不能推导为所有噪声条件下都应该删除先验，也不能把先验作用本身称为程序错误。

### 数值可靠性也是实际障碍，但与数据不可辨识不同

低速t=18.8秒，从rho=0出发的解接近真值，成本8.347e-19；从rho=-0.2出发的解仍接近-0.2，成本0.055412，参数差约0.30。后者仅2次迭代后以步长条件退出（exitflag=2），一阶最优性187.697，远未达到1e-5。它并非“另一组同样解释数据的等价参数”，而是明显更差的数值结果。该速度后续先验/过程/完整组及移窗比较全部跳过。

中、高速过程组分别完成t=2、3、4、5、6秒五个拟合点；t=6秒两个预定初值均触及80次迭代上限，退出码0，故停止该速度后续组。没有提高迭代上限、加初值或重试。五次非正退出为：

{chr(10).join(nonpositive)}

这些成本很小，t=6秒参数也已接近真值；因此**不能把这两次分支停止解释为过程残差导致参数恢复失败**。它们说明当前固定预算内没有满足既定数值收敛门。长前缀和逐拍过程变量的数值尺度/曲率需要核查，但仅凭保存结果不能唯一归因到某一种求解算法缺陷。

全部434次返回均有限可行，5次退出码0；另有正退出但一阶最优性超过1e-5的记录，已在独立审计中列明。正退出同时可能包含步长停止，不等同于全局最优。没有凭“可行”放宽停止门。

### 历史压缩与过程残差分配仍未完成归因

完整原目标在非零输入数据上没有运行，条件移窗暖启动为0次。所以本轮不能给出原始完整目标与移窗目标的净差、不能断定到达先验压缩正确或错误，也不能为重新线性化方案背书。

只加先验已经能造成偏差，说明压缩误差不是产生这类偏差的必要条件；它仍可能另有影响。过程组早段接近真值也不能代替20秒末段的完整消融。必须保留这些未知项。

## 最小修复建议（未实施）

- 先在隔离诊断入口核查变量/残差尺度和终止判据，区分步长停止、迭代上限与一阶最优性；保持物理目标、约束和验收阈值，不把“增大迭代预算”直接当作算法修复。低速已有好解和坏解的同一目标记录，可作为最小数值复核对象。
- 然后针对**初始参数先验相对观测信息的强度及更新依据**提出一个最小候选，依据已知初始化不确定性、测量噪声和信息条件设定，不能根据真值误差事后挑权重。匹配无噪声数据与含噪/弱激励的要求应分开；不能直接把无先验组推广为生产默认。
- 数值可信性门通过后，才补齐被停止的完整原目标及条件移窗对照；在此之前暂停继续修改到达先验线性化或历史压缩方式。本次未批准也未执行任何续跑。
- 复杂车辆高速预测缺口、真实扰动、时变参数以及闭环收益都未由本批合成数据解决；不改Actor/Critic，不把辨识结果写成控制性能提升。

## 预算、保护与验收

- 优化调用：基础组234、仅先验非零输入156、仅过程非零输入20、零输入负对照24，合计434；非零输入完整原目标及移窗暖启动0。每次在调用前记账，返回后保存，434份唯一调用记录全部纳入审计。
- 条件预测90次；没有新增车辆轨迹。总数值核验、计算与独立审计{closed['elapsed_seconds']:.3f}秒。计算本身{execution['elapsed_seconds']:.3f}秒。120分钟窗口不重置，不使用剩余预算。
- 生产等价、先验重现、旧目标重现最大差0；导数方向相对误差3.68e-10。25行汇总及每次选择/初值/预算独立复算通过，最大指标误差{audit['maximum_metric_error']:.3g}，最大约束违反{audit['maximum_violation']:.3g}。
- 535项受保护对象、4807项旧证据、5项冻结执行源文件全部哈希保持。生产代码、Actor/Critic、旧结果、论文未变。只新增隔离测试、协议、结果及更新进度。
- 生命周期：“离线诊断按停止门完成，先验目标偏差有直接证据，过程与压缩归因未完整”；conclusion_allowed=false，不推进正式验证门，整体性能未通过。

证据：[冻结协议](../../docs/MHE_FULL_HISTORY_DIAGNOSIS_PROTOCOL.md)、[完整机器汇总](summary.json)、[验收与归因记录](assessment.json)、[独立审计](audit.json)、[两个起点逐时刻记录](two_start_diagnostics.json)、[停止决策](decisions.json)、[执行预算](budget.json)、[数值窗口关闭记录](numerical_work_closed.json)、[调用账本](calls.csv)。

## 总结

原参数先验让有偏解比真值更符合当前优化目标，这一点不依赖历史压缩；同时存在必须单独处理的数值终止问题。应先建立可信的求解判据，再修正先验与观测信息的关系。过程残差和历史压缩的独立影响尚未查完，本包已停止，不自动调参或追加实验。
'''
(out/'REPORT.md').write_text(report)

with (out/'group_results.csv').open('w',newline='') as f:
    fields=['mode','sequence','speed_mps','negative_control','reused','complete','completed_times','new_calls',
            'rho_rmse','parameters_passed','parameter_pass','prediction_rmse','nominal_prediction_rmse','prediction_pass',
            'numerical_pass','stable_last5s','performance_pass','attribution_eligible','stop_reason']
    writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
    for r in rows:writer.writerow({k:r[k] for k in fields})

status_path=root/'docs/CURRENT_STATUS.md'
previous=status_path.read_text()
assert previous.startswith('# 当前进度表\n')
entry=f'''\n**2026-10-22 完整历史、先验与过程残差诊断按停止门完成：初始参数先验造成目标偏差，过程与压缩归因仍未完成**

所属“MHE 自适应控制系统／核心系统补齐”，兼顾“正式实验、结果审计与论文”。用户批准三项诊断、1077次优化/120分钟，复用六条恒参数数据。实际434次优化、90次条件预测；数值核验、计算及独立审计{closed['elapsed_seconds']/60:.4f}分钟，未重试、调参或用剩余643次追加工作。生产控制代码、Actor/Critic、论文和旧证据保持，新车辆轨迹及训练均为0。

基础组按数值有效性及成本选择后的三速度综合归一化参数RMSE为4.238e-9/2.604e-10/1.113e-10，逐参数12/12且预测均优于名义；但低速18.8秒另一初值返回明显较高成本、约0.30参数差，步长退出时一阶最优性187.697，故低速后续停止。中、高速基础可靠性门通过。

完整历史仅加回初始先验，中/高速综合参数RMSE升至0.0746117/0.0356483，逐参数0/4及2/4，严格工况0/2；预测0.00910416/0.01580835仍优于名义。两个起点末段差均<6e-9。真值先验成本0.205，偏置解总成本均值0.0403923/0.1422166，两个速度各26窗真值更贵；保存解状态先验成本仅1e-9量级，主要惩罚来自参数项。因此初始参数先验与有限数据权重的取舍在没有历史压缩时就会阻碍准确恢复。

中、高速过程组各完成5/39点，t=6秒两起点均达80迭代上限，按门停止该速度后续。其参数已接近真值但收敛条件未满足，不能据此把偏差归因于过程残差。非零输入完整原目标和条件移窗暖启动均未运行，压缩影响仍未分离。零输入12组端点对照完成：无先验的不同参数可同为零成本，不能宣称唯一辨识。诊断矩阵未全部完成、整体性能未通过。

25行汇总、434份唯一调用记录审计通过；最大指标误差1.39e-17、最大约束违反2.22e-16，5次非正退出完整披露。535项保护对象、4807项旧证据和5项冻结执行源哈希保持。新增仅为隔离测试、结果、协议及本进度记录。生命周期“按停止门完成，先验偏差有证据，过程与压缩归因未完整”；conclusion_allowed=false，不推进正式验证门。

证据：[完整报告](../results/mhe_full_history_diagnosis_20261022/REPORT.md)、[验收与归因](../results/mhe_full_history_diagnosis_20261022/assessment.json)、[独立审计](../results/mhe_full_history_diagnosis_20261022/audit.json)、[执行协议](MHE_FULL_HISTORY_DIAGNOSIS_PROTOCOL.md)。下一未批准建议：先核查数值尺度/终止可信性，再校准初始参数先验与观测信息的关系；通过后方可补齐过程与压缩对照。不自动继续。
'''
status_path.write_text('# 当前进度表\n'+entry+previous[len('# 当前进度表\n'):])

sources=out/'analysis_source';sources.mkdir()
for p in sorted(test.iterdir()):
    if p.is_file():(sources/p.name).write_bytes(p.read_bytes())
p=root/'tests/mhe_parameter_residual_ablation/read_mat_v5.py'
(sources/p.name).write_bytes(p.read_bytes())
(out/'CURRENT_STATUS_after.md').write_bytes(status_path.read_bytes())
write('final_integrity.json',{'passed':True,'manifest_checks':checks,'status_snapshot_sha256':digest(out/'CURRENT_STATUS_after.md'),
    'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0,'production_updates':0})
entries=[]
for p in sorted(out.rglob('*')):
    if p.is_file() and p.name not in ('seal_manifest.json','seal_summary.json'):
        entries.append({'path':str(p.relative_to(out)),'bytes':p.stat().st_size,'sha256':digest(p)})
stamp=datetime.now(timezone.utc).isoformat()
manifest={'sealed_utc':stamp,'scope':'434 counted optimizations, 90 conditional forecasts, stopped branches, reused baselines, independent audit, reports and source snapshots.',
    'file_count':len(entries),'total_bytes':sum(x['bytes'] for x in entries),'files':entries}
write('seal_manifest.json',manifest)
assert all(digest(out/x['path'])==x['sha256'] for x in entries)
seal={'status':'SEALED/MATCH','sealed_utc':stamp,'file_count':len(entries),'total_bytes':manifest['total_bytes'],
    'manifest_sha256':digest(out/'seal_manifest.json'),'optimization_calls':434,'performance_passed':False,
    'full_diagnostic_matrix_completed':False,'conclusion_allowed':False,'new_vehicle_trajectories':0,'training_updates':0,'critic_updates':0}
write('seal_summary.json',seal)
print(json.dumps(seal,ensure_ascii=False,indent=2))
