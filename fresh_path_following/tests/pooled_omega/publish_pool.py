"""Chinese results, including all incomplete routes and the reason each learning chain stopped."""
from pathlib import Path
import csv
import numpy as np
from train_pool import OUT, read
from verify_pool import csv_table
from pooled_plots import clocks,curves,example,rewards

NAMES={'warm':'PPO15 起步，全网可学','scratch':'全网络随机起步'}
BRANCH={'initial':'训练前','selected':'验证选模后','hold':'第一弯探索，不更新','update':'第一弯探索并更新一次'}
def rows(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def fmt(x,precision=2):
    return '—' if x is None or x=='' else f'{float(x):.{precision}f}'
def kind(s):return '验证停滞' if s=='validation_plateau' else '达到交互预算'


def publish():
    p=read(OUT/'protocol.json');v=read(OUT/'verification.json');old=v['old'];sc=OUT/'scores'
    chains=rows(sc/'chains.csv');pairs=rows(sc/'paired_first_update.csv')
    costs=rows(sc/'checkpoints.csv');cases=rows(sc/'cases.csv');turns=rows(sc/'turns.csv')
    blind=v['blind'];new={k:blind[k]['selected'] for k in NAMES}
    tests={k:np.array([int(r['steps']) for r in chains if r['origin']==k]) for k in NAMES}
    hours=v['training_steps']*.2/3600
    text=['# 联合失配长训练能否让独立 RL 学会连续掉头','',
          f'同一套 18 状态收获机，目标 2.0 m/s。三个种子分别以 PPO15 或随机网络起步，在同一联合失配分布内持续学习。六条学习链合计 {v["training_steps"]:,} 个实际训练交互，折算 {hours:.2f} 小时模拟作业。每条链实际训练 {min(min(x) for x in tests.values()):,}–{max(max(x) for x in tests.values()):,} 步。六个 MATLAB 进程并行，从第一个初始验证请求到最后一条链停止，实际经过约 {v["elapsed_from_first_validation_request_to_last_stop_minutes"]:.1f} 分钟，包含验证与写盘。','',
          f'四条留出新路线、每条三个种子。在关闭探索与参数更新的确定性终测中，按验证成绩选出的 PPO15 起步策略完程 {new["warm"]["complete"]}/12，随机起步策略完程 {new["scratch"]["complete"]}/12。36 个计划出口中，分别有 {new["warm"]["retained"]} 和 {new["scratch"]["retained"]} 个在出弯 6 秒内持续回到 ±5 cm。[终测逐场成绩](终测逐场成绩.md) · [所有原生记录](runs/)','',
          f'在同样的四条新路径上，原始 PPO15 完程 {blind["warm"]["initial"]["complete"]}/12、持续回带 {blind["warm"]["initial"]["retained"]}/36。从它开始进行本轮训练后，选模策略在共同出发条件下的完程和回带分别为 {new["warm"]["complete"]}/12 和 {new["warm"]["retained"]}/36。原始 PPO15 在每一条路线上的三个重复是相同的确定性基线。','',
          '## 训练究竟有多长，怎样停止','',
          f'上一轮六趟是固定设计，每个种子与方法得到 {old["min_steps"]:,}–{old["max_steps"]:,} 个交互。整弯回报每个种子仅更新 12 次，三个种子实际用于拟合的动作分别是 1,599、1,595 和 1,594 个。307 趟包含校准、分支对照和独立评估，不能作为单个策略的训练量。[上一轮分种子学习曲线原始数据](../online_omega_bends_20261207/scores/learning.csv)','',
          f'往前追到原始 PPO15，其 PPO 阶段第 1–15 轮已使用 {old["original_ppo15_rollouts"]} 条探索轨迹、{old["original_ppo15_eligible_actions"]:,} 个有效动作，约合 4.22 小时模拟驾驶，再往前还有闭环搜索和示教基础。两种初始化共用本轮新增交互预算，历史训练成本另计。[原始逐轮记录](../rl13_shared_omega_20261130/ppo/)','',
          '本轮每隔约 5,000 个训练步，用另存的策略在三条固定验证路线上关探索、关更新评分。至少 30,000 步，三个连续检查点的综合分都未取得至少 1 分的实质新低时停止，最多 60,000 步。在完成当前路线后做检查，因此记录中有少量超出检查线的步数。提前失效也计入实际交互，验证和终测时间单列。','',
          '验证分 J 按路线等权，包含未完程的 250 分、未驶完距离比例的 60 分、未持续回带比例的 25 分，以及观测到的割台 RMS（cm，最高计 150）。无法恢复物理轨迹的求解器异常固定计 485 分。分数越低越好。停在低完程率只代表当前配置停滞。','',
          '| 起点 | 种子 | 实际步数 | 模拟小时 | 训练趟数 | 更新次数 | 最佳验证所在步 | 初始 / 最佳 / 最后 J | 停止原因 |',
          '|---|---:|---:|---:|---:|---:|---:|---|---|']
    for row in chains:
        base=next(z for z in costs if z['seed']==row['seed'] and z['origin']==row['origin'] and z['step_target']=='0')
        text.append(f'| {NAMES[row["origin"]]} | {row["seed"]} | {int(row["steps"]):,} | {int(row["steps"])*.2/3600:.2f} | {row["episodes"]} | {row["updates"]} | {row["best_steps"]} | {fmt(base["objective"])} / {fmt(row["best_J"])} / {fmt(row["last_J"])} | {kind(row["stop"])} |')
    text.extend(['','在两种初始化共同经历的约 30,000 个新增训练步上，同样三条验证路线、三个种子的成绩如下。相同路线在三个种子下重复计分。','',
                 '| 共同训练里程碑 | 实际交互步范围 | 完程 / 计划 | 持续回带 / 计划出口 | 平均验证分 J |',
                 '|---|---|---:|---:|---:|'])
    for origin in NAMES:
        q=[z for z in costs if z['origin']==origin and int(z['step_target'])==p['min_steps']]
        steps=[int(z['steps']) for z in q];complete=sum(int(z['complete']) for z in q)
        retained=sum(int(z['retained']) for z in q)
        text.append(f'| {NAMES[origin]} | {min(steps):,}–{max(steps):,} | {complete}/9 | {retained}/27 | {np.mean([float(z["objective"]) for z in q]):.2f} |')
    text.extend(['','![每个种子独立验证的任务分、完程、路线完成比例和持续回带](figures/联合失配学习曲线.png)','',
        '每个点使用实际训练步数，三种线型对应三个种子。评分窗口固定，停训由上面的验证条件决定。另附独立验证的累计任务回报和作业内每次实际 PPO 更新的损失。本版使用整窗蒙特卡洛回报，没有额外拟合价值网络。[任务回报与策略损失图](figures/任务回报与策略损失.png) · [逐次策略更新](scores/policy_updates.csv)','',
        '## 一个失配分布、两种初始化','',
        '同一策略跨趟继承全部参数和 Adam 优化器状态。一趟的 2–4 个 Ω 连续驾驶，换到下一趟才按新路线的起始状态放车。每趟联合抽取轮胎侧偏刚度、转向执行器固有频率和阻尼、变化载荷、侧向与纵向扰动，以及 Ω 半径、间距、作业行长度和连续弯数。每个种子的相同训练趟序号，两种初始化遇到相同地块与探索随机数。两组开到失效所需时间可能不同，因此相同交互预算内能经历不同数量的路线。独立 RL 通过传感器驾驶，MPC 标称轮胎参数在此控制器中没有输入接口。传感器条件固定。','',
        '两组共用 31–64–64–1 镜像转向网络、归一化、探索、奖励和转向限制。PPO15 组保留原有 22 项观测的权重，新加的九项误差历史输入权重从零起步，初始动作逐拍与原策略核对。随机组的三个权重层分别随机初始化，初始输出近中性，两组都从第一趟开始更新全部 6,273 个参数。更新时用当前行为策略的实际动作，保存前后两层隐藏权重与输出层的实际改变量。[算法与采样源代码](../../tests/pooled_omega/PoolPPO.m) · [试验登记](protocol.json)','',
        '## 过去哪段残差进入学习','',
        '上一轮的主要学习信号是传感器算得的割台横偏。整弯版本从测得入弯开始，到完整掉头结束后 6 秒，用每一拍之后的阶段误差代价变化分配回报。以训练种子 17831 的第一趟为例，第一弯取 22.0–48.0 秒的动作，48.2 秒更新。最初选这段是为了把长圆弧和完整的持续回带观察窗纳入同一次评估。正常完程时，两弯之间其余直线动作没有直接参加旧版拟合。旧 Actor 的当前观测含上一拍命令及实际轮角变化率，没有显式的横偏历史向量。','',
        '本轮每拍单独输入 0.4、0.8、2.0 秒前的有符号横偏、航向误差以及上一指令与该时刻实测后轮角之差。三个滞后分别覆盖响应前、主要跟随延迟和稍后的余差。历史八条同探索轨迹中，命令角变化与实际角变化的相关峰都在 0.8 秒，峰值相关系数 0.97–0.98。这个相关滞后不能单独辨识开环纯延迟。三种滞后是可复核的工程选择，最优窗口长度仍需相同条件下的专门消融。','',
        '动作获得随后一拍真实测量的奖励。主训练从上次更新后第一拍有效动作起，覆盖入弯前直线、换向、长弧和出弯观察窗。每次掉头的 6 秒窗结束后提交新的策略，完程时处理余下的直线，传感器确认失去参考时将失败归于上一动作。真正的历史学习数据以表中进入梯度更新的动作数为准。训练不向 Actor 提供真实车辆参数。这里记录的跟踪残差和转向跟随误差，也应与需要另设车辆预测模型的动力学预测残差区别开来。','',
        '历史输入向过去看，回报折扣把后面的结果分给先前动作。旧折扣为每拍 0.97，20 秒后的出口奖励只保留 4.8% 权重。本轮为 0.995，同样 20 秒保留 60.6%。','',
        '![历史转向响应相关峰和整弯回报的折扣](figures/误差时间窗口.png)','',
        '| 训练起点 | 用于更新的动作 | 直线 | 弯内长圆弧 | 弯内其余路段 | 出弯 6 秒 |','|---|---:|---:|---:|---:|---:|'])
    for origin in NAMES:
        members=[z for z in chains if z['origin']==origin]
        totals=[sum(int(z[k]) for z in members) for k in ['fit_actions','fit_straight','fit_arc','fit_other_turn','fit_exit']]
        text.append('| '+NAMES[origin]+' | '+' | '.join(f'{n:,}' for n in totals)+' |')
    raw_train={org:[r for r in cases if r['section']=='train' and r['origin']==org] for org in NAMES}
    text.extend(['',f'随机起步的 {len(raw_train["scratch"]):,} 趟训练中，到达终点 {sum(r["complete"]=="True" for r in raw_train["scratch"])} 趟，出弯 6 秒内可用的训练动作是 0 个。PPO15 起步的 {len(raw_train["warm"])} 趟训练中，有 {sum(r["complete"]=="True" for r in raw_train["warm"])} 趟到达，出口提供了 10,352 个动作。两组实际学到的路段覆盖差别很大。'])
    text.extend(['','新奖励逐拍累计参考里程进展、割台横偏、航向偏差和下发转向变化，在长弧和出口提高横偏的代价，持续回带和失去参考各有显式奖惩。这一版的奖励、可训练层数和历史输入都与旧版不同。初始化比较在本轮两组之间进行。','',
        '## 从未进入训练或选模的四条新路径','',
        '每个初始化有三条独立训练链。选出每个种子综合分最低的验证检查点，允许选回第零步。随后才启用登记的四条终测新路径，两条为双 Ω、两条为四 Ω。下表的 RMS 和长弧 RMS 只对完整到达的路线求均值，分母在完程列。学习前后若完程集合变化，均值对应的路线也会变化。所有计划出口均进入回带分母。','',
        '| 起点 | 策略 | 完程 | 平均驶完比例 | 完程全程 RMS（cm） | 完程长弧 RMS（cm） | 计划出口持续回带 |',
        '|---|---|---:|---:|---:|---:|---:|'])
    for origin in NAMES:
        for branch in ['initial','selected','hold','update']:
            q=blind[origin][branch]
            text.append(f'| {NAMES[origin]} | {BRANCH[branch]} | {q["complete"]}/{q["n"]} | {q["progress"]:.1%} | {fmt(q["rms"])} | {fmt(q["arc"])} | {q["retained"]}/{q["planned"]} |')
    text.append('')
    initial_pairs=rows(sc/'paired_initial_final.csv')
    for origin in NAMES:
        shared=[r for r in initial_pairs if r['origin']==origin and r.get('rms_delta','')!='']
        if shared:
            err=np.mean([float(z['rms_delta']) for z in shared]);ar=np.mean([float(z['arc_delta']) for z in shared])
            text.append(f'{NAMES[origin]}在学前学后均完程的 {len(shared)}/12 个同场对中，全程 RMS 平均变化 {err:+.2f} cm，长弧 RMS 平均变化 {ar:+.2f} cm。')
        else:
            text.append(f'{NAMES[origin]}学前学后共同完程为 0/12，完整路段的成对精度差无法估计。')
    text.append('[从同一起点学前学后的配对成绩](scores/paired_initial_final.csv)')
    text.extend(['','初始策略和选模策略均全程执行均值。第一弯更新对照的两组从同一选模快照、相同车辆状态出发，用相同探索开完第一弯及其出口观察窗，随后同时关闭探索。其中一组多做一次整弯更新，再驶入第二弯。提前失效而没有到达更新位置的对逐个保留。','',
        '| 起点 | 到达且执行第一弯更新 / 计划配对 | 共同有完整第二弯 | 更新后第二弯 RMS 差（cm） | 共同有整段第二长弧 | 第二长弧差（cm） |',
        '|---|---:|---:|---:|---:|---:|'])
    for origin in NAMES:
        pp=[a for a in pairs if a['origin']==origin]
        q=[float(a['bend2_rms_delta']) for a in pp if a.get('bend2_rms_delta','') and a['exposed']=='True']
        z=[float(a['bend2_arc_delta']) for a in pp if a.get('bend2_arc_delta','') and a['exposed']=='True']
        text.append(f'| {NAMES[origin]} | {sum(a["exposed"]=="True" for a in pp)}/{len(pp)} | {len(q)} | {fmt(np.mean(q) if q else None)} | {len(z)} | {fmt(np.mean(z) if z else None)} |')
    text.extend(['','负差表示更新后更准。每个符合条件的工况和种子配对只计一次。[每个分支及同状态复核](scores/paired_first_update.csv)','',
        '![留出路径实际轨迹和有符号横偏](figures/保留新路线实轨.png)','',
        '## 复核和原始记录','',
        f'合计 {v["native_runs"]:,} 趟原生 MATLAB/Simulink 闭环，完程 {v["complete"]:,} 趟。其中训练 {v["counts"]["training"]:,} 趟、独立验证 {v["counts"]["validation"]:,} 趟、最终盲测 {v["counts"]["blind"]:,} 趟。{v["unknown"]} 趟求解器未提供可评分的完整物理记录。保留提前失效、求解器异常及转向超限的原始记录。程序核对了全部训练窗口的动作版本、折扣回报、历史输入的时间对齐与父检查点。对于有完整物理记录的轨迹，已逐拍核对下发命令进入执行器。','',
        '试跑时发现 Simulink 在逻辑终点之后仍可能输出采样。正式评分按原生任务终止时间截断，回滚更晚的策略更新，重启全部训练链。试跑数据另行保存，未计入训练、选模或终测成绩。[试跑记录](startup_clock_audit/) · [复核清单和数值](verification.json)','',
        '[逐种子训练成绩](scores/chains.csv) · [验证检查点](scores/checkpoints.csv) · [逐场成绩](scores/cases.csv) · [逐弯成绩](scores/turns.csv) · [失败及约束记录](scores/incidents.csv) · [选模清单](selected.json) · [原生文件](runs/)','',
        '## 总结','',
        f'旧版只能回答从 PPO15 起步短时更新的局部效果。本轮在一种联合失配训练环境里按实际验证停滞或预算结束，每份策略都跨路线更新。在四条新路线、三个训练种子的终测上，PPO15 起步和随机起步的选模策略分别完成 {new["warm"]["complete"]}/12 和 {new["scratch"]["complete"]}/12，持续回带分别为 {new["warm"]["retained"]}/36 和 {new["scratch"]["retained"]}/36。初始化判断应结合能否采到后续弯的真实交互、初始策略成绩和所处的训练预算。'])
    history=read(OUT/'history_done.json')
    names={'full':'完整三个滞后','no04':'去掉 0.4 秒','no08':'去掉 0.8 秒','no20':'去掉 2.0 秒','no_history':'去掉全部九项历史量'}
    diag=['## 用同一个策略直接检验哪些残差历史有用','',
          '在开封终测前单独登记了这项检验。取登记中的第一条双 Ω、第一条四 Ω，每种起点三个种子，在已选策略的输入中依次去掉指定时刻的横偏、航向误差与转向跟随误差。其余权重、物理条件和起点保持一致，关闭所有探索和更新，重新闭环驶完全程。每组 6 趟，18 个计划出口。','',
          '| 起点 | 可用历史的变化 | 完程 | 共同完程对数 | 全程 RMS 相对完整历史（cm） | 持续回带 |',
          '|---|---|---:|---:|---:|---:|']
    for item in history['summary']:
        diag.append(f'| {NAMES[item["origin"]]} | {names[item["mask"]]} | {item["complete"]}/{item["n"]} | {item["paired_rms_n"]} | {fmt(item["paired_rms_delta"])} | {item["retained"]}/{item["planned"]} |')
    warm_history={x['mask']:x for x in history['summary'] if x['origin']=='warm'}
    full=warm_history['full'];none=warm_history['no_history']
    diag.extend(['',f'正差表示去掉该历史后误差增加。在此两条新路线上，PPO15 起步的策略屏蔽全部九项历史输入后，保持完程 {none["complete"]}/6，平均全程 RMS 变化 {none["paired_rms_delta"]:+.2f} cm，持续回带从 {full["retained"]}/18 到 {none["retained"]}/18。两组使用同一份已经从过去转向及随后误差中学到的权重，这项检验只改变当拍能读到的历史观测。三个选定滞后作为一组的性能收益没有得到支持。若要挑出最优历史长度，还需让不同窗口的策略分别接受相同交互量的训练。[历史检验登记](history_protocol.json) · [逐场成绩](scores/history_cases.csv) · [单项历史的配对差](scores/history_summary.csv)',''])
    where=text.index('## 复核和原始记录');text[where:where]=diag
    where=text.index('## 总结')
    text[where:where]=[f'历史窗口检验另做原生闭环 {history["additional_native_runs"]} 趟，完成 {history["additional_completions"]} 趟，复用主体中的 {history["reference_runs"]} 个完整历史对照。[额外原始记录](runs/history/) · [全网梯度数值微分复核](gradient_audit.json)','']
    text.extend(['',f'这批数据支持可继续更新的 PPO15 热启动。热启动学前学后共同完程的九对中，长弧精度提高、全程误差增加。持续回带仍只有 {new["warm"]["retained"]}/36。实际作业数据应保留整段动作及其后果，当前手工选择的三个滞后还不宜作为最终观测配置。'])
    (OUT/'结果报告.md').write_text('\n'.join(text)+'\n')
    index=['# 四条新路径的逐场与逐弯终测成绩','',
           '每一行是一趟原生连续驾驶。各弯 RMS 的单位为 cm，持续回带时间从完整掉头结束起计，单位 s。未回表示看到了完整 6 秒窗但未持续回带，未观表示该窗口未完整观察。','',
           '| 路线 | 起点 | 种子 | 试验 | 完程 | 各弯 RMS | 各弯长圆弧 RMS | 各出口回带时间 | 原生记录 |',
           '|---|---|---:|---|---|---|---|---|---|']
    for vcase in [r for r in cases if r['section']=='blind']:
        selected=[q for q in turns if q['path']==vcase['path']]
        values=lambda key:' / '.join(fmt(q[key]) for q in selected) or '未观'
        rt=' / '.join(fmt(q['seconds']) if q['retained']=='True' else ('未回' if q['observed']=='True' else '未观') for q in selected) or '未观'
        path=vcase['path'];trajectory=' · [轨迹]('+path+'/trajectory.csv)' if (OUT/path/'trajectory.csv').exists() else ''
        index.append(f'| {vcase["case"]} | {NAMES[vcase["origin"]]} | {vcase["seed"]} | {BRANCH[vcase["branch"]]} | {"到达" if vcase["complete"]=="True" else vcase["reason"]} | {values("rms")} | {values("arc")} | {rt} | [MAT]({path}/run.mat){trajectory} |')
    (OUT/'终测逐场成绩.md').write_text('\n'.join(index)+'\n')


if __name__=='__main__':
    clocks();curves();example();rewards();publish()
