"""Chinese report built from the audited native results."""
import csv
import json
from statistics import mean
from figures import OUT,NAMES


def read(path):
    with path.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))


def cm(value):return f'{float(value):.2f}' if value not in ('',None) else '—'


def limits(a,b):
    return str(a) if a==b else f'{a}–{b}'


def recommended_cases(rows,turns):
    chosen=[r for r in rows if r['algorithm']=='boot' and r['stage'] in ('cold','replica_cold') and r['label'] in ('s20','online')]
    key=lambda r:(r['stage'],r['label'],r['case'],r['seed'])
    by_turn={(*key(r),r['turn']):r for r in turns if r['algorithm']=='boot'}
    rows_out=[]
    for r in sorted(chosen,key=key):
        out={'批次':'第一批' if r['stage']=='cold' else '第二批','路径':r['case'],'随机种子':r['seed'],
             '作业内学习':'20 秒后冻结' if r['label']=='s20' else '全程在线','完程':r['complete']=='True',
             '整趟达标':r['accepted']=='True','全程横向RMS_cm':cm(r['rms_cm']),'实际策略更新次数':r['updates']}
        for index,label in [('1','首弯'),('2','第二弯')]:
            t=by_turn[*key(r),index]
            for field,original in [('完整掉头RMS_cm','rms'),('最大绝对偏差_cm','peak'),('长弧RMS_cm','arc'),('持续回带时间_s','seconds')]:
                out[label+field]=cm(t[original])
            out[label+'持续回带']=t['retained']=='True'
        out.update({'控制器故障':r['faults'],'回退':r['fallbacks'],'约束超限':r['violations'],'原始记录目录':r['source']})
        rows_out.append(out)
    assert len(rows_out)==48
    with (OUT/'scores/短探索逐场成绩.csv').open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows_out[0]);writer.writeheader();writer.writerows(rows_out)
    return chosen


def publish():
    group=read(OUT/'scores/里程与达标.csv');rows=read(OUT/'scores/逐场成绩.csv')
    chains=read(OUT/'scores/各随机种子训练记录.csv')
    v=json.loads((OUT/'verification.json').read_text())
    g={(r['algorithm'],r['stage'],r['label']):r for r in group}
    available=[m for m in NAMES if (m,'cold','online') in g]
    cores=[m for m in ('forecast','boot') if m in available]
    labels={'s00':'0 秒','s02':'2 秒','s04':'4 秒','s06':'6 秒','s20':'20 秒','s60':'60 秒','online':'全程在线'}
    def result(r):
        return [f"{r['complete']}/{r['runs']}",f"{r['accepted']}/{r['runs']}",f"{r['route_majorities']}/{r['roads']}",cm(r['rms_cm']),cm(r['arc_cm']),f"{r['exits']}/{r['planned']}"]
    def tab(headers,data):
        return '| '+' | '.join(headers)+' |\n|'+'|'.join(['---']+['---:']*(len(headers)-1))+'|\n'+'\n'.join('| '+' | '.join(map(str,r))+' |' for r in data)
    def totals(method,tag):
        pair=[g[method,stage,tag] for stage in ('cold','replica_cold')]
        return dict(passes=sum(int(r['accepted']) for r in pair),exits=sum(int(r['exits']) for r in pair),
                    roads=sum(int(r['route_majorities']) for r in pair),
                    rms=mean(float(r['rms_cm']) for r in pair),arc=mean(float(r['arc_cm']) for r in pair))
    short=totals('boot','s20');live_short=totals('boot','online')
    tested=recommended_cases(rows,read(OUT/'scores/逐弯成绩.csv'))
    parts=['# 收获机从随机策略开始的持续在线学习',
           f"**从随机转向策略起步，在本车学习 20 秒，{short['passes']}/24 趟同时满足全程、两个长圆弧和两个出口的要求。** 八条未见路线各试三个随机种子，24 趟全部完程。最初 2 秒施加探索激励，之后继续用正常驾驶数据学习。20 秒共 100 个实测转移、20 次参数更新。整趟横向 RMS 平均 {short['rms']:.2f} cm，长圆弧平均 {short['arc']:.2f} cm，{short['exits']}/48 个出口持续回到 ±5 cm。在相同路线持续学习到底，{live_short['passes']}/24 趟达标，{live_short['exits']}/48 个出口持续回带。",
           '实验使用 2.0 m/s 原生 18 状态 MATLAB/Simulink 收获机。训练每趟连续四个 Ω，测试每趟连续两个 Ω。每次换训练路线只重置车辆初态与短时传感器历史，辨识参数、统计量、累计样本数和策略版本跨趟保留。各方法共用路线、车辆、起点和扰动。不同失配在每条路线联合施加。[路线划分核查](route_split_audit.json) · [实验与车辆条件](protocol.json)']
    parts+=['## 八条路线分别表现怎样','同一路线使用三个随机种子，从零在本车学习。表中横向 RMS 为各趟 RMS 的平均值，每条路线共有六个计划出口。']
    overview=[]
    for stage in ('cold','replica_cold'):
        for index,case in enumerate(sorted({r['case'] for r in tested if r['stage']==stage}),1):
            item=['第一批' if stage=='cold' else '第二批',str(index)]
            for label in ('s20','online'):
                rr=[r for r in tested if r['case']==case and r['stage']==stage and r['label']==label]
                item.extend([str(sum(r['accepted']=='True' for r in rr))+'/3',f"{mean(float(r['rms_cm']) for r in rr):.2f}",str(sum(int(r['retained']) for r in rr))+'/6'])
            overview.append(item)
    parts.append(tab(['批次','路线','学 20 秒达标','全程 RMS（cm）','回带出口','持续更新达标','全程 RMS（cm）','回带出口'],overview))
    parts.append('短探索学 20 秒唯一未达标的是第一批第 2 条路、种子 43193。两个出口均持续回带，但两个长弧 RMS 分别为 40.22、33.48 cm，全程 RMS 为 19.14 cm。逐场表含每个掉头的峰值偏差、持续回带时间与原始记录路径。[短探索 48 趟逐场成绩](scores/短探索逐场成绩.csv)')
    parts.append('![短探索的失败路线与有符号横偏](figures/短探索未达标路线的实际横偏.png)')
    budgets=read(OUT/'early_probe/short_budgets/6秒10秒20秒.csv')
    parts+=['## 从零需要多少个本车转移',
            '看到两批 20 秒的成绩后，固定短探索算法，在所有路线和种子上增测 10 秒，并补齐第二批 6 秒。不同预算的同一对车辆共用随机起点，在较短的学习时限到达前执行完全相同的转角。每 0.2 秒产生一个新转移。到点后都要把两次掉头开完。']
    parts.append(tab(['本车学习时长','实测转移','参数更新','整趟达标','达标路线','全程 RMS（cm）','长弧 RMS（cm）','持续回带出口'],
          [[r['seconds']+' 秒',str(5*int(r['seconds'])),r['seconds'],r['accepted']+'/'+r['runs'],
            r['road_majorities']+'/'+r['roads'],cm(r['rms_cm']),cm(r['arc_cm']),r['exits']+'/'+r['planned']]
           for r in budgets if r['block']=='both']))
    parts.append('同一预算在每条路至少有两个随机种子通过才记入“达标路线”。这一时间比较使用已有八条路线，10 秒档为补测。[时间预算设计](early_probe/short_budgets/design.json) · [72 条逐场计分及原始记录位置](early_probe/short_budgets/逐场.csv) · [各批及合计](early_probe/short_budgets/6秒10秒20秒.csv)')
    parts+=['## 在陌生路线上从零开始','每一趟重新抽取指定种子的初始转向系数，整趟只使用本车到当前时刻取得的观测。限时组到点冻结参数后继续驾驶。全程在线组持续利用新样本更新，直至车辆到达终点或任务提前终止。']
    cols=['控制器或学习预算','完程','整趟达标','达标路线','全程 RMS（cm）','长弧 RMS（cm）','持续回带出口']
    parts.append(tab(cols,[[NAMES[m]+'，全程在线',*result(g[m,'cold','online'])] for m in available]))
    for m in cores:
        parts.append('### '+NAMES[m])
        data=[]
        for l,tag in labels.items():
            if (m,'cold',l) not in g:continue
            r=g[m,'cold',l]
            data.append([tag,limits(r['min_updates'],r['max_updates']),*result(r)])
        parts.append(tab(['新路学习时长','实际策略更新',*cols[1:]],data))
    parts.append('整趟达标同时要求完程，全程及每一段长圆弧横向 RMS 均不超过 15 cm，两个完整掉头出口均在 6 秒内最后一次进入 ±5 cm 后持续至窗末且至少保持 1 秒，并通过故障、回退和四项转角约束检查。每条路至少 2/3 个种子满足上述全部条件才算该路线达标。按预登记标准，四条路都达标才算该组通过。RMS 为各完程趟的 RMS 均值，出口计数使用全部计划出口。不同种子复用了同一路径几何。[原验收标准](protocol.json) · [逐场成绩](scores/逐场成绩.csv) · [逐弯误差、峰值和回带时间](scores/逐弯成绩.csv)')
    parts.append('![累计驾驶时间与独立复测成绩](figures/实际驾驶时间与学习成绩.png)')
    repeat=read(OUT/'replication/scores/独立复验.csv')
    parts+=['## 换随机种子、换标定路线，再测四条新路',
            '第二批沿用同一套车速预测算法和开发选定的参数，重新随机初始化三个种子，使用另一条标定路线，再各自驶上四条与第一批不同的确认路线。两批合计八种路线与车辆联合失配。6 秒加 20 秒的测法先在标定路线上收集 30 个转移，再在当前路线上用 100 个转移继续学习。它和直接在当前路线上从零学满 20 秒分别记分。']
    repdata=[]
    for r in repeat:
        stage,label,title={'cold20':('cold','s20','当前路线从零学 20 秒'),
                          'cold_online':('cold','online','当前路线从零全程在线'),
                          'six_plus_twenty':('transfer','s20','先学 6 秒，再在当前路学 20 秒')}[r['rule']]
        one=g['forecast',stage,label]
        repdata.append(['车速预测 · '+title,f"{one['accepted']}/12",f"{r['accepted']}/12",
                        f"{int(one['route_majorities'])+int(r['route_majorities'])}/8",
                        f"{int(one['exits'])+int(r['retained'])}/48",
                        cm(one['rms_cm'])+' / '+cm(r['rms_cm']),cm(one['arc_cm'])+' / '+cm(r['arc_cm'])])
    for tag,title in [('s20','当前路线从零学 20 秒'),('online','当前路线从零全程在线')]:
        if ('boot','replica_cold',tag) in g:
            one=g['boot','cold',tag];two=g['boot','replica_cold',tag]
            repdata.append(['缩短探索 · '+title,f"{one['accepted']}/12",f"{two['accepted']}/12",
                   f"{int(one['route_majorities'])+int(two['route_majorities'])}/8",
                   f"{int(one['exits'])+int(two['exits'])}/48",
                   cm(one['rms_cm'])+' / '+cm(two['rms_cm']),cm(one['arc_cm'])+' / '+cm(two['arc_cm'])])
    parts.append(tab(['固定方法','第一批整趟达标','第二批整趟达标','两批达标路线','两批回带出口',
                      '两批全程 RMS（cm）','两批长弧 RMS（cm）'],repdata))
    parts.append('缩短探索版本在第一批开发路线已经选定。第二批主方案成绩出来后，将这个固定版本追加到第二批全部路线复测。[复验登记](replication/protocol.json) · [八条新路线与历史登记几何核对](replication/历史几何核对.json) · [36 趟逐场成绩](replication/scores/逐场.csv) · [每个掉头的原始成绩](replication/scores/逐弯.csv) · [缩短探索补充复验](early_probe/runs/replica_cold/) · [复验原始记录](replication/runs/)')
    parts.append('下图展示标准起步探索版本在第二批最难的一条路。三条线是同一路径上三个不同随机初始策略。种子 70709 的第一长圆弧 RMS 达 26.30 cm，两个出口仍都持续回带。按整趟指标，这一趟计为失败。')
    parts.append('![困难路线的实际割台运动与两个长圆弧的横偏](figures/独立复验困难路线的实际横偏.png)')
    parts+=['## 首弯出弯后，继续更新对第二弯有多少作用',
            '每对车辆从相同随机策略起步，一直学习到首个完整掉头出口后 6 秒，随后一辆冻结参数，另一辆继续学习。车辆仍按相同频率滚动规划和执行转向。逐拍核对分支前的已下发转角、控制器记录以及仿真真值状态完全相同。比较的是首弯已经学过以后，继续用后续测量更新的增量效果。']
    paired_table=[]
    for m,parent in [('forecast','replication'),('boot','early_probe')]:
        for r in read(OUT/parent/'second_turn/继续学习的第二弯成绩.csv'):
            if r['block']=='both':
                paired_table.append([NAMES[m]+' · '+('首弯后冻结' if r['arm']=='frozen' else '继续学习'),
                       r['paired']+'/'+r['planned'],cm(r['rms_cm']),cm(r['arc_cm']),r['retained']+'/'+r['planned']])
    parts.append(tab(['第二弯用法','可比第二弯','完整第二弯 RMS（cm）','第二长弧 RMS（cm）','第二出口回带'],paired_table))
    parts.append('短探索配置在首弯之后持续更新，第二弯 RMS 平均增加 0.38 cm，并少一次回带。标准探索配置在相同分支对照中减少 0.41 cm，第二出口维持 24/24 回带。这两种配置同时改变了起步探索时长与更新间隔。')
    parts.append('[标准探索逐对成绩](replication/second_turn/逐对第二弯.csv) · [短探索逐对成绩](early_probe/second_turn/逐对第二弯.csv)')
    parts+=['## 继续学习后，早期和末次策略各自怎样','先在独立验证路线上选择最早达到组级门槛的检查点。如果验证组一直未通过，则按预登记规则保留验证表现最好的检查点。同时保存每条训练链的末次策略。下表的“冻结”用于把训练车程与评分车程分开。“继续在线”在新路上从该检查点接着学，每次复验获得的数据只留在本趟。']
    early={};latest={}
    for m in available:
        parent={'forecast':'forecast','boot':'early_probe'}.get(m,'')
        cp=json.loads((OUT/parent/'checkpoints.json').read_text())
        early[m]=cp['chosen'][m];latest[m]=cp['validation'][m][-1]['label']
    data=[]
    for m in available:
        for tag,stage,label in [('早期选中，冻结','confirmation',early[m]),('早期选中，继续在线','transfer','online'),
                                ('末次，冻结','confirmation',latest[m]),('末次，继续在线','transfer_late','online')]:
            r=g[m,stage,label]
            t0,t1=float(r['min_start_steps'])*.2,float(r['max_start_steps'])*.2
            time=(f'{t0:.1f}' if t0==t1 else f'{t0:.1f}–{t1:.1f}')
            data.append([NAMES[m]+' · '+tag,time,limits(r['min_start_version'],r['max_start_version']),*result(r)])
    parts.append(tab(['新路上使用的检查点','此前学习秒数','启程时策略代数',*cols[1:]],data))
    parts.append('两个车速预测版本还复核了 2 秒和 6 秒之间的第 4 秒。重放只读第一条训练路线的前 20 个转移，检验 21 次当前动作与原始记录一致。同样的 4 秒另在陌生路线直接随机起步测试。热身路线和当前作业路线的成绩分别列出。')
    parts.append(tab(['4 秒检查点',*cols[1:]],[[NAMES[m]+' · 在另一条路学后冻结',*result(g[m,'refinement_confirmation','step20'])] for m in cores]+[[NAMES[m]+' · 在本条路学后冻结',*result(g[m,'cold','s04'])] for m in cores]))
    parts.append('### 各训练链的停止位置')
    data=[]
    for m in available:
        x=[r for r in chains if r['algorithm']==m]
        step=[int(r['physical_steps']) for r in x];upd=[int(r['updates']) for r in x];eps=[int(r['routes']) for r in x]
        stops={'three_stalled_validation_checkpoints':'验证连续三次无实质改善','two_passing_validations':'连续两次验证通过','audit_exposure_cap':'达到审计预算'}
        data.append([NAMES[m],limits(min(eps),max(eps)),limits(min(step),max(step)),
                     limits(min(upd),max(upd)),f'{min(step)/300:.1f}–{max(step)/300:.1f}',stops[x[0]['stop']]])
    parts.append(tab(['方法（三个随机种子）','每种子四 Ω 趟数','原生仿真交互步数','策略更新次数','模拟驾驶分钟数','停止原因'],data))
    parts.append('实际交互按每 0.2 秒一个新转移计费，检查点回放、验证、正式评分和内部模拟轨迹的数量均分别记录。验证在训练第 1、2、4、8 趟等位置进行，通过数和超出门槛的幅度共同决定是否继续。达到停止条件前仍在更新。[各随机种子的完整记录](scores/各随机种子训练记录.csv)')
    mem=read(OUT/'replication/memory/scores/末代继续学习.csv')
    parts.append('### 末代策略在换车后怎样利用旧数据')
    parts.append('取同一套随机起步后连续学习八趟的车速预测策略，保留全部已学系数、版本和累计交互。在第二批四条路线上，比较原始旧样本权重与把旧信息权重等比例降到相当于 30 拍的两种做法。降权时回归的系数与当前转向策略完全相同。两组使用同样的传感器和扰动条件。每对车从同一状态出发，第一笔新参数提交前的下发命令相同。此后各车只用自己实际产生的测量更新。')
    parts.append(tab(['旧样本权重与本车学习时长','完程','整趟达标','达标路线','全程 RMS（cm）','长弧 RMS（cm）','回带出口'],
         [[('保留原权重' if r['arm']=='as_trained' else '旧信息折合 30 拍')+'，'+('20 秒' if r['budget']=='s20' else '全程在线'),f"{r['complete']}/12",f"{r['accepted']}/12",f"{r['routes']}/4",cm(r['rms_cm']),cm(r['arc_cm']),f"{r['retained']}/24"] for r in mem]))
    parts.append('[旧数据权重复验设计](replication/memory/design.json) · [48 趟逐场成绩](replication/memory/scores/逐场.csv) · [公共前缀复核](replication/memory/verification.json)')
    parts+=['## 学的是什么','起步时转向策略系数随机，预测车辆响应所用的回归系数从零估计。原二次价值策略按实测的后轮角、横摆和割台侧向响应在线估计局部模型，再更新二次价值和转向增益。在限幅规划版本中，每 0.2 秒用本车学习到的模型评估一批候选转向序列，每个预测时刻同时限制指令角度（±32°）和变化速率（16°/s），根据未来横偏、航向偏差、横偏变化率和转角增量的总成本选取当前动作。']
    parts.append('车速预测版本进一步在线学习纵向车速的变化以及上一拍命令对转向响应的影响，将公共参考路径预瞄扩展至 5.6 秒，并对不同车速预测下的跟踪代价评分。缩短起步探索版本只在开发路线上选择最初激励的结束时刻和两次参数提交间隔。工程实现使用在线辨识和滚动优化，属于基于模型的强化学习和自适应预测控制相交的一类方法。没有使用已有 PPO 权重、MHE-MPC 动作标签或车辆真值进行学习。感知采用理想同步测量。结论覆盖本次仿真失配范围。多项改动组合后评估，未逐项分离车速预测、模型阶次和预瞄长度各自的贡献。[基于模型的强化学习与规划方法背景](https://arxiv.org/abs/1805.12114) · [在线辨识与约束规划](../../tests/continual_omega/ContinuingOmega.m) · [车速历史与更新](../../tests/continual_omega/forecast/ForecastOmega.m)')
    parts.append('### 在线学习的损失与控制器计算的价值')
    parts.append(r'每个新转移提供回归特征 $\phi_t$ 和相应的实测响应 $y_{t+1}$。以车速模型为例，响应量是相邻两拍的车速变化，特征含过去 5 秒内八个时刻的速度偏差。在线更新的充分统计量为')
    parts.append(r'$$G_{t+1}=\lambda G_t+w_t\phi_t\phi_t^\top,\qquad b_{t+1}=\lambda b_t+w_t\phi_t y_{t+1},\qquad \hat\theta=G_{t+1}^{-1}b_{t+1}.$$')
    parts.append(r'短探索版本每 5 个有效新转移提交一次参数，车速模型取 $\lambda=0.998,\ w_t=1$。图中每个速度损失是控制器先预测、下一拍实测后计算的平方误差 $(v_{t+1}-\hat v_{t+1\mid t})^2$，绘出最近 10 拍的平均值。')
    parts.append(r'以 $a$ 表示一串满足转角及转速约束的指令，$J_-(a),J_+(a)$ 表示两种车速预测下未来 28 拍的折扣代价。每拍惩罚横偏、航向误差、横偏变化率和转角命令增量，长弧给横偏更高权重，折扣因子为 0.985。控制器用候选序列搜索近似最小值，图中价值是实际选中序列 $a_t$ 的负预测代价。')
    parts.append(r'$$\widehat V_t=-\left[\tfrac14(J_-(a_t)+J_+(a_t))+\tfrac12\max\{J_-(a_t),J_+(a_t)\}\right].$$')
    parts.append('同一趟作业中，车辆会从直线驶入长弧，价值随所处状态变化。达标依据是独立复测的实际轨迹。下图来自第一条登记的确认路线和第一个种子。[标准探索逐拍数值](scores/逐拍速度预测误差与价值_forecast.csv) · [短探索逐拍数值](scores/逐拍速度预测误差与价值_boot.csv)')
    parts.append('![在线预测损失和滚动规划价值](figures/在线模型的实测预测损失与价值.png)')
    parts+=['## 实际轨迹与原始记录','图取登记的第一条确认路线和第一个随机种子。黑虚线是参考路径，纵向与横向绘图比例相同。两个掉头分别显示割台实际轨迹、有符号横偏、中间长圆弧和完整掉头出口。','![两次掉头割台轨迹与带符号误差](figures/双Ω割台轨迹与逐弯横向误差.png)']
    parts.append(f"复核覆盖 {v['runs']} 趟训练、验证及确认记录，其中 {v['incomplete']} 趟提前终止。控制器故障 {v['faults']} 次，回退 {v['fallbacks']} 次，四类转角约束超限合计 {v['violations']} 次。逐拍下发命令与原生执行器输入最大差 {v['max_plant_input_difference_rad']:.2g} rad。{v['identical_cold_prefixes']} 个限时对照的公共前缀通过同轨迹核验。仅从此前的速度和动作重算未来速度预测，最大数值差 {v['max_causal_speed_forecast_replay_difference_mps']:.2g} m/s。[逐项复核](verification.json) · [在线动作计算时间](scores/动作计算耗时.csv) · [基础原始记录](runs/) · [预测版本原始记录](forecast/runs/) · [起步探索版本原始记录](early_probe/runs/)")
    parts.append('## 总结')
    lines=[]
    for m in cores:
        live=g[m,'cold','online'];passing=[int(l[1:]) for l in labels if l!='online' and (m,'cold',l) in g and g[m,'cold',l]['passes_all_roads']=='True']
        if m=='boot':
            passing.extend(int(r['seconds']) for r in budgets if r['block']=='first' and r['road_majorities']==r['roads'])
        budget=(f'最短通过的已测本车学习预算为 {min(passing)} 秒') if passing else '本车限时学习各档尚未通过全部四条路线'
        lines.append(f"{NAMES[m]}从随机起步全程在线时，{live['accepted']}/12 趟整趟合格，{live['exits']}/24 个出口持续回带。{budget}。")
    parts.append('第一批路线的时间预算比较。'+''.join(lines))
    parts.append(f"从当前车随机起步，短探索学 6 秒已有 21/24 趟达标，学 20 秒达到 {short['passes']}/24，覆盖 {short['roads']}/8 条路线。全程持续更新时两种配置均达标 21/24。标准探索配置（起步探索 4 秒，每 2 秒更新）在连续更新下的长弧 RMS 平均 7.74 cm，短探索配置为 {live_short['arc']:.2f} cm。需要持续学习时优先保留标准探索配置，需要比较快速适应所需数据量时采用短探索配置。跨车辆时，降低旧数据权重改善了末次策略的适应效果，所测困难工况仍有失手。")
    (OUT/'结果报告.md').write_text('\n\n'.join(parts)+'\n')


if __name__=='__main__':publish()
