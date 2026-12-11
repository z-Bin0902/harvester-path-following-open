"""Prepare the final Chinese result report and the data-bound manuscript sections."""
import csv
import json
from collections import Counter
from statistics import median
from pathlib import Path
import h5py
import numpy as np
from score_final import ARMS, NAMES, OUT, ROOT, DEST, PAPER, inventory, series, table

def read_csv(name):
    with (OUT/(name+'.csv')).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def num(v,n=2):return f'{float(v):.{n}f}' if v is not None and v!='' else '—'
def load(f):return json.loads(f.read_text())
def md_table(head,rows):return '\n'.join(['| '+' | '.join(head)+' |','| '+' | '.join('---' for _ in head)+' |']+['| '+' | '.join(map(str,r))+' |' for r in rows])
def tex(s):return str(s).replace('%',r'\%').replace('_',r'\_').replace('&',r'\&').replace('#',r'\#')
def paragraph(s):return tex(s)
def cols(p,q):return '\\PFCScolumns{'+tex(p)+'}{'+tex(q)+'}\n'
def section(title,label):return '\\section{'+tex(title)+'}\\label{'+label+'}\n'
def sub(title):return '\\subsection{'+tex(title)+'}\n'
def block(fig,p,q,cap):
    ref='图~\\ref{fig:ft-'+fig+'}'
    p=tex(p).replace('〔图〕',ref)
    # Keep each pair of explanatory paragraphs with its plot at the printed size.
    widths=(.84,.84,.84,.84,.86,.90,.94,.84,.84,.84,.84,.97,.84,.91,.97,
            .86,.87,.89,.94,.91,.87,.89)
    width=widths[int(fig[3:5])-1]
    return ('\\PFCSwideblock{'+p+'}{'+tex(q)+'}{\\centering\n'
            +f'\\includegraphics[width={width:.2f}\\linewidth]{{定版三控制器_20261201/图件/'+fig+'.pdf}\n'
            +'\\caption{'+tex(cap)+'}\\label{fig:ft-'+fig+'}}\n\n')

def paired_plots(*items):
    def column(key,description,caption):
        label='fig:ft-'+key
        return ('图~\\ref{'+label+'}'+tex(description)+'\\par\\smallskip\n'
                +'\\noindent\\PFCSfigurebox{\\linewidth}{\\centering\n'
                +'\\includegraphics[width=\\linewidth]{定版三控制器_20261201/图件/'+key+'.pdf}\n'
                +'\\caption{'+tex(caption)+'}\\label{'+label+'}}')
    left,right=(column(*item) for item in items)
    return ('\\par\\addvspace{8pt}\\noindent\\begin{minipage}{\\textwidth}'
            +'\\PFCScolumns{'+left+'}{'+right+'}\\end{minipage}\\par\n')

class Results:
    def __init__(self):
        self.cases,self.members,self.loc=inventory()
        self.means={(r['group'],r['phase']):r for r in read_csv('paired_three')}
        self.pairs={(r['group'],r['phase'],r['arm'],r['other']):r for r in read_csv('paired_two')}
        self.status={(r['group'],r['arm']):r for r in read_csv('completion')}
        self.rec={(r['group'],r['arm']):r for r in read_csv('paired_exit_recovery')}
        self.ph={(r['id'],r['arm'],r['phase']):r for r in read_csv('phase_scores') if r['complete_window']=='True'}
        self.runs={(r['id'],r['arm']):r for r in read_csv('runs')}
        self.pulse=read_csv('pulse_pairs');self.mirrors=read_csv('mirror_pulse_residual');self.audit=load(OUT/'audit.json');self.native=load(OUT/'native_verification.json')
        self.fig={r['file']:r for r in read_csv('figure_index')}
        self.failures=read_csv('early_terminations')
        self.rate_events=self.command_exceptions()
    def command_exceptions(self):
        rows=[]
        for (case,arm),r in self.runs.items():
            if not r['violations'] or int(r['violations'])==0:continue
            f=self.loc[case][0]/'runs'/case/arm
            original=load(f/'result.json')['violations']
            assert original[1]==int(r['violations']) and sum(original)==original[1]
            tr=series(f);t=tr['t_s'];u=tr['delta_cmd_rad']
            rate=np.r_[u[0]/.2,np.diff(u)/np.diff(t)]
            where=np.flatnonzero(np.abs(rate)-np.deg2rad(16)>1e-9)
            assert len(where)==original[1]
            with h5py.File(f/'run.mat') as h:
                gate=h['r/logs/controller/values']
                for k in where:
                    terminal=bool(k==len(t)-1 and gate[4,k]<.5 and abs(u[k])<1e-9 and r['termination']=='REFERENCE_INVALID')
                    rows.append(dict(id=case,arm=arm,time_s=t[k],previous_deg=np.rad2deg(u[k-1]) if k else 0.,
                                     command_deg=np.rad2deg(u[k]),rate_deg_s=np.rad2deg(rate[k]),excess_deg_s=np.rad2deg(abs(rate[k]))-16.,
                                     valid_reference=bool(gate[4,k]>.5),terminal_reset=terminal,termination=r['termination']))
        table(OUT/'command_rate_exceptions.csv',rows)
        return rows
    def rate_description(self):
        ends=sum(z['terminal_reset'] for z in self.rate_events)
        normal=[z for z in self.rate_events if not z['terminal_reset']]
        assert all(z['valid_reference'] for z in normal) and max(z['excess_deg_s'] for z in normal)<1e-6
        return (f'原生评分共有 {len(self.rate_events)} 个转角命令变化率超限采样。其中 {ends} 个发生在参考投影失效的最后一拍，命令在该拍归零。其余 {len(normal)} 个发生在有效跟踪期间，'
                '最大超量小于 0.000001°/s。全部可核对的记录中，实际后轮角度与实际角速率均在限值内。')
    def triple(self,g,ph,n=2):
        r=self.means[g,ph];return '、'.join(num(r[a],n) for a in ARMS)
    def one(self,g,ph,a):return num(self.means[g,ph][a])
    def win(self,g,ph,ref):r=self.pairs[g,ph,'rl',ref];return r['wins']+'/'+r['n']
    def pair(self,g,ph,ref):r=self.pairs[g,ph,'rl',ref];return num(r['arm_cm'])+' 对 '+num(r['other_cm'])
    def retained(self,g,a):r=self.rec[g,a];return r['retained']+'/'+r['complete_exits']
    def group_retained(self,g):return '、'.join(self.retained(g,a) for a in ARMS)
    def high_geometry(self,phase,reference):
        groups={}
        for tag,case in self.members['omegaH'].items():
            if self.cases[case]['speed_mps']!=2:continue
            route=tag.split('v',1)[0]
            scores=groups.setdefault(route,[])
            if (case,'rl',phase) in self.ph and (case,reference,phase) in self.ph:
                scores.append(float(self.ph[case,'rl',phase]['cm'])-float(self.ph[case,reference,phase]['cm']))
        assert len(groups)==8
        return {route:(len(values),sum(values)/len(values) if values else None) for route,values in sorted(groups.items())}
    def route_wins(self,phase,reference):
        recorded=[delta for _,delta in self.high_geometry(phase,reference).values() if delta is not None]
        return f'{sum(d < -1e-6 for d in recorded)}/{len(recorded)}'
    def common_and_mhe_turns(self):
        group='omegaH/speed/2';common=self.means[group,'turn']
        pair=self.pairs[group,'turn','rl','mhe'];case=self.members['omegaH']['H02v4_W2_aligned']
        assert (case,'fixed','turn') not in self.ph and int(pair['n'])==int(common['n'])+1
        extra=[num(self.ph[case,a,'turn']['cm']) for a in ('rl','mhe')]
        return (f'在三者均完成掉头的 {common["n"]} 场中，RL 为 {num(common["rl"])} cm，MHE-MPC 为 {num(common["mhe"])} cm。'
                f'H02 路径的 3000 N 工况中 Fixed-MPC 提前终止，另两者完成掉头，误差分别为 {extra[0]} 和 {extra[1]} cm。'
                f'纳入这一场后，RL 与 MHE-MPC 在全部 {pair["n"]} 个可配对工况的均值为 {num(pair["arm_cm"])} 和 {num(pair["other_cm"])} cm。')
    def single(self,tag,ph,key='cm'):
        i=self.members['paper'][tag];return '、'.join(num(self.ph.get((i,a,ph),{}).get(key)) for a in ARMS)
    def count(self,g,field):return '、'.join(self.status[g,a][field] for a in ARMS)
    def paper_timing(self):
        runs=self.members['paper'].values()
        modules=[median(float(self.runs[i,a]['controller_p95_ms']) for i in runs) for a in ARMS]
        estimates=[float(self.runs[i,'mhe']['mhe_solve_time_p95_ms']) for i in runs]
        return '、'.join(num(v) for v in modules),num(median(estimates)),sum(v>200 for v in estimates),len(estimates)
    def traced_speed(self):
        key=self.members['omegaH']['H04v4_W2_aligned'];run=self.runs[key,'rl']
        if run.get('vx_p05') and run.get('vx_p95'):
            return f'该工况 RL 轨迹实际车速的第 5 和第 95 百分位分别为 {num(run["vx_p05"])} 和 {num(run["vx_p95"])} m/s。'
        return '该工况缺少可复核的 RL 车速轨迹。'
    def heldout_stops(self):
        by_key={i:label.removesuffix('_aligned') for label,i in self.members['omegaH'].items()}
        descriptions=[]
        causes={'ODE_SOLVER_NONCONVERGENCE':'车辆仿真求解器未收敛','REFERENCE_INVALID':'参考路径投影失效'}
        for z in self.failures:
            if z['id'] not in by_key or float(z['speed_mps'])!=2:continue
            name=by_key[z['id']].replace('_',' ')
            reason=causes.get(z['cause'],z['cause'])
            when=('在 '+num(z['reported_stop_s'],2)+' s ') if z.get('reported_stop_s') else ''
            descriptions.append(f'{name} 的 {NAMES[z["arm"]]} '+when+'因'+reason+'提前结束')
        return '。'.join(descriptions)+'。' if descriptions else '所有高速 H 路径均到达终点。'
    def pulse_pick(self,side,on,force,ey=-.3):
        return {r['arm']:r for r in self.pulse if r['side']==side and float(r['onset_s'])==on and float(r['force_n'])==force and float(r['initial_ey'])==ey}
    def pulse_str(self,rs,field,nd=2):return '、'.join(num(rs[a][field],nd) for a in ARMS)

def manuscript(r):
    a=r.audit;v=r.native;hi='omegaH/speed/2';n=a['unique_cases']
    out=[section('定版独立控制器与闭环试验方法','sec:standalone')]
    out.append(cols('三个控制器每 0.2 s 给出一次后轮转向命令。Fixed-MPC 使用固定车辆预测模型。MHE-MPC 由移动时域估计更新车辆状态、集总参数和获准更新的转向执行器参数，再求解 MPC。两者在起步时根据作业目标车速选择已冻结的配置。0.8、1.0、1.25 m/s 使用低速配置，2.0 m/s 使用高速配置。','独立 RL 采用第 15 轮 PPO 检查点，四档速度及车速波动期间共用同一组权重。它从实测量和参考路径独立给出转向增量。第 V 节的 10 月融合沿用当时的三点预瞄策略；本节及后续三控制器试验使用定版的十三点策略。'.replace('；','。')))
    out.append(sub('十三点预瞄的独立转向策略'))
    out.append(cols('策略的前九个输入依次为横向误差、航向误差、实测纵向速度、侧向速度、横摆角速度、实际轮角、当前位置的曲率、上一拍命令和实测轮角差分速率。另外 13 个输入是未来 0.2 至 2.6 s 的参考曲率，按实测纵向车速换算成预瞄距离。','镜像策略使用共享参数的两层网络，每层 64 个 ReLU 单元。各支路先经双曲正切得到有界输出，再对原观测与镜像观测的输出作半差。镜像时纵向车速保留符号，其余 21 项反号。网络输出乘以每拍最大增量 3.2°，与上一拍命令相加并限制在 ±32°。实际轮角限值为 ±33°，命令与实际轮角的速率上限均为 16°/s。'))
    out.append(r'''\begin{equation}
\begin{aligned}
a_k&=\tfrac{1}{2}\{f_{\phi}(o_k)-f_{\phi}(So_k)\},\\
o_{k,j+9}&=\kappa\!\left(\clip_{[0,L]}\{s_k+\max(v_{x,k},0)\,0.2j\}\right)/\kappa_0,\quad j=1,\ldots,13 .
\end{aligned}
\label{eq:final-rl}
\end{equation}
''')
    out.append(cols('最终权重从低中速策略继续作闭环回报搜索和 PPO 优化。本轮使用 306 条搜索候选自主轨迹和 120 条 PPO 自主轨迹。三个独立选模几何用于比较检查点，随后在另八条 H 路径上检验。训练沿革中包含早期教师模仿，本轮新增模仿更新为零。','本次重新运行冻结的三个控制器。论文主矩阵使用半径 5.8 m 的左右 90° 单弯、S 弯和两次 180° 地头转弯组成的双 Ω。四档车速分别覆盖空载、增加 2300 kg 载荷与软胎三种条件。软胎侧偏刚度为标定车的 85.45%。'))
    out.append(paired_plots(
        ('fig37_policy_training','给出生成定版权重的自主训练记录。搜索轮次内，同一批场景以起点代价为 1。PPO 的代理目标增益取自各轮实际更新。','11 月 30 日已有训练记录。上图方块为各轮保留候选，下图为 20 次 PPO 更新。'),
        ('fig38_policy_choice','给出独立开发路径上的换向和出弯表现。选模同时检查低中速精度、高速出弯和四次换向，最终采用第 15 轮。','三条选模路径共 36 个工况。点线标出定版权重。下图对三个低中速档等权统计。')))
    out.append(sub('工况、分段与配对'))
    out.append(cols(f'全部 {n} 个整条路径工况来自已登记的独立闭环对照。除论文主矩阵外，纳入镜像起点、大初始偏差、物理侧或控制器侧参数偏差、时变载荷、侧向力和双 Ω 车速波动。路径、车速、初态、种子、车辆与外力设置以及控制器先验均相同的重复登记共用同一条新记录。原单弯几何按农业作业要求统一为 90°。','空载车辆质量为 7800 kg。在 H 路径的参数匹配试验中，车辆和 MPC 转向模型均取固有频率 2.217 rad/s、阻尼比 0.565。论文主矩阵的标定车辆则取 2.671 rad/s 和 0.503，两套 MPC 保留其冻结的执行器先验。两种试验条件分别统计。'))
    pathcounts=Counter(c['path'] for c in r.cases.values())
    speeds=Counter(c['speed_mps'] for c in r.cases.values())
    extra=sorted(set(speeds)-{.8,1,1.25,2})
    out.append(cols(f'按独立场景计，直线、左 90° 弯、右 90° 弯、S 弯和双 Ω 分别为 {pathcounts["straight"]}、{pathcounts["turn_left"]}、{pathcounts["turn_right"]}、{pathcounts["s_bend"]}、{pathcounts["compound_omega"]} 个。',f'主矩阵和双 Ω 的四档以外，历史留出弯道含 {sum(speeds[s] for s in extra)} 个中间车速工况，目标速度为 '+ '、'.join(f'{s:g}' for s in extra)+' m/s。这些工况采用同一 RL 权重，两套 MPC 采用低速配置。'))
    out.append(cols('在真实割台点上计算有符号横向误差，控制输入来自同步传感器。上线为起步后首 6 s。转弯由真实投影里程穿越几何边界确定。出弯从进入后续直线的首个采样开始计 30 拍，中间直线过短或日志提前结束时，记录该出口的有效范围。其余直线计作稳定直线。','各场先按本阶段全部样本计算横向误差 RMS，再对同组工况等权平均。三方对照只使用三者都完整经过该阶段的工况。两两优势、完整到达、控制回退与约束超限分别计数。出弯持续回带要求进入 ±5 cm 后直到 6 s 窗末持续在带内，并保留至少 1 s 的采样证据。'))
    out.append(section('定版控制器的跟踪精度与车辆响应','sec:tracking-current'))
    out.append(sub('典型轨迹与分阶段精度'))
    out.append(paired_plots(
        ('fig23_path_curvature','按参考路径里程显示弯曲方向和转弯边界。双 Ω 在每次掉头中经历两次曲率换向。','两条 90° 单弯、S 弯及双 Ω 的分段曲率。正值为左转。'),
        ('fig24_heading','标出上述四条路径上的有符号航向误差。航向瞬态与随后割台位置的偏离分别用角度和距离描述。','软胎、2.0 m/s，灰色标出转弯区间。')))
    out.append(block('fig01_tracks','〔图〕给出软胎、高速状态下割台参考点的地面轨迹。左右单弯采用相同半径和弧长，S 弯含两段相反的圆弧。双 Ω 在三行相邻作业行间依次完成两次 180° 掉头。','轨迹落在接近的地面位置时，整图尺度难以显示厘米量级的差别。随后按投影里程给出同一批轨迹的有符号误差，再按路段计算 RMS。','四条路径的参考线与三控制器割台轨迹。软胎，目标速度 2.0 m/s，坐标轴等比例。'))
    out.append(block('fig02_lateral','〔图〕将上述四条轨迹换算为有符号横向误差。所有控制器从横偏 −30 cm、航向偏差 +5° 起步。',f'以软胎高速 S 弯为例，Fixed-MPC、MHE-MPC、RL 的完整弯段横向 RMS 依次为 {r.single("P1B_p3v4","turn")} cm。双 Ω 两次完整掉头对应为 {r.single("P1B_p4v4","turn")} cm。','与前图相同的四组工况。灰色区域为转弯，误差正负按参考路径左法向定义。'))
    out.append(block('fig03_paper_phases',f'〔图〕将论文主矩阵的 48 个工况按速度与阶段整理。三者上线 RMS 依次为 {r.triple("paper","initial")} cm，稳定直线为 {r.triple("paper","straight")} cm。',f'转弯和出弯后的三方均值分别为 {r.triple("paper","turn")} cm 和 {r.triple("paper","exit")} cm。起步误差为所有控制器共有，全程均值会把这段暂态与后续动作合在一起。','每个速度最多 12 个配对工况。点下括号为三个控制器均有完整阶段的工况数。下文三方数值依 Fixed-MPC、MHE-MPC、RL 的次序报告。'))
    out.append(cols(f'单独取左右 90° 弯，每个方向各有 12 个工况。在相同的起步横偏和航向偏差下，三者左弯 RMS 为 {r.triple("paper/path/turn_left","turn")} cm，右弯为 {r.triple("paper/path/turn_right","turn")} cm。',f'每次弯后 6 s 内，三个控制器的左侧 RMS 为 {r.triple("paper/path/turn_left","exit")} cm，右侧为 {r.triple("paper/path/turn_right","exit")} cm。严格镜像初值作为另一项试验单独分析。'))
    out.append(block('fig04_load_tire','〔图〕做同控制器、同路径、同车速的配对相减。零线上方表示相对该控制器自身空载工况的误差增加。',f'四档车速合并，空载转弯 RMS 为 {r.triple("paper/K0","turn")} cm，满载为 {r.triple("paper/P2","turn")} cm，软胎为 {r.triple("paper/P1B","turn")} cm。','增加 2300 kg 载荷或将轮胎侧偏刚度从标定值降低至 85.45% 后，转弯和出弯 RMS 的变化。横轴括号为成对路径数。'))
    out.append(block('fig05_steering','〔图〕把同一双 Ω 中发出的后轮转角命令、车辆实际轮角及横摆角速度对齐到路径里程。换向处命令的变化需经过二阶执行器和物理速率限制后才反映在车身响应上。',f'这条软胎高速轨迹中，命令与实测后轮角之差的 RMS 依次为 '+ '、'.join(num(r.runs[r.members['paper']['P1B_p4v4'],a]['cmd_wheel_rms_deg']) for a in ARMS)+'°。该量与割台横向误差评价不同环节。','软胎、2.0 m/s 双 Ω。三图的灰色区域均按转弯里程定义。'))
    out.append(paired_plots(
        ('fig25_s_entry','将每个控制器穿越 S 弯圆弧起点的时刻对齐。第一、第二段圆弧的方向相反，可以直接观察误差在入弯前后的符号和幅值。','软胎、2.0 m/s。零时刻为各控制器进入相应圆弧的第一拍。'),
        ('fig26_s_exit','从穿越同两段圆弧终点的第一拍起跟踪 6 s。绿色区域对应割台误差在 ±5 cm 以内。','与左图相同的 S 弯轨迹。每个出口有 30 个 0.2 s 采样。')))
    out.append(paired_plots(
        ('fig27_rates','将每 0.2 s 的命令差除以实际采样间隔，再与同一控制拍的后轮实际角速率分别对照限值。','软胎、2.0 m/s 双 Ω。虚线为 ±16°/s。'),
        ('fig28_sideslip','用车体纵横向速度计算侧偏角，并与同一拍的横摆角速度配对。每个控制器分别画出两次掉头的轨迹。','软胎、2.0 m/s 双 Ω。车身侧偏角按 atan2（横向速度，纵向速度）计算。')))
    out.append(paired_plots(
        ('fig29_tires','按车轴合计左右轮的侧向力，并取该轴两轮有效侧偏角的算术平均。每个点对应一次转弯中的控制采样。','软胎、2.0 m/s 双 Ω。前后轴的力均为轮胎坐标系中的侧向分量之和。'),
        ('fig31_activity','将各场弯段 RMS 与平均绝对命令变化率配对。每个标记代表一个控制器在一个工况上的表现，命令变化只在相邻两拍均处于弯内时计算。','论文 48 场、每个控制器 48 个标记。横轴单位为 °/s。')))
    out.append(paired_plots(
        ('fig30_tails','对每场完整弯段的绝对横偏取第 95 百分位与最大值，再在 48 场间给出累计分布。可据此识别平均 RMS 之外的较大瞬时偏差。','实线为单场第 95 百分位，虚线为单场绝对峰值。'),
        ('fig36_case_heatmap','逐场给出 RL 减去两套 MPC 的完整弯段 RMS。负值表示该工况下 RL 横偏更小，色标在两组比较间一致。','每种路径内部的四列从左至右为 0.8、1.0、1.25、2.0 m/s。')))
    out.append(sub('初始偏差、镜像转弯与车辆失配'))
    out.append(block('fig06_mirror','〔图〕保持半径 5.8 m、车速 1.0 m/s，为每个左弯起点配上横偏与航向均反号的右弯起点。这样可以检查车辆进入圆弧前的起步状态对两侧结果的影响。','图中每列横轴标注实际初始误差。等幅的初始横偏配上朝向路径或背离路径的车头，车辆在直线上需要完成的纠偏动作不同。','五对严格镜像初始姿态。两个面板使用相同纵轴，逐工况显示单段圆弧横向 RMS。'))
    out.append(block('fig07_initial','〔图〕单独改变起步横偏和航向，覆盖 −30、−60 cm 以及正负方向的航向偏差。左右 90° 弯以 1.0 m/s 运行，双 Ω 以 2.0 m/s 运行。',f'18 个工况的三个控制器上线均值为 {r.triple("initial","initial")} cm，完整转弯均值为 {r.triple("initial","turn")} cm。图中保留每个起点的结果。','上线首 6 s 与随后几何转弯的横向 RMS。每个标记对应指定的横偏和航向组合。'))
    out.append(block('fig08_physical','〔图〕在同样的 24 组左右 90° 弯上改变车辆。单因素包括载荷增加 2300 kg、轮胎侧偏刚度缩小，以及执行器固有频率由 2.671 降为 1.5 rad/s、阻尼比由 0.503 增至 0.9。两套 MPC 的先验保持标定值。',f'三项叠加工况的转弯 RMS 依次为 {r.triple("quarter120/combined","turn")} cm。单独改变执行器时为 {r.triple("quarter120/steer","turn")} cm。提前结束的运行保留在完成率统计中。','车辆侧五种条件，每种 24 个工况。括号为共同完成相应阶段的工况数。'))
    out.append(block('fig09_predictor','〔图〕固定真实车辆，只改变 MPC 使用的轮胎刚度、执行器参数或预测转角零位。该对照检验预测模型失配时的响应。RL 读取相同实测量与公开参考路径。',f'组合偏差 K4 下的转弯 RMS 为 {r.triple("predictor/K4","turn")} cm。相同真实车辆、相同初值的 64 对 RL 重跑中，横向误差序列最大差为 {v["predictor_only_rl_max_ey_m"]:.2g} m。','四条路径、四档车速。K1 缩放模型侧偏刚度，K2 改变预测执行器动态，K3 引入 1.5° 的模型零位偏差，K4 叠加三项。'))
    out.append(block('fig10_dynamic_load','〔图〕将恒定 1200 kg 附加载荷与从 1200 kg 开始递增的载荷区分。递增加载速率为作业目标车速的七倍，单位为 kg/s，最大载荷为 2300 kg。组合工况再施加一正一负的侧向力。',f'仅载荷递增时，三者转弯 RMS 为 {r.triple("unified/ramp","turn")} cm。叠加侧向力后为 {r.triple("unified/ramp_force","turn")} cm。每种条件共享相同的起点、路径和目标车速。','五条路径、三档速度、四种车辆条件。纯直线工况只参与上线与直线统计。'))
    out.append(section('双 Ω 换向、出弯恢复与抗扰表现','sec:final-omega'))
    out.append(sub('参数匹配的四档作业车速'))
    out.append(block('fig11_omega_speed','〔图〕使用定版前独立留出的八条 H 路径。每条路径在四档目标车速和三种纵向力幅值下重跑，载荷为零，车辆转向参数与 MPC 先验相同。',f'2.0 m/s 工况三方共同比较时，两个完整掉头的横向 RMS 为 {r.triple(hi,"turn")} cm，两个出弯后各 6 s 的合并 RMS 为 {r.triple(hi,"exit")} cm。','标定参数匹配的 H 路径。每档速度 24 个工况，纵向力幅值为 0、1500 或 3000 N。'))
    out.append(block('fig12_switches','〔图〕以参考曲率从一个符号连续变为另一个符号的四段里程分别计分。每个面板使用同一目标车速、同一组路径和同一纵向力幅值。',f'高速四次换向合并后，三方共同样本的横向 RMS 为 {r.triple(hi,"switch")} cm。RL 在与 Fixed-MPC 配对时有 {r.win(hi,"switch","fixed")} 场误差更小，与 MHE-MPC 配对时为 {r.win(hi,"switch","mhe")} 场。','H 路径，2.0 m/s。横轴括号为该次换向的三方共同样本数，最大为 8。'))
    out.append(block('fig13_omega_parts','〔图〕在完全相同的 H 路径上分开考察四次换向、两个中间长圆弧、两个完整掉头与两次出弯。完整掉头包含短换向区，也包含保持曲率的较长路段。',f'2.0 m/s 时，RL 与 Fixed-MPC 成对的完整掉头 RMS 为 {r.pair(hi,"turn","fixed")} cm，RL 更准 {r.win(hi,"turn","fixed")} 场。与 MHE-MPC 对应为 {r.pair(hi,"turn","mhe")} cm，RL 更准 {r.win(hi,"turn","mhe")} 场。','相同阶段内先按单场计算 RMS，再对共同完成阶段的场景等权平均。'))
    pairtable=[]
    for ph,cn in [('switch','四次换向'),('middle','中间长圆弧'),('turn','完整掉头'),('exit','出弯后 6 s')]:
        for ref in ('fixed','mhe'):
            z=r.pairs[hi,ph,'rl',ref]
            pairtable.append(' & '.join([cn,NAMES[ref],z['n'],num(z['arm_cm']),num(z['other_cm']),num(z['change_cm']),z['wins']])+r' \\')
    out.append(r'''\PFCSwideblock{表~\ref{tab:independent-pairs} 逐项给出高速双 $\Omega$ 中 RL 分别对两套 MPC 的成绩。每种比较要求该对控制器共同完成相应阶段。}{每个工况各计一次。差值为 RL 减去比较对象的平均横向 RMS，负值表示 RL 更准。}{\PFCSasTable\centering
\caption{参数匹配的 2.0 m/s 双 $\Omega$ 留出工况。误差及差值的单位均为 cm。}\label{tab:independent-pairs}
\small\begin{tabular*}{0.96\linewidth}{@{\extracolsep{\fill}}llrrrrr@{}}
\toprule 阶段 & 对照 & 配对工况 & RL & 对照误差 & 差值 & RL 更准场数 \\ \midrule
'''+ '\n'.join(pairtable) +r'''
\bottomrule\end{tabular*}}
''')
    out.append(cols('每条 H 路径在三档纵向力下重复使用同一几何。把每条路径中两控制器均完成的强度档先作配对差，再取均值，可检查结果在不同地头几何上的一致性。',f'完整掉头中，RL 的平均误差在 {r.route_wins("turn","fixed")} 条可配对路径上低于 Fixed-MPC，在 {r.route_wins("turn","mhe")} 条上低于 MHE-MPC。只取四次换向，相应为 {r.route_wins("switch","fixed")} 和 {r.route_wins("switch","mhe")} 条。'))
    other='omegaG/speed/2'
    out.append(cols(f'另外六条 G 路径在转向参数匹配、纵向扰动力为零时各取四档速度。单取 2.0 m/s，三者完整掉头 RMS 为 {r.triple(other,"turn")} cm，中间长圆弧为 {r.triple(other,"middle")} cm。',f'同六条路径的四次换向 RMS 为 {r.triple(other,"switch")} cm，出弯为 {r.triple(other,"exit")} cm。RL 在中间长圆弧积累的误差更小，换向瞬间两套 MPC 跟踪更准。'))
    out.append(block('fig14_recovery','〔图〕比较两批双 Ω 路径上出弯后能持续回到 ±5 cm 的比例。保持一秒需要至少六个相隔 0.2 s 的连续采样，且此后直到窗末均留在带内。',f'H 路径最高速度下，三个控制器的确认次数依次为 {r.group_retained(hi)}。此处按每次出口计数，每条完整路径有两次出口。','H 和 N 各含八种几何，三档纵向力。分母为三方共有的完整 6 s 出口。'))
    out.append(block('fig15_deltas','〔图〕对每个高速工况计算同阶段的 RL 横向 RMS 减去比较对象的横向 RMS。曲线在零左侧的部分对应 RL 跟踪更准的工况。',f'与 MHE-MPC 配对时，RL 在完整掉头的 {r.win(hi,"turn","mhe")} 场及出弯的 {r.win(hi,"exit","mhe")} 场误差更小。换向、整段掉头、出弯使用各自的有效分母。','H 路径 2.0 m/s，按控制器两两配对。横轴为单工况横向 RMS 的有符号差。'))
    out.append(cols(r.heldout_stops(),'丢失原生轨迹的运行计入完成率分母。已保存部分轨迹的运行可以进入其完整经过的阶段。配对工况数因此随比较对象与评分路段而变化。'))
    out.append(cols(r.common_and_mhe_turns(),'同一场内，完整掉头、出弯窗口内的平均误差、持续回到 ±5 cm 的比例各有物理含义。对比两种控制器时保留其全部共同完成的场景，并单列第三种控制器提前结束的情况。'))
    out.append(block('fig16_wave','〔图〕给出同一外加纵向力造成的车速波动、误差和转向响应。目标车速设为 2.0 m/s。'+r.traced_speed(), 'RL 将实测车速用于查取 13 个预瞄曲率和计算动作。实际车速经过目标值时仍使用同一套权重。两个 MPC 在该条轨迹中始终采用起步时选定的高速配置。','H04 路径，纵向力幅值为 3000 N，波形包含 16 s 和 5 s 两个周期。'))
    out.append(sub('侧向力施加与撤除'))
    pulse=r.pulse_pick('turn_right',8,-1000)
    out.append(block('fig17_force','〔图〕在左右 90° 弯施加 ±1000 N 的单个侧向脉冲，同一方向的有扰轨迹与无扰轨迹使用相同初态与随机种子。新增偏差是两条轨迹在同一时刻的横向误差之差。',f'在右弯前直线施加 −1000 N 时，三个控制器的新增偏差峰值为 {r.pulse_str(pulse,"increment_peak_cm")} cm。撤力后持续回到 ±5 cm 的时间为 {r.pulse_str(pulse,"held_5cm_s",1)} s，未确认者在图中以叉号标记。','脉冲持续 2 s。左列统计施力至撤力后 8 s 的新增偏差峰值，右列统计撤力后回带并保持到窗末的用时。'))
    out.append(block('fig18_force_trace','〔图〕展开直线施力后驶入右弯的轨迹。时间从起步开始计，8 s 时开始施力，10 s 时撤力。下图逐拍扣除同控制器无扰轨迹的误差。',f'若将比较窗延长至双方共同记录的末端，新增偏差峰值依次为 {r.pulse_str(pulse,"full_post_onset_increment_cm")} cm。这一数值同时包含外力消失后进入后续弯道的影响。','右 90° 弯，1.0 m/s，初始横偏 −30 cm、航向 +5°。黄色为受力时段，浅绿色为 ±5 cm 误差带。'))
    out.append(block('fig22_force_mirror','〔图〕同时反转弯道方向、初始横偏、初始航向和外力方向，形成两对镜像试验。每个受扰工况各有同侧同初值的无扰轨迹。','绝对峰值包含该控制器即使无外力也会存在的弯道误差。与无扰轨迹相减后的峰值单独度量外力引入的附加偏离。','1.0 m/s，21 s 起施力。左弯初值为 −30 cm、+5°，右弯为 +30 cm、−5°。每对施加相反方向的 1000 N 侧向力。'))
    mirr=max(float(z['max_mirrored_ey_difference_cm']) for z in r.mirrors)
    out.append(cols(f'在左弯施加 −1000 N 时，三个控制器的绝对峰值依次为 {r.pulse_str(r.pulse_pick("turn_left",21,-1000),"peak_cm")} cm，右弯施加 +1000 N 且初态镜像时为 {r.pulse_str(r.pulse_pick("turn_right",21,1000,.3),"peak_cm")} cm。',f'两对镜像试验中，各控制器左右轨迹反号之后，全部共同采样时刻的最大横偏差为 {mirr:.5f} cm。这组仿真复现了左右响应对称性，同时保留了各控制器不同的受扰绝对峰值。'))
    out.append(section('运行完成情况、估计与计算耗时','sec:solver'))
    out.append(block('fig19_completion',f'〔图〕统计原生闭环的终止与控制回退。每个控制器各运行 {n} 次，到达终点的次数依次为 {r.count("all","complete")}。三者出现回退的有日志运行数依次为 {r.count("all","fallback_runs")}。',f'可复核的原生轨迹共 {a["usable_logs"]} 条。无轨迹的运行计入未完成分母。三者记录到转向约束违反的运行数为 {r.count("all","constraint_runs")}。下排在双 Ω 中并列显示到达终点与完成掉头时的误差。','上排各试验组可能共用工况。下排的载荷、轮胎和转向设定依次为参数匹配、标定车、中等变化和最大变化。左图每组 12 场，右图括号为三者均完成整个掉头的工况数。'))
    out.append(cols(f'在另一组固定几何的双 Ω 中，三条路径各取四档目标车速。模型与车辆转向参数匹配时，三种控制器到达终点的工况数为 {r.count("omega48/aligned","complete")}，分母各为 12。',f'将载荷增加 2300 kg、轮胎刚度缩小到标定值的 85.45%，同时将执行器改为 1.5 rad/s、阻尼比 0.9 后，到达终点的次数变为 {r.count("omega48/severe","complete")}。这组多因素结果刻画了整条掉头的可完成性。'))
    hard='quarter36/combined'
    out.append(cols(f'到达终点并且全程无控制故障、回退或已计超限的工况数，依次为 {r.count("all","safe")}，分母各为 {n}。MHE-MPC 到达终点的次数最多，RL 满足全部运行条件的次数最多。',r.rate_description()))
    out.append(cols(f'以 0.94 和 1.16 m/s 驶入左右 90° 弯时，另有 12 组几何和起点采用同样三项车辆变化。到达终点的次数依次为 {r.count(hard,"complete")}，各自分母为 12。',f'三种控制器共同经过完整转弯的 {r.means[hard,"turn"]["n"]} 场中，弯段 RMS 为 {r.triple(hard,"turn")} cm。在共有的 {r.means[hard,"exit"]["n"]} 个完整出口，6 s 横向 RMS 为 {r.triple(hard,"exit")} cm。'))
    timing,estimator,slow_n,tot=r.paper_timing()
    out.append(block('fig20_computing',f'〔图〕比较每条轨迹控制模块耗时的第 95 百分位。48 场中这些分位数的中位值依次为 {timing} ms，MHE 的状态估计单独计时，其中位值为 {estimator} ms。',f'MHE 估计模块在 {slow_n}/{tot} 场的第 95 百分位超过 200 ms 控制周期。数据来自同一台并行执行仿真的主机，部署硬件的端到端耗时仍需单独测量。','控制器模块与估计模块分别计时。左图给出各轨迹计时的第 95 百分位，右图给出各轨迹的最大值。纵轴采用对数尺度。'))
    out.append(block('fig21_mhe','〔图〕比较空载、满载和软胎时 MHE 的四个集总参数，从有效估计开始按各自名义初值归一化。横轴用同一几何路径的投影里程对齐。','四个量各自包含侧偏刚度、质量、轴距位置或横摆惯量的组合。估计曲线描述控制模型在运行中的更新，单条估计曲线无法唯一识别对应的车辆物理参数。','2.0 m/s 双 Ω 的 MHE-MPC 记录。仅显示估计器标记有效的样本。'))
    out.append(paired_plots(
        ('fig32_constraints','将主矩阵每一拍的轮角与速率和各自上限比较，并给出接近限值的采样比例。命令在相邻拍之间差分，故每场从第二拍开始统计。','角度距上限 0.05° 以内或速率距上限 0.05°/s 以内即计数。命令角、实际轮角限值分别为 32°、33°。'),
        ('fig33_mhe_states','将 MHE 有效发布的横向速度与横摆角速度减去同一时刻的整车仿真真值。正残差表示该拍估计值高于真值。','软胎、2.0 m/s 双 Ω。真值仅用于运行后的评估。')))
    out.append(paired_plots(
        ('fig34_actuator_id','将转向执行器的在线参数估计与预测模型先验和仿真车辆设定放在同一里程轴上。点表示本拍接受了一次辨识更新。','软胎、2.0 m/s 双 Ω。固有频率与阻尼比分别绘制，首个有效发布以点标记。'),
        ('fig35_mhe_cost','将 MHE 的到达代价、测量代价和过程代价分开显示。三项按采样逐一与日志中的总目标核对。','与左图相同的 MHE-MPC 记录。纵轴取对数，零值留空。')))
    return '\n'.join(out)

def report(r):
    a=r.audit;v=r.native;hi='omegaH/speed/2';n=a['unique_cases']
    text=['# 三个定版控制器的全场景闭环复验',f'独立控制器为 Fixed-MPC、MHE-MPC 和十三点预瞄共享权重的 RL（PPO 第 15 轮）。本次从头运行 {n} 个整条路径试验工况，三个控制器各 {n} 次，共 {a["runs"]:,} 次 MATLAB/Simulink 整车闭环。另有 6 条接线复核轨迹，单独存放。']
    text+=['## 总结',f'- 到达终点的次数依次为 {r.count("all","complete")}，各自分母均为 {n}。三者发生回退的有日志运行数依次为 {r.count("all","fallback_runs")}。',
           f'- 在论文 48 个工况中，Fixed-MPC、MHE-MPC、RL 的完整转弯横向 RMS 为 **{r.triple("paper","turn")} cm**。上线为 {r.triple("paper","initial")} cm，稳定直线为 {r.triple("paper","straight")} cm，出弯后 6 s 为 {r.triple("paper","exit")} cm。',
           f'- 参数匹配的 2.0 m/s 双 Ω 上，RL 与 Fixed-MPC 配对的完整掉头为 **{r.pair(hi,"turn","fixed")} cm**，RL 更准 {r.win(hi,"turn","fixed")} 场。与 MHE-MPC 为 **{r.pair(hi,"turn","mhe")} cm**，RL 更准 {r.win(hi,"turn","mhe")} 场。四次换向的三方共同样本为 {r.triple(hi,"switch")} cm。',
           f'- 同批高速出弯，三者能在 ±5 cm 内持续至少 1 s 并保持至窗末的次数为 {r.group_retained(hi)}。低速、换向瞬间、整段掉头和出口的排序应分别引用。',
           '## 场景与评分','路径几何、目标车速、起点、种子、车辆参数、载荷、外力与控制器先验全部相同的重复登记按一个工况计数。只改变 MPC 先验的试验各自保留，RL 也各自重跑。已退役的 60° 和 120° 单弯重建为 90°。两个相反方向的 180° 地头掉头构成双 Ω。其余场景覆盖直线、单弯和 S 弯，含大初偏、轮胎和执行器变化、恒定及递增载荷、纵向车速波动与 ±1000 N 侧向力。训练回合、选模回合、强制回放、开环辨识和含另一个策略的 10 月融合各自有不同实验问题。此次集合用于冻结三套独立控制器的仿真复验。']
    suites=[('paper','论文四路径、四速度、三种车况'),('predictor','预测器的刚度、执行器、零偏和组合偏差'),('unified','五类路径的空载、1200 kg、载荷递增及递增加外力'),('initial','放大初始横偏与航向误差'),('mirror90','左右 90° 镜像起点及独立几何'),('pulse','左右相同起步，分阶段开关侧向力'),('mirror_pulse','镜像起步、镜像外力'),('quarter120','90° 四种物理失配及标定车'),('quarter36','另批 90° 独立几何和起点'),('omega48','三条双 Ω 的四种车况'),('omegaG','六条匹配双 Ω 的四档速度'),('omegaN','八条双 Ω × 四速 × 三种速度波动'),('omegaH','定版前留出的另八条双 Ω × 四速 × 三种波动'),('hold12','早期 12 个独立整车测试条件'),('hold48','早期 48 个独立整车测试条件'),('rf_hold','早期留出起点'),('dense90','预瞄比较使用的独立 90° 几何'),('straight','1.0 m/s 的单独直线基准'),('omegaC1','基准双 Ω 四档车速，亦包含于较早的对照'),('waveN','原车速波动研究使用的 66 个登记条件'),('scheduleN','原分速选权重研究的 32 个登记条件') ]
    text.append(md_table(['场景组','组内工况','内容'],[(s,len(set(r.members[s].values())),label) for s,label in suites]))
    path_counts=Counter(c['path'] for c in r.cases.values())
    speed_counts=Counter(c['speed_mps'] for c in r.cases.values())
    text.append(md_table(['路径','去重工况数'],[(name,path_counts[key]) for key,name in [('straight','直线'),('turn_left','左 90°'),('turn_right','右 90°'),('s_bend','S 弯'),('compound_omega','双 Ω')]]))
    text.append('目标车速与工况数为 '+ '、'.join(f'{speed:g} m/s（{speed_counts[speed]}）' for speed in sorted(speed_counts))+'。主矩阵和双 Ω 使用四档作业车速，另外六档来自留出的单弯试验。')
    text.append('不同试验组可以包含同一个已登记工况，分组的工况数不能直接相加。以运行目录和场景索引中的唯一 ID 追溯原始数据。登记中的条件均使用理想同步传感器和同一 18 状态车辆仿真。H 系列 96 个工况在最终策略选模时留出，此次以同一组条件验证可复现性。原 0.1 s 版本的传感器延迟单控制器重放已随版本退役，[采样周期迁移记录](../../docs/THEORY_GATES.md)。实车与硬件在环仍待验证。')
    text.append(f'对全部 {v["unrounded_wave_cases"]} 个非零纵向波动工况，从原协议读取双精度初相位。最初以 12 位小数序列化相位的 {v["preliminary_rounded_runs"]} 条初跑已单独留档，只计入精度核查。另册逐场图、逐场成绩和正文全部采用原文件完整精度对应的重跑。[波形登记](wave_exact/protocol.json) · [初跑精度核对](wave_exact/precision_comparison.csv)。')
    text+=['上线取起步后的前 6 s。稳定直线扣除上线、几何转弯和出弯窗。每次出弯从首个直线采样开始取 30 拍，优先保留下一弯的转弯归属。短直线或提前终止导致窗长不足时，以未完整标记。RMS 先逐场逐阶段计算，再对同场样本等权平均。所有误差均为真实割台跟踪点的离线横向偏差。','## 完成情况']
    text.append(md_table(['控制器','要求运行','有原生轨迹','到达终点','完成且无故障、回退或超限','有回退','有超限'],[[NAMES[h]]+[r.status['all',h][k] for k in ('planned','known','complete','safe','fallback_runs','constraint_runs')] for h in ARMS]))
    text.append(r.rate_description()+'[逐拍命令及终止状态](command_rate_exceptions.csv)')
    tm,est,late,total=r.paper_timing()
    text.append(f'论文 48 工况中，先逐条计算控制模块的 95% 分位耗时，再对工况取中位数，Fixed-MPC、MHE-MPC 的控制模块及 RL 分别为 {tm} ms。MHE 的估计模块单列为 {est} ms，有 {late}/{total} 场的该分位超过 200 ms 采样周期。该统计反映本次仿真主机负载，不能替代实时硬件计时。')
    if v['terminations_by_cause']:text.append('提前终止按原生原因统计如下。\n\n'+md_table(['原因','运行数'],v['terminations_by_cause'].items()))
    text+=['## 论文主矩阵与车辆失配','下表各项为同场横向 RMS，单位 cm。括号单列三者都完整经过相应阶段的样本数。']
    rows=[]
    for g,gt in [('paper','三车况合计'),('paper/K0','空载标定车'),('paper/P2','满载 +2300 kg'),('paper/P1B','软胎')]:
        for ph,name in [('initial','上线'),('straight','稳定直线'),('turn','完整转弯'),('exit','出弯后 6 s')]:
            row=r.means[g,ph];rows.append([gt,name,row['n']+'/'+row['total']]+[num(row[h]) for h in ARMS])
    text.append(md_table(['车况','阶段','共同样本','Fixed-MPC','MHE-MPC','RL'],rows))
    text.append(md_table(['论文路径','阶段','共同样本','Fixed-MPC（cm）','MHE-MPC（cm）','RL（cm）'],
        [[name,pzh,r.means['paper/path/'+path,ph]['n']]+[r.one('paper/path/'+path,ph,a) for a in ARMS]
         for path,name in [('turn_left','左 90° 弯'),('turn_right','右 90° 弯'),('s_bend','S 弯'),('compound_omega','双 Ω')]
         for ph,pzh in [('turn','完整转弯'),('exit','出弯后 6 s')]]))
    text.append('另有 12 组 90° 弯道几何与起点，目标速度为 0.94 或 1.16 m/s。每组在三种车辆设定下分别运行。下表所有三元组的顺序为 Fixed-MPC、MHE-MPC、RL。轮胎刚度百分比以标定车为基准。')
    conditions=[('k0','空载，100%，2.671 rad/s，阻尼比 0.503'),('medium','载荷 +1150 kg，92.73%，1.74 rad/s，阻尼比 0.81'),('combined','载荷 +2300 kg，85.45%，1.5 rad/s，阻尼比 0.9')]
    rows=[]
    for level,label in conditions:
        g='quarter36/'+level
        rows.append([label,r.count(g,'complete'),r.means[g,'turn']['n'],r.triple(g,'turn'),r.means[g,'exit']['n'],r.triple(g,'exit')])
    text.append(md_table(['车辆设定','到达终点（各 12 场）','共同弯段数','转弯 RMS（cm）','共同出口数','出弯 RMS（cm）'],rows))
    rows=[]
    for level,label in [('aligned','参数匹配'),('k0','标定车'),('medium','中等车辆变化'),('severe','最大车辆变化')]:
        g='omega48/'+level
        rows.append([label,r.count(g,'complete'),r.means[g,'turn']['n'],r.triple(g,'turn'),r.means[g,'exit']['n'],r.triple(g,'exit')])
    text.append('在三条双 Ω 几何、四档车速上同样检查车辆变化。各级参数与上表对应，另设车辆与 MPC 转向先验完全一致的对照。每档各有 12 个工况。下表分开列出到达终点和完成阶段的误差，以避免仅凭少数共同完成路径判断可靠性。')
    text.append(md_table(['双 Ω 车辆设定','到达终点（各 12 场）','共同掉头数','掉头 RMS（cm）','共同出口数','出弯 RMS（cm）'],rows))
    text+=['## 参数匹配的双 Ω','H 路径的 MPC 先验和车辆执行器均为 2.217 rad/s、阻尼比 0.565。论文标定车的执行器为 2.671 rad/s、阻尼比 0.503。H 集与 N 集的纵向力幅值为 0、1500、3000 N，外力通过车辆纵向通道实际形成车速波动。四档速度始终使用同一套 RL 权重。']
    rows=[]
    for sp in (.8,1.,1.25,2.):
        for ph,name in [('switch','四次换向'),('middle','中间长圆弧'),('turn','完整掉头'),('exit','出弯 6 s')]:
            row=r.means[f'omegaH/speed/{sp:g}',ph];rows.append([f'{sp:g}',name,row['n']+'/'+row['total']]+[num(row[h]) for h in ARMS])
    text.append(md_table(['目标速度（m/s）','阶段','共同样本','Fixed-MPC（cm）','MHE-MPC（cm）','RL（cm）'],rows))
    text.append('另外六条 G 路径均为参数匹配且纵向外力为零。下表在完全相同的四段定义下复算 2.0 m/s 的结果。')
    text.append(md_table(['G 路径阶段','共同场数','Fixed-MPC（cm）','MHE-MPC（cm）','RL（cm）'],
       [[name,r.means['omegaG/speed/2',ph]['n']]+[r.one('omegaG/speed/2',ph,a) for a in ARMS]
        for ph,name in [('switch','四次换向'),('middle','中间长圆弧'),('turn','完整掉头'),('exit','出弯后 6 s')]]))
    text+=['## 哪些工况中 RL 更准','下表只统计三方都完成相应阶段的工况。每一次取胜均表示单场横向 RMS 更小，判定容差为 0.000001 cm。“同时胜两者”要求在同一工况中分别低于两套 MPC。']
    rows=[]
    for group,title in [('paper','论文四路径'),('initial','大初偏对照'),('mirror90','左右镜像与留出起点'),('quarter120','改变载荷、轮胎或转向参数的 90° 弯'),('omega48','改变车辆条件的双 Ω'),('omegaG','独立 G 双 Ω'),('omegaN','车速波动 N 双 Ω'),('omegaH','定版前留出的 H 双 Ω')]:
        for ph,name in [('turn','转弯'),('exit','出弯')]:
            keys=[i for i in set(r.members[group].values()) if all((i,a,ph) in r.ph for a in ARMS)]
            winners=[tuple(float(r.ph[i,'rl',ph]['cm']) < float(r.ph[i,ref,ph]['cm'])-1e-6 for ref in ('fixed','mhe')) for i in keys]
            rows.append([title,name,len(keys),r.one(group,ph,'fixed'),r.one(group,ph,'mhe'),r.one(group,ph,'rl'),sum(w[0] for w in winners),sum(w[1] for w in winners),sum(all(w) for w in winners)])
    text.append(md_table(['工况组','阶段','配对场数','Fixed（cm）','MHE（cm）','RL（cm）','胜 Fixed','胜 MHE','同时胜两者'],rows))
    text.append('不同试验组的半径、起点和执行器标定会同时变化，跨组的均值差不能单独归因于某个车辆参数。车辆侧单因素对照和只改变 MPC 先验的对照分别列在图 08 和图 09。')
    text.append('## 2.0 m/s 双 Ω 的逐场配对')
    text.append(md_table(['阶段','比较对象','有效配对','RL（cm）','比较对象（cm）','RL 更准场数'],[(name,NAMES[ref],p['n'],num(p['arm_cm']),num(p['other_cm']),p['wins']) for ph,name in [('switch','四次换向'),('middle','中间长圆弧'),('turn','完整掉头'),('exit','出弯 6 s')] for ref in ('fixed','mhe') for p in [r.pairs[hi,ph,'rl',ref]]]))
    text.append(r.heldout_stops()+'上述配对按每个阶段的原生记录完整性计数。')
    text.append(r.common_and_mhe_turns())
    text.append('同一几何在三档纵向力下各跑一遍。下表先在每个可配对强度档中计算 RL 减 MPC 的误差，再对同一路径的这些差值取均值。负值表示 RL 的横向 RMS 更低。括号内是双方共同完成该段的强度档数，最多为 3。')
    sets=[r.high_geometry(ph,arm) for ph in ('switch','turn','exit') for arm in ('fixed','mhe')]
    cells=lambda a,k:('{:+.2f} ({})'.format(a[k][1],a[k][0]) if a[k][0] else '— (0)')
    text.append(md_table(['几何','换向对 Fixed','换向对 MHE','掉头对 Fixed','掉头对 MHE','出弯对 Fixed','出弯对 MHE'],[[k]+[cells(a,k) for a in sets] for k in sets[0]]))
    text+=['## 大初偏、侧向力和时变载荷',f'大初值组的上线、稳定直线、完整转弯和出弯横向 RMS 按上述三方顺序分别为 {r.triple("initial","initial")}、{r.triple("initial","straight")}、{r.triple("initial","turn")}、{r.triple("initial","exit")} cm。镜像试验按左右与初始车头朝向列在图 06、07。']
    rows=[]
    for side,cn in [('turn_left','左'),('turn_right','右')]:
        for tm,stage in [(1,'上线'),(8,'稳定直线'),(21,'转弯')]:
            for force in (-1000,1000):
                x=r.pulse_pick(side,tm,force)
                if len(x)==3:rows.append([cn,stage,force,r.pulse_str(x,'peak_cm'),r.pulse_str(x,'increment_peak_cm'),r.pulse_str(x,'held_5cm_s',1)])
    text.append(md_table(['弯向','施力时段','侧向力（N）','绝对峰值（cm）','对无扰新增峰值（cm）','撤力后持续回带（s）'],rows))
    text.append('每个三元组顺序均为 Fixed-MPC、MHE-MPC、RL。撤力后观察 8 s，空项或“—”代表未获至少 1 s 且持续至窗末的确认。逐场表另给首次回带、再次越带、无扰对照，以及从施力到两条轨迹共同记录末端的最大新增误差。')
    text.append('将左、右弯的起步横偏、航向和脉冲同时反号后，六对控制器轨迹的逐拍镜像横偏最大差为 '+ num(max(float(z['max_mirrored_ey_difference_cm']) for z in r.mirrors),5)+' cm。[镜像峰值、全程横偏和命令差](mirror_pulse_residual.csv)。')
    text.append(md_table(['整车条件','阶段','共同样本','Fixed-MPC（cm）','MHE-MPC（cm）','RL（cm）'],[[name,zh,r.means[g,ph]['n']]+[num(r.means[g,ph][a]) for a in ARMS] for g,name in [('quarter120/steer','90° 执行器响应变慢'),('quarter120/combined','90° 三项叠加'),('unified/ramp','载荷递增'),('unified/ramp_force','载荷递增加外力')] for ph,zh in [('turn','转弯'),('exit','出弯')]]))
    text.append('同样三条双 Ω 路径各取四档速度后，可直接比较四种整车参数组合。完成率的分母均为每个控制器 12 场。转弯 RMS 使用三方均完成整个掉头阶段的工况。')
    text.append(md_table(['双 Ω 整车条件','固定 MPC 到达','MHE-MPC 到达','RL 到达','共同弯段数','三方转弯 RMS（cm）'],
        [[name]+[r.status['omega48/'+lev,a]['complete'] for a in ARMS]+[r.means['omega48/'+lev,'turn']['n'],r.triple('omega48/'+lev,'turn')]
         for lev,name in [('aligned','空载，执行器与模型匹配'),('k0','空载，标定车执行器'),('medium','1150 kg、刚度约 92.73%、执行器 1.74 rad/s'),('severe','2300 kg、刚度约 85.45%、执行器 1.5 rad/s')]]))
    text+=['## 图和原始数据','[逐场结果 Excel](三控制器逐场对照.xlsx) · [图件索引](图件索引.md) · [全部场景条件](scenario_index.csv) · [逐场运行和终止](runs.csv) · [逐场逐阶段误差](phase_scores.csv) · [三方同场比较](paired_three.csv) · [两两同场比较](paired_two.csv) · [出弯回带](paired_exit_recovery.csv) · [侧向力对照](pulse_pairs.csv) · [未完成原始记录](early_terminations.csv)。',
           f'对全部有日志运行从车辆位置和姿态重建割台横偏，最大差为 {a["reconstructed_header_max_m"]:.2e} m。用定版策略重放 {a["verified_policy_actions"]:,} 拍，归一化动作最大差为 {a["max_policy_action_deviation"]:.2e}。新 H 路径序列与上次两边都有原始轨迹的 {v["H_both_logged"]} 条逐拍对照，有 {v["H_identical_series"]} 条十个导出信号逐拍完全相同。[原生文件校验](native_files.csv) · [H 路径复现](reproduction_H.csv)。',
           '本批证据限定于已列出的仿真车辆、力输入、传感器和测试路径。历史融合仍使用其原策略，实车部署及融合采用新策略后的表现另需相应数据。']
    return '\n\n'.join(text)+'\n'

def update_sources(r):
    dest=DEST;dest.mkdir(parents=True,exist_ok=True)
    (dest/'独立控制器复验.tex').write_text(manuscript(r))
    hi='omegaH/speed/2';n=r.audit['unique_cases'];runs=r.audit['runs']
    old_dir=PAPER/'control_authority_revision_20261021'
    abstract=(old_dir/'abstracts.tex').read_text()
    start=abstract.index('11月另以');end=abstract.index('这些结果',start)
    turn_n=r.means[hi,'turn']['n'];switch_n=r.means[hi,'switch']['n'];hm=r.pairs[hi,'turn','rl','mhe']
    new=(f'另以相同起点复验固定MPC、MHE-MPC与采用十三点预瞄、经近端策略优化（PPO）训练的独立RL。RL在四档车速及速度波动中共用一套权重。{n}个工况共运行{runs}次闭环。'
         f'在空载、满载及软胎的48个主工况中，三者的转弯横向均方根误差依次为{r.triple("paper","turn")} cm。'
         f'在参数匹配的2.0 m/s双Ω中，完整掉头的三方均值为{r.triple(hi,"turn")} cm（{turn_n}场），四段换向为{r.triple(hi,"switch")} cm（{switch_n}场）。'
         f'RL和MHE-MPC在两者均完成掉头的{hm["n"]}场中分别为{num(hm["arm_cm"])}和{num(hm["other_cm"])} cm。')
    abstract=abstract[:start]+new+abstract[end:]
    start=abstract.index('Payload changes');end=abstract.index(r'\end{abstract}',start)
    values=lambda g,ph:', '.join(num(r.means[g,ph][a]) for a in ARMS)
    en=('Payload variation, tire slip, and constrained steering affect path tracking by rear-wheel-steered harvesters. '
        'We study steering authority allocation between moving horizon estimation with model predictive control (MHE-MPC) and an independent reinforcement learning (RL) policy. '
        'The October baseline blended complete steering commands and used the same frozen policy in standalone and blended operation. '
        'Its evidence comprises 12 matched-model identification sequences, 48 vehicle prediction audits, and 144 full-path runs. '
        'Estimation improved matched-model prediction. Updated parameters increased one-second prediction errors in all audited nonlinear-vehicle records. '
        'Under varying payload and lateral force, blending reduced mean paired lateral root-mean-square (RMS) error by 0.21\\% relative to MHE-MPC and 7.86\\% relative to RL. '
        f'We separately reran fixed MPC, MHE-MPC, and a 13-point preview policy trained by proximal policy optimization under {n} conditions ({runs} closed-loop runs). '
        'The learned controller used one set of weights at all four target speeds and under speed fluctuations. '
        f'Across 48 core cases spanning unloaded, fully loaded, and reduced tire stiffness conditions, mean curve-phase lateral RMS errors were {values("paper","turn")} cm, respectively. '
        f'On model-matched double-Ω paths at 2.0 m/s, the corresponding means were {values(hi,"turn")} cm over both complete headland turns ({turn_n} paired cases) '
        f'and {values(hi,"switch")} cm over four curvature reversals ({switch_n} paired cases). '
        f'Across all {hm["n"]} shared full-turn cases, RL and MHE-MPC averaged {num(hm["arm_cm"])} and {num(hm["other_cm"])} cm. '
        'Reliability-based allocation under persistent mismatch and during adaptation still requires closed-loop validation.\n')
    (dest/'摘要.tex').write_text(abstract[:start]+en+abstract[end:])
    conclusion=(old_dir/'conclusion.tex').read_text();start=conclusion.index('11月的独立');end=conclusion.index('\n\n',start)
    conclusion=conclusion[:start]+tex(f'定版三控制器在 {n} 个工况中各自运行一次。Fixed-MPC、MHE-MPC 和 RL 分别在 {r.count("all","complete")} 个工况到达终点。48 个论文主工况中，三者的转弯横向 RMS 依次为 {r.triple("paper","turn")} cm。参数匹配、2.0 m/s 双 Ω 的完整掉头中，RL 在与 Fixed-MPC 配对的 {r.win(hi,"turn","fixed")} 场误差更小，与 MHE-MPC 配对时为 {r.win(hi,"turn","mhe")} 场。四段换向的三方共同样本误差为 {r.triple(hi,"switch")} cm，出弯持续回到 ±5 cm 的确认次数为 {r.group_retained(hi)}。整段掉头精度、换向瞬间误差与出弯恢复反映出不同的控制能力。')+conclusion[end:]
    (dest/'结论.tex').write_text(conclusion)
    method=(old_dir/'method.tex').read_text()
    anchor=r'\subsection{同一独立RL策略与完整命令映射}'
    assert method.count(anchor)==1
    method=method.replace(anchor,r'\subsection{10 月融合试验的独立 RL 策略与命令映射}'+'\n'+r'本小节的策略由 10 月独立与融合实验共同使用。用于本次三控制器复验的 22 维 PPO 策略及其独立转向实现见第~\ref{sec:standalone} 节。')
    (dest/'方法.tex').write_text(method)
    main=(PAPER/'主论文.tex').read_text()
    if '定版三控制器_20261201/独立控制器复验.tex' not in main:
        for old,new in [('control_authority_revision_20261021/abstracts.tex','定版三控制器_20261201/摘要.tex'),('control_authority_revision_20261021/method.tex','定版三控制器_20261201/方法.tex'),('投稿插图_20261124/独立控制器对照.tex','定版三控制器_20261201/独立控制器复验.tex'),('control_authority_revision_20261021/conclusion.tex','定版三控制器_20261201/结论.tex')]:
            assert main.count(old)==1;main=main.replace(old,new)
        main=main.replace('中文审阅稿，2026年11月24日。','中文审阅稿，2026年12月定版复验。').replace('节报告冻结独立控制器的对照。','节报告三个定版控制器的分阶段闭环对照。')
        main=main.replace('% 2026-11-24：10 月原策略与 11 月冻结独立控制器的图文按各自试验编排。','% 2026-12-01：10 月融合与定版三控制器闭环复验分别取自对应的实验记录。')
    (dest/'主稿入口.new').write_text(main)

def main():
    r=Results()
    (OUT/'结果报告.md').write_text(report(r))
    figs=sorted(r.fig.values(),key=lambda x:x['file'])
    index=['# 论文图件与数据来源','主稿在首次讨论相应数据的位置使用矢量 PDF，并附 PNG 预览。本表的 36 张闭环结果图来自 12 月 1 日复验，最后两图取自 11 月 30 日定版权重的训练和选模记录。下表按文件编号排列。',md_table(['图件','可预览 PNG','矢量 PDF','工况与数据'],[
        [x['title'],f'[PNG](figures/{x["file"]}.png)',f'[PDF](../../../论文/定版三控制器_20261201/图件/{x["file"]}.pdf)',x['source']] for x in figs])]
    index.append(f'[全部 {r.audit["unique_cases"]} 个工况的逐场对照图](逐场对照图.pdf) · [按工况查找页码](逐场图页码.csv)。每个工况单独一页，包含割台轨迹、沿程横偏、后轮转角命令与实际轮角、分阶段 RMS 及终止情况。')
    (OUT/'图件索引.md').write_text('\n\n'.join(index)+'\n');update_sources(r)
    print('Wrote report, figure index, and data-bound manuscript sections.',flush=True)
if __name__=='__main__':main()
