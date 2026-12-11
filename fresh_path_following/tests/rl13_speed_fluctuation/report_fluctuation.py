"""Write the experiment report and its paired denominators from the published data."""
from experiment import ARMS, OUT, baseline, read
from publish import LABEL, NAMES, PL, WL, table
from score_fluctuation import WAVES


def fmt(x, digits=2):
    if x is None:return '—'
    rounded=round(x,digits)
    return f'{(rounded if rounded else 0.):.{digits}f}'


def make():
    audit=read(OUT/'audit.json')
    common={(r['speed'],r['wave'],r['phase']):r for r in table(OUT/'three_controllers.csv')}
    same={(r['speed'],r['wave'],r['phase']):r for r in table(OUT/'same_paths_across_strengths.csv')}
    pairs={(r['speed'],r['wave'],r['phase'],r['reference']):r for r in table(OUT/'controller_pairs.csv')}
    own={(r['speed'],r['wave'],r['phase'],r['arm']):r for r in table(OUT/'individual.csv')}
    counts={(r['speed'],r['wave'],r['arm']):r for r in table(OUT/'completion.csv')}
    speed=table(OUT/'speed_exposure.csv')
    zero=table(OUT/'zero_replays.csv')
    rl_speed=table(OUT/'rl_measured_speeds.csv')
    fail=table(OUT/'early_terminations.csv')
    spatial=table(OUT/'distance_sensitivity.csv')
    assert len(common)==len(same)==204 and len(zero)==6 and audit['perturbed_runs']==192
    lines=[]
    p=lines.append
    def tab(head,body):
        p('| '+' | '.join(head)+' |')
        p('| '+' | '.join(['---']+['---:']*(len(head)-1))+' |')
        for row in body:p('| '+' | '.join(str(v) for v in row)+' |')
        p('')
    def totals(vs,ws,a,key):
        return int(sum(counts[v,w,a][key] for v in vs for w in ws))
    def series3(v,w,key):
        return ' / '.join(str(int(counts[v,w,a][key])) for a in ARMS)

    p('# 作业目标固定、实速波动时的双 Ω 跟踪')
    p('')
    p('## 总结')
    p('')
    finished='、'.join(f'{LABEL[a]} {totals(baseline.SPEEDS,WAVES[1:],a,"completed")}/64' for a in ARMS)
    p(f'8 条双 Ω 路径、4 档目标速度、2 档纵向扰动组成 64 组同场对照，三种控制器共运行 192 场受扰仿真。各控制器到达终点的场数分别为 {finished}。另有 96 场无附加纵向扰动的既有对照，6 场新复跑核对了试验接线。')
    p('')
    v=2.;w='W2';ph='turns_exit'
    long_pair=pairs[v,w,'middle','mhe'];exit_pair=pairs[v,w,'exit','mhe'];op_pair=pairs[v,w,ph,'mhe']
    long_fixed=pairs[v,w,'middle','fixed']
    p(f'作业目标 2.0 m/s、较大扰动时，分速 RL 在中间长圆弧胜 Fixed-MPC {int(long_fixed["wins"])}/{int(long_fixed["n"])}、胜 MHE-MPC {int(long_pair["wins"])}/{int(long_pair["n"])}。出弯后各 6 s，RL 和 MHE-MPC 的 8 路径平均误差分别为 {fmt(exit_pair["rl_cm"])} 和 {fmt(exit_pair["reference_cm"])} cm。将两个掉头及其出弯一起计算，两者为 {fmt(op_pair["rl_cm"])} 和 {fmt(op_pair["reference_cm"])} cm，RL 在 {int(op_pair["wins"])}/{int(op_pair["n"])} 条路径上更准。')
    p('')
    changes=[]
    for v0 in baseline.SPEEDS[:3]:
        row=own[v0,w,ph,'scheduled']
        if not row['n']:
            changes.append(f'{v0:g} m/s 缺少完整阶段')
            continue
        start=row['mean_cm']-row['change_cm']
        word='增至' if row['change_cm']>=0 else '降至'
        changes.append(f'{v0:g} m/s 从 {fmt(start)} {word} {fmt(row["mean_cm"])} cm')
    p('低中速的分速 RL 沿用同一份权重。对比无附加扰动和较大扰动，在可完整计分的同一批路径上，掉头含出弯的误差随目标速度而异。'+'，'.join(changes)+'。')
    winners=[min(ARMS,key=lambda a:common[v0,w,ph][a+'_cm']) for v0 in baseline.SPEEDS[:3] if common[v0,w,ph]['n']]
    if len(winners)==3 and len(set(winners))==1:
        p('')
        p(f'在三方共同完成的路径上，{LABEL[winners[0]]} 在这三个低中速目标下都取得了最小的掉头含出弯误差。高速长圆弧是分速 RL 的优势段。高速四段换向和两次出弯恢复则均由 MHE-MPC 取得较小的合计误差。')
    p('')
    p('## 车辆实际跑出的速度')
    p('')
    p('四档作业目标分别为 0.8、1.0、1.25 和 2.0 m/s。给车辆施加时变纵向力，由原有速度闭环与车辆动力学共同产生车速。较小和较大扰动的纵向力幅值上限分别为 1,500 和 3,000 N，由周期 16 s 与 5 s 的两个正弦分量叠加而成，前 4 s 平滑升至规定幅值。同一路径上三个控制器、两种强度使用相同的扰动相位，8 条路径分配不同相位。载荷、轮胎、后轮动态、侧向外力、传感器及转向约束与原对照一致。')
    p('')
    p('下表为起步 4 s 后实际记录的车体纵向速度范围，覆盖该组全部路径与控制器，单位为 m/s。末两列将较大扰动与同一路径、同一控制器的无扰记录按时刻配对，先分别计算各场的速度差 RMS，再对场次等权平均，并计算其占作业目标速度的比例。车辆过弯时，即使没有附加纵向力，实际速度也会偏离设定值。')
    p('')
    speed_rows=[]
    for v0 in baseline.SPEEDS:
        rec=[f'{v0:.2f}']
        for wave in WAVES:
            data=[r for r in speed if r['speed']==v0 and r['wave']==wave]
            lo=min(r['v_min'] for r in data);hi=max(r['v_max'] for r in data)
            rec.append(f'{lo:.2f}–{hi:.2f}')
        strong=[r for r in speed if r['speed']==v0 and r['wave']=='W2']
        diff=sum(r['n']*r['v_paired_rms_diff'] for r in strong)/sum(r['n'] for r in strong)
        rec.extend([fmt(diff,3),f'{100*diff/v0:.1f}%'])
        speed_rows.append(rec)
    tab(['作业目标','无附加扰动','较小扰动','较大扰动','与无扰的配对速度差 RMS','占目标速度'],speed_rows)
    mid=[r for r in rl_speed if r['target_mps']==1.25 and r['wave']=='W2']
    crossed=sum(r['v_min']<1.25<r['v_max'] for r in mid)
    p(f'目标 1.25 m/s 时，较大扰动下 {crossed}/{len(mid)} 条 RL 轨迹均跨过 1.25 m/s，最低至 {min(r["v_min"] for r in mid):.2f}、最高至 {max(r["v_max"] for r in mid):.2f} m/s。作业开始时按目标选择权重，三个低中速目标用双 Ω 基线 PPO 第 16 轮，2.0 m/s 用换向策略搜索第 15 轮。这次训练更新为 0。控制器每 0.2 s 读取实测车速，按当前速度计算未来 0.2 至 2.6 s 的 13 个预瞄点，再输出本拍转向增量。')
    p('')
    p('## 掉头及出弯的三方比较')
    p('')
    p('割台横向误差均方根（RMS）以 cm 表示，越小越准。对同一路径先合并两个完整掉头和两次出弯后各 6 s 的采样，再对路径等权平均。每行只用该扰动下三方共同完成该阶段的路径。最后三列为各自相对同一组路径无扰记录的配对变化，正值表示误差增加。')
    p('')
    op=[]
    for v0 in baseline.SPEEDS:
        for wave in WAVES:
            rec=common[v0,wave,ph]
            op.append([f'{v0:.2f}',WL[wave],f'{int(rec["n"])}/8',
                     *[fmt(rec[a+'_cm']) for a in ARMS],*[fmt(rec[a+'_delta_cm']) for a in ARMS]])
    tab(['目标 m/s','条件','共同路径','分速 RL','Fixed-MPC','MHE-MPC','RL 变化','Fixed 变化','MHE 变化'],op)
    p('图 2 比较三种扰动强度时固定每档目标速度的路径集合，要求三种强度、三个控制器均完成该指标。图 3 对每个高速阶段采用同一规则，纵轴的括号给出共同路径数。高速组中，图 2 的无扰均值因此与上表 8 条全体路径的无扰均值采用不同分母。')
    p('')
    p('## 2.0 m/s 加大扰动后，误差出现在哪一段')
    p('')
    p('表中前三项误差只比较该阶段三方均有完整数据的路径。“胜 Fixed”和“胜 MHE”各自按与 RL 成对完成该阶段的路径计算。分母记录了实际可比场数。')
    p('')
    phases=[('initial',PL['initial']),('straight',PL['straight']),*[(f'switch{i}',f'第 {i} 次换向') for i in range(1,5)],
            ('switch',PL['switch']),('middle',PL['middle']),('turns',PL['turns']),('exit',PL['exit']),(ph,PL[ph])]
    high=[]
    for phase,name in phases:
        rr=common[2.,'W2',phase]
        wins=[f'{int(pairs[2.,"W2",phase,a]["wins"])}/{int(pairs[2.,"W2",phase,a]["n"])}' for a in ('fixed','mhe')]
        high.append([name,f'{int(rr["n"])}/8',*[fmt(rr[a+'_cm']) for a in ARMS],*wins])
    tab(['阶段','共同路径','分速 RL / cm','Fixed-MPC / cm','MHE-MPC / cm','胜 Fixed','胜 MHE'],high)
    sp=[r for r in spatial if r['speed']==2. and r['wave']=='W2']
    p('加减速会改变车辆在每米路径上停留的时间。把较大扰动下的换向、长圆弧和完整掉头改为沿路径距离积分，在三种强度均有完整数据的共同路径上复算，得到以下结果。')
    p('')
    tab(['阶段','共同路径','按距离 RMS，分速 RL / cm','Fixed-MPC / cm','MHE-MPC / cm'],
        [[PL[r['phase']],f'{int(r["n"])}/8',*[fmt(r[a+'_distance_cm']) for a in ARMS]] for r in sp])
    p('## 完成情况、回退与约束')
    p('')
    p('下表每格均按分速 RL / Fixed-MPC / MHE-MPC 排列，每个控制器每格有 8 条路径。回退表示控制器在该场至少有一拍启用备用转向计算。转向越限统计包括指令与实际后轮的角度、角速率四项。在停止拍出现的命令变化也计入。')
    p('')
    outcomes=[]
    for v0 in baseline.SPEEDS:
        for wave in WAVES:
            limits=' / '.join(str(sum(int(counts[v0,wave,a][key]) for key in
                ('command_angle_violations','command_rate_violations','wheel_angle_violations','wheel_rate_violations'))) for a in ARMS)
            outcomes.append([f'{v0:.2f}',WL[wave],series3(v0,wave,'completed'),series3(v0,wave,'fallback_paths'),
                             series3(v0,wave,'fault_count'),limits,series3(v0,wave,'unknown')])
    tab(['目标 m/s','条件','到达终点（场）','出现回退（场）','故障拍数','转向越限计数','诊断缺失（场）'],outcomes)
    if fail:
        p('提前终止的轨迹如下。参考有效性检查会在割台横偏绝对值超过 2 m 或连续出现不可信投影时触发。表中列出末拍的实际速度和割台横偏，保留全部终止记录。')
        p('')
        tab(['路径','控制器','条件','原生终止原因','时间 / s','末拍速度 / (m/s)','末拍横偏 / cm'],
            [[r['source_id'],LABEL[r['arm']],WL[r['wave']],r['termination'],fmt(r['stop_s'],1),
              fmt(r.get('last_v_mps')),fmt(r.get('last_truth_ey_cm'))] for r in fail])
    p('## 核验与适用范围')
    p('')
    assert all(r['zero_same_time_grid'] and r['zero_same_status'] for r in zero)
    zero_err=max(r['zero_max_diff_ey_m'] for r in zero)
    zero_v=max(r['zero_max_diff_vx'] for r in zero)
    zero_cmd=max(r['zero_max_diff_cmd_rad'] for r in zero)
    p(f'6 场无附加扰动的接线复跑与原记录时间网格、终止及诊断一致。逐拍横偏、实速和转向命令的最大差分别为 {zero_err:g} m、{zero_v:g} m/s 和 {zero_cmd:g} rad。每场配对均核对了参考路径和车辆初始物理状态，逐拍验证了扰动通道与规定波形。由车辆真值独立重建的割台横偏最大差为 {audit["max_header_error_rebuild_m"]:.2g} m。独立回算 {audit["checked_policy_commands"]:,} 拍受扰 RL 动作，转向命令最大差为 {audit["max_policy_replay_deg"]:.2g}°。')
    p('')
    p('上线取前 6 s。稳定直线剔除上线、两个掉头和每次出弯后 6 s。换向取曲率穿过零的四段，中间长圆弧取两个掉头各自中间的恒曲率段。完整掉头包含换向与长圆弧。中途终止的场次仅为已完整经过的阶段提供 RMS，也列入完成率分母。')
    p('')
    p('结果对应标定空载车辆、理想同步传感器与这两档合成纵向力。波形幅值和周期是试验设置，田间实际速度的幅值和频率需要由田间记录确定。途中主动改变作业目标、跨低高速权重切换，属于不同的运行条件。')
    p('')
    p('## 图和可复算的数据')
    p('')
    p('[四张矢量图 PDF](figures/速度波动双Omega同场对照.pdf)')
    p('')
    for name,label in zip(NAMES,['纵向扰动与实际车速','四档速度下掉头含出弯的横向误差','高速分阶段对比','预先指定的 N04 路径实测横偏']):
        p(f'- [{label}](figures/{name}.png)')
    p('')
    p('[逐路径、逐阶段成绩](paired_paths.csv) · [三种强度固定同一组路径](same_paths_across_strengths.csv) · [RL 分别与两套 MPC 配对](controller_pairs.csv) · [实测速度](speed_exposure.csv) · [完成与约束](completion.csv) · [按距离复算](distance_sensitivity.csv) · [试验设置](protocol.json)')
    p('')
    (OUT/'REPORT.md').write_text('\n'.join(lines))


if __name__=='__main__':make()
