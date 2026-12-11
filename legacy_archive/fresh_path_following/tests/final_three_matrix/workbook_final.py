"""Prepare typed rows for the reader-facing workbook from the phase audit."""
import argparse
import csv
import json
from pathlib import Path
from collections import defaultdict

from score_final import ARMS, MAIN, NAMES, OUT, inventory, load, summarize

PATH_LABELS = dict(straight='直线', turn_left='左 90° 弯', turn_right='右 90° 弯',
                   s_bend='S 弯', compound_omega='双 Ω')
PHASE_LABELS = dict(initial='上线', straight='稳定直线', turn='完整转弯', exit='出弯后 6 s',
                    switch='四次换向', middle='中间长圆弧', turn1='第一段转弯', turn2='第二段转弯',
                    exit1='第一次出弯', exit2='第二次出弯',
                    **{f'switch{k}': f'第{k}次换向' for k in range(1, 5)})
LOAD_LABELS = dict(constant='恒定', ramp_only='递增至 2300 kg', ramp_force='递增至 2300 kg 并叠加侧向力')


def assemble(core_only):
    cases, member, _ = inventory()
    paper = set(member['paper'].values())
    holdout = set(member['omegaH'].values())
    keys = [i for i in cases if not core_only or i in paper]
    series = {(i,a):load(OUT/'scores'/i/(a+'.json'))['data'] for i in keys for a in ARMS}
    tags = defaultdict(list)
    for suite, members in member.items():
        for key in set(members.values()):
            tags[key].append(suite)
    high = [i for i in keys if i in holdout and cases[i]['speed_mps']==2.0]
    page_numbers={}
    if (OUT/'逐场图页码.csv').exists():
        with (OUT/'逐场图页码.csv').open(encoding='utf-8-sig') as f:
            page_numbers={row['工况编号']:int(row['页码']) for row in csv.DictReader(f)}
    groups = {'paper':[i for i in keys if i in paper], 'H2':high, 'all':keys}
    rows, pair_rows, status, _ = summarize(series,groups)
    means = {(row['group'],row['phase']):row for row in rows}
    stats = [r for r in status if r['group']=='all']
    summary, phases, runs = [], [], []
    for group, mask in [('paper',MAIN),('H2',('switch','middle','turn','exit'))]:
        if not groups[group]:continue
        for ph in mask:
            r=means[group,ph]
            summary.append([group,PHASE_LABELS[ph],r['n'],*[r[a] for a in ARMS]])
    pairs=[]
    for ph in ('switch','middle','turn','exit'):
        for a in ('fixed','mhe'):
            row=next(z for z in pair_rows if z['group']=='H2' and z['phase']==ph and z['arm']=='rl' and z['other']==a)
            if row['n']:
                pairs.append([PHASE_LABELS[ph],NAMES[a],row['n'],row['arm_cm'],row['other_cm'],row['change_cm'],row['wins']])
    for key in keys:
        c=cases[key];path=c['path'];prefix=[key,PATH_LABELS[path],c['speed_mps']]
        stages=list(MAIN)
        if path=='compound_omega':stages+=['switch','switch1','switch2','switch3','switch4','middle']
        if path in ('compound_omega','s_bend'):stages+=['turn1','turn2','exit1','exit2']
        for ph in stages:
            actual=[series[key,a]['phases'].get(ph,{}).get('cm') for a in ARMS]
            phases.append([*prefix,100*c['ey_m'],c['heading_deg'],PHASE_LABELS[ph],*actual,
                           None,None,None,int(key in paper),int(key in holdout),None,None])
        for arm in ARMS:
            r=series[key,arm]['run']
            runs.append([*prefix,NAMES[arm],int(r['complete']),int(r['known']),int(r['safe']),r['fallback'],r['faults'],
                         r['violations'],r['termination'],r['stop_s'],100*c['ey_m'],c['heading_deg'],c['payload'],
                         LOAD_LABELS[c['load_kind']],c['tire']/c['nom_tire'],c['wn'],c['zeta'],'K'+str(c['controller_level']),
                         c['force_n'],c['side_n'],c['onset_s'] if c['side_n']!=0 else None,', '.join(tags[key]),page_numbers.get(key)])
    return dict(scenarios=len(keys),summary=summary,pairs=pairs,runs=runs,phases=phases,stats=stats)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('--core-only',action='store_true')
    args=parser.parse_args()
    args.output.write_text(json.dumps(assemble(args.core_only),ensure_ascii=False,allow_nan=False))
