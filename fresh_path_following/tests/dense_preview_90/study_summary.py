"""Join audited case scores; compute per-side phase results and paired goals without tick weighting."""
import csv
import json
from pathlib import Path
from statistics import mean

OUT = Path(__file__).resolve().parents[2] / 'results/dense_preview_90'
GROUPS = ['primary', 'holdout', 'tight', 'wide']
ARMS = ['dense13', 'matched3', 'raw3', 'fixed']
PHASES = ['initial', 'straight', 'bend']

def read_rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))

def write_rows(path, items):
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, list(items[0]))
        writer.writeheader()
        writer.writerows(items)

def collect():
    items = []
    old = {'DENSE':'dense13', 'NEW':'matched3', 'RL':'raw3', 'FG':'fixed'}
    for directory in ['evaluation', 'confirmation']:
        for row in read_rows(OUT / directory / 'phase_scores.csv'):
            if directory == 'evaluation' and row['arm'] not in old:
                continue
            if directory == 'evaluation':
                geometry, pose, arm = row['track'], row['level'], old[row['arm']]
            else:
                geometry, pose, arm = row['geometry'], row['attitude'], row['arm']
            items.append(dict(geometry=geometry, pose=pose, side=row['side'], arm=arm,
                       **{p:float(row[p+'_rms_cm']) for p in PHASES},
                       completed=row['completed'].lower() in ('true','1'),
                       faults=int(row['faults']), fallbacks=int(row['fallbacks']), violations=int(row['violations'])))
    lookup = {(v['geometry'],v['pose'],v['side'],v['arm']):v for v in items}
    assert len(items) == len(lookup) == 88
    scenes = sorted({(v['geometry'],v['pose']) for v in items})
    assert len(scenes) == 11
    aggregates = []
    goals = []
    for geometry in GROUPS:
        for side in ('L','R'):
            for arm in ARMS:
                rows = [v for v in items if (v['geometry'],v['side'],v['arm'])==(geometry,side,arm)]
                assert len(rows) == (5 if geometry=='primary' else 2)
                aggregates.append(dict(geometry=geometry,side=side,arm=arm,n=len(rows),
                         **{phase:mean(v[phase] for v in rows) for phase in PHASES},
                         worst_bend=max(v['bend'] for v in rows),completed=sum(v['completed'] for v in rows),
                         **{field:sum(v[field] for v in rows) for field in ('faults','fallbacks','violations')}))
    for g,p in scenes:
        d = {(s,a):lookup[g,p,s,a] for s in ('L','R') for a in ARMS}
        goal = dict(geometry=g,pose=p)
        for side, benchmark in [('R','fixed'),('L','raw3')]:
            for a in ARMS:
                goal[side+'_'+a+'_cm'] = d[side,a]['bend']
            goal[side+'_vs_goal_cm'] = d[side,'dense13']['bend'] - d[side,benchmark]['bend']
            goal[side+'_vs_matched_cm'] = d[side,'dense13']['bend'] - d[side,'matched3']['bend']
        goal['both'] = goal['R_vs_goal_cm'] < 0 and goal['L_vs_goal_cm'] <= 0
        goals.append(goal)
    write_rows(OUT/'stage_means_cm.csv',aggregates)
    write_rows(OUT/'mirrored_turn_goals.csv',goals)
    return items, aggregates, goals

def figure(agg):
    import matplotlib as mpl
    mpl.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.lines import Line2D
    from matplotlib.ticker import MaxNLocator
    import numpy as np
    font = '/System/Library/Fonts/Hiragino Sans GB.ttc'
    font_manager.fontManager.addfont(font)
    mpl.rcParams.update({'font.family':font_manager.FontProperties(fname=font).get_name(),
                         'axes.unicode_minus':False,'font.size':9,'pdf.fonttype':42,'axes.linewidth':.65})
    styles = {'dense13':('13 点对称 RL','#BC4C18','*',8.4),'matched3':('3 点对称 RL','#008B72','^',5.7),
              'raw3':('原 M-s04','#5D6C7A','o',5.3),'fixed':('Fixed-MPC','#126090','s',5.3)}
    labels = dict(primary='5.80 m · 1.00 m/s',holdout='5.55 m · 1.10 m/s',
                  tight='5.30 m · 1.25 m/s',wide='5.70 m · 0.85 m/s')
    fig, axes = plt.subplots(1,3,figsize=(10.6,4.65),sharey=True)
    positions = [(g,s) for g in GROUPS for s in ('L','R')]
    y = np.array([0,1,2.6,3.6,5.2,6.2,7.8,8.8])
    key = {(r['geometry'],r['side'],r['arm']):r for r in agg}
    for ax,phase,title in zip(axes,PHASES,['（a）上线','（b）稳定直线','（c）转弯及出弯恢复']):
        for a, offset in zip(ARMS,(-.27,-.09,.09,.27)):
            name,color,marker,size=styles[a]
            x=[key[g,s,a][phase] for g,s in positions]
            ax.plot(x,y+offset,ls='none',marker=marker,ms=size,mec=color,mfc=color if a=='dense13' else 'white',mew=1)
        for h in (1.8,4.4,7.0):
            ax.axhline(h,color='#CED5DA',lw=.6)
        ax.set_xlim(left=0)
        ax.xaxis.set_major_locator(MaxNLocator(5))
        ax.grid(axis='x',lw=.5,color='#E1E5E8')
        ax.set_axisbelow(True)
        ax.spines[['top','right','left']].set_visible(False)
        ax.tick_params(axis='y',length=0)
        ax.set_title(title,loc='left',size=11,pad=8)
        ax.set_xlabel('横向 RMS（cm）')
    side_names={'L':'左','R':'右'}
    axes[0].set_yticks(y,[labels[g]+'    '+side_names[s] for g,s in positions])
    axes[0].set_ylim(9.45,-.65)
    legend=[Line2D([],[],ls='none',marker=marker,ms=size,mec=c,mfc=c if a=='dense13' else 'white',label=name)
            for a,(name,c,marker,size) in styles.items()]
    fig.legend(handles=legend,ncol=4,frameon=False,loc='upper center',bbox_to_anchor=(.57,1.015))
    fig.subplots_adjust(left=.18,right=.985,top=.825,bottom=.14,wspace=.23)
    for ext in ('png','pdf'):
        fig.savefig(OUT/('phase_overview.'+ext),dpi=320,bbox_inches='tight',pad_inches=.085)
    plt.close(fig)

def main():
    rows, agg, goals = collect()
    figure(agg)
    metrics={}
    for label,groups in [('primary',['primary']),('prior_holdout',['holdout']),('fresh',['tight','wide']),('all',GROUPS)]:
        q=[v for v in goals if v['geometry'] in groups]
        staged={}
        for s in ('L','R'):
            staged[s]={}
            for a in ARMS:
                w=[r for r in rows if r['geometry'] in groups and (r['side'],r['arm'])==(s,a)]
                staged[s][a]={p:mean(r[p] for r in w) for p in PHASES}
        metrics[label]=dict(pairs=len(q),beats_fixed_right=sum(v['R_vs_goal_cm']<0 for v in q),
            preserves_original_left=sum(v['L_vs_goal_cm']<=0 for v in q),both=sum(v['both'] for v in q),
            beats_matched_left=sum(v['L_vs_matched_cm']<0 for v in q),
            beats_matched_right=sum(v['R_vs_matched_cm']<0 for v in q),stage_means=staged)
    metrics['dense_safety']={k:sum(r[k] for r in rows if r['arm']=='dense13') for k in ['completed','faults','fallbacks','violations']}
    (OUT/'summary.json').write_text(json.dumps(metrics,indent=2)+'\n')

if __name__=='__main__':
    main()
