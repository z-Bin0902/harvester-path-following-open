"""Score all arms from real closed-loop traces with the locked original V2 metrics."""
from run import HERE, inputs, folder, Path, sha, json, sys
import numpy as np
import pandas as pd
from scipy.io import loadmat
if not __debug__:raise RuntimeError('Keep checks enabled.')
S=HERE/'summary'
MAIN=['fixed','mhe','freeze10','online']; EXTRA=['freeze30','freeze60','half','half10']
ALL=MAIN+EXTRA
def write(name,a):
    df=pd.DataFrame(a)
    df.to_csv(S/(name+'.csv'),index=False,encoding='utf-8-sig',float_format='%.12g')
    return df
def load(job,p):
    dr=folder(job,p)
    d=loadmat(dr/'trajectory.mat',simplify_cells=True,variable_names=['trace','names','gates','reference','noise','rawNav','fieldLog','paramsLog','veh','forks'])
    return d,json.loads((dr/'outcome.json').read_text())
def same(a,b):np.testing.assert_array_equal(a,b)
def close(a,b):np.testing.assert_allclose(a,b,rtol=0,atol=1e-11)
def rms(x):return float(np.sqrt(np.mean(x*x))) if len(x) else np.nan
def audit(job,d,r,ref):
    m=job['mode'];q=d['trace'];z=dict(zip(d['names'],q.T))
    n=len(q);t=np.arange(n);p=d['paramsLog'];x,y=ref['online']
    assert all(r[k]==v for k,v in job.items()) and r['ticks']==n and not r['probe'] and not r['bad_nav']
    same(r['change_s'],y['change_s']);same(d['reference'],x['reference']);same(d['gates'],x['gates']);assert d['veh']==x['veh']
    k=min(n,len(x['noise']));same(d['noise'][:k],x['noise'][:k]);same(d['rawNav'][0],x['rawNav'][0])
    nav=np.column_stack([z[s+'Meas'] for s in ('x','y','psi','v','lat','yaw','left','right')])
    close(nav,d['rawNav']+d['noise']*[.004,.004,.0014,.008,.008,.002,.004,.004])
    a,b=np.rint(np.array(r['change_s'])*5).astype(int)
    same(z['loadKg'],200+1900*((t>=a)&(t<b)));same(z['fix'],1);same(z['plantValid'],1)
    same(z['x'],d['rawNav'][:,0]);same(z['y'],d['rawNav'][:,1]);same(z['transitions'],t)
    close(z['t'],t/5);close(z['echoError'],0);same(z['uPrev'],np.r_[0,z['command'][:-1]])
    close((z['rightCmd']-z['leftCmd'])/2,z['command']);same(z['commandRate'],z['command']-z['uPrev'])
    assert np.abs(z['command']).max()<=1.05+1e-12 and np.abs(z['commandRate']).max()<=.105+1e-12
    assert np.isfinite(z['ey']).all() and np.isfinite(z['heading']).all()
    assert abs(np.diff(z['alpha'])).max()<=.15+1e-12 and z['alpha'].min()>=0 and z['alpha'].max()<=1
    same(z['alpha'][:21],0)
    if m in ['fixed','mhe']:
        same(z['alpha'],0);same(z['command'],z['uBase']);same(z['modelUpdates'],0);same(z['valueUpdates'],0)
        same(z['learning'],0);assert np.isnan(z['uRL']).all()
    else:
        close(z['command'],z['uBase']*(1-z['alpha'])+z['uRL']*z['alpha'])
        if m in ['half','half10']:close(z['alpha'],np.clip(.15*(t-20),0,.5))
    if m=='fixed':
        same(p[:,34],.85);same(p[:,35],0)
    ticks=0;match=''
    if m in ['mhe','fixed']:
        ticks=n if m=='mhe' else 1;match='mpc'
        o,g=ref[match]
        if m=='mhe':assert r['ticks']==g['ticks'] and r['stop']==g['stop']
        for field in ['noise','rawNav','fieldLog']:same(d[field][:ticks],o[field][:ticks])
        same(p[:ticks,34:36],o['paramsLog'][:ticks,34:36])
        f=np.isin(d['names'],'t station ey heading x y refX refY measEy measHeading fix uPrev uBase alpha command actual echoError loadKg v yaw leftCmd rightCmd commandRate latMeas yawMeas xMeas yMeas psiMeas vMeas leftMeas rightMeas kMeas'.split())
        same(q[:ticks,f],o['trace'][:ticks,f])
    else:
        B=dict(freeze10=50,freeze30=150,freeze60=300,half10=50).get(m,n)
        same(z['modelUpdates'],np.minimum(t,B)//10);same(z['valueUpdates'],np.maximum(0,np.minimum(t,B)//10-3))
        same(z['learning'],t<=B)
        if B<n:
            ticks=B+1;match='half' if m=='half10' else 'online'
            o,g=ref[match]
            f=~np.isin(d['names'],['controlMs','totalMs','mheMs'])
            same(q[:ticks,f],o['trace'][:ticks,f])
            for field in ['noise','rawNav','fieldLog','paramsLog']:same(d[field][:ticks],o[field][:ticks])
            assert not np.any(p[B:,:34]!=p[B,:34])
            assert np.any(p[B:,34:36]!=p[B,34:36]) and np.any(p[B:,36:]!=p[B,36:])
    return dict(job,ticks=n,matched=match,verified_rows=ticks,fix_lost=sum(z['fix']<1),fallbacks=sum(z['fallback']>0),
        over200ms=sum(z['controlMs']>200),max_ms=max(z['controlMs']),max_abs_command_m_s=max(abs(z['command'])),
        max_abs_increment_m_s=max(abs(z['commandRate'])),at_amplitude_limit_frac=np.mean(abs(z['command'])>=1.05-1e-10))
def compare(project):
    n=project/'experiments/normal_measurement_v2';plan=inputs(project)
    sys.path.insert(0,str(n))
    from score import metrics,shocks
    S.mkdir(exist_ok=True)
    idx=[];runs=[];turns=[];checks=[];events=[];p_rows=[];budget=[];summary=[];stage=[]
    for j in plan[:24]:
        ref={m:load(dict(j,mode=m),n) for m in ['online','mpc','freeze10','half']}
        for m in ALL:
            k=dict(j,mode=m);src=n if m in ref else HERE;loc=folder(k,src)
            d,r=ref[m] if m in ref else load(k,src)
            checks.append(audit(k,d,r,ref))
            idx.append(dict(k,from_study='normal_measurement_v2' if m in ref else 'fourway',trajectory=str((loc/'trajectory.mat').relative_to(src)),
                mat_sha256=sha(loc/'trajectory.mat'),outcome=str((loc/'outcome.json').relative_to(src)),json_sha256=sha(loc/'outcome.json')))
            row,ts=metrics(k,d,r);turns+=ts
            ev,_,st=shocks(k,d,r);events+=ev;stage+=st
            e=d['trace'][:,2]*100;pos=d['trace'][:,1]
            arc2=np.logical_or.reduce([(pos>=b)&(pos<c) for _,b,c,_ in d['gates'][1:]])
            late=(pos>=d['gates'][1,0])&(pos<d['gates'][-1,3])
            row.update(late_arc_RMS_cm=rms(e[arc2]),late_total_RMS_cm=rms(e[late]),late_joint=sum(a['joint'] for a in ts[1:]),
                all_late=int(all(a['joint'] for a in ts[1:])),exit1_s=ts[0]['exit_s'],arc1_RMS_cm=ts[0]['arc_RMS_cm'],
                absP95_cm=np.percentile(abs(e),95),mean_abs_change_m_s=np.mean(abs(d['trace'][:,45])),
                at_limit_steps=sum(abs(d['trace'][:,15])>=1.05-1e-10))
            assert len(ts)==6
            if m in ['online','freeze60']:
                assert ts[0]['verified_s']<60 and pos[300]<d['gates'][1,0]
            runs.append(row)
    cases=write('cases',runs);ts=write('turns',turns);sh=write('shocks',events)
    checks=write('checks',checks);write('evidence',idx);write('stages',stage)
    assert len(cases)==192 and len(ts)==1152
    agg=[]
    for co,df in cases.groupby('cohort',sort=False):
        shared=set(df[df['mode'].isin(MAIN)].groupby(['route','seed']).complete.min().loc[lambda c:c==1].index)
        for m in ALL:
            group=df[df['mode']==m];complete=group[group.complete==1];common=group[[v in shared for v in zip(group.route,group.seed)]]
            s=sh[(sh.cohort==co)&(sh['mode']==m)]
            stats=dict(cohort=co,mode=m,n=len(group),complete=len(complete),planned=6*len(group),observed=group.observed_windows.sum(),
                returned=group.retained.sum(),joint=group.joint.sum(),first=group.first_turn.sum(),six=group.all_turns.sum(),late_joint=group.late_joint.sum(),
                all_late=group.all_late.sum(),median_first_confirm_s=group.first_joint_s.median() if group.any_turn.any() else np.nan,ever=group.any_turn.sum(),
                full_mean_cm=complete.whole_RMS_cm.mean(),common_n=len(common),common_mean_cm=common.whole_RMS_cm.mean(),common_arc_cm=common.arc_RMS_cm.mean(),
                peak_cm=max(group.whole_peak_cm),mean_peak_cm=group.whole_peak_cm.mean(),first_arc_cm=group.arc1_RMS_cm.mean(),
                loaded=s[s.event=='load'].retained.sum(),unloaded=s[s.event=='unload'].retained.sum())
            for f in ['whole_RMS_cm','arc_RMS_cm','late_arc_RMS_cm','late_total_RMS_cm','exit_RMS_cm','absP95_cm','mean_abs_change_m_s']:
                stats[f]=group[f].mean()
            summary.append(stats)
        for a,b in [('online','freeze10'),('online','mhe'),('mhe','fixed'),('online','fixed'),('online','freeze30'),('online','freeze60'),('online','half'),('half','half10'),('freeze10','half10'),('freeze10','mhe')]:
            for (r,s),q in df.groupby(['route','seed']):
                pair=q.set_index('mode');x,y=pair.loc[a],pair.loc[b]
                both=int(x.complete*y.complete)
                item=dict(cohort=co,route=r,seed=s,A=a,B=b,both=both,completed_A=x.complete,completed_B=y.complete,returned_delta=x.retained-y.retained,joint_delta=x.joint-y.joint)
                for f in ['whole_RMS_cm','arc_RMS_cm','late_arc_RMS_cm','whole_peak_cm','late_total_RMS_cm']:
                    item[f]=x[f]-y[f] if both else np.nan
                p_rows.append(item)
    pairs=write('pairs',p_rows);sm=write('groups',summary)
    for (c,a,b),q in pairs.groupby(['cohort','A','B'],sort=False):
        for dim in ('all','route','seed'):
            for val,sub in ([('all',q)] if dim=='all' else q.groupby(dim)):
                ok=sub[sub.both==1];delta=ok.whole_RMS_cm
                agg.append(dict(cohort=c,A=a,B=b,by=dim,group=val,n=len(sub),both=len(ok),lower=(delta< -1e-10).sum(),higher=(delta>1e-10).sum(),
                    mean_cm=delta.mean(),median_cm=delta.median(),late_arc_cm=ok.late_arc_RMS_cm.mean(),late_wins=(ok.late_arc_RMS_cm< -1e-10).sum(),
                    returned_delta=sub.returned_delta.sum(),joint_delta=sub.joint_delta.sum()))
    ga=write('pair_groups',agg)
    facts=dict(new_runs=len(plan),base_runs=72,verified_mhe_replays=24,verified_mhe_points=int(checks[checks['mode']=='mhe'].verified_rows.sum()),
        verified_budget_prefixes=int(checks['mode'].isin(['freeze10','freeze30','freeze60','half10']).sum()),
        scored_runs=len(cases),completed=int(cases.complete.sum()),ticks=int(checks.ticks.sum()),fix_losses=int(checks.fix_lost.sum()),
        fallbacks=int(checks.fallbacks.sum()),over200ms=int(checks.over200ms.sum()),new_ticks=int(checks[~checks['mode'].isin(['online','half','freeze10'])].ticks.sum()))
    (S/'audit.json').write_text(json.dumps(facts,indent=2)+'\n')
    print(sm[['cohort','mode','complete','whole_RMS_cm','common_n','common_mean_cm','arc_RMS_cm','peak_cm','returned','joint','first','six','late_arc_RMS_cm','late_joint','all_late','loaded','unloaded']].round(3).to_string(index=False))
    print(ga[ga['by']=='all'].round(3).to_string(index=False))
    print(facts)
if __name__=='__main__':compare(Path(sys.argv[1]).expanduser().resolve())
