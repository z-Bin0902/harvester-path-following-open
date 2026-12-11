"""Score the paired, uninterrupted native simulations. No controller code is imported."""
from pathlib import Path
import argparse, csv, json, math, sys
from collections import defaultdict
import numpy as np
from scipy.io import loadmat
from scipy.stats import binomtest

ROOT=Path(__file__).resolve().parents[2]
GROUPS={0:('E1','GJ','large','E4'),1:('E1',),2:('GJ','large'),3:('GJ','large'),4:('E4',)}
LABEL={'fixed':'Fixed-MPC','zero':'MHE-MPC only','one':'Passive online RL only','half':'50% RL', 'three':'Three-error rule',
       'schedule':'Surveyed handoff','dynamic':'Causal shared control','probe':'Online RL + cold probe','model':'Archived model RL','critic':'Archived value RL'}
COLORS={'dynamic':'#166154','probe':'#b34b38','one':'#7862a0','zero':'#315889','fixed':'#7c827f','half':'#b88600','three':'#bb6431','schedule':'#51889c','model':'#bb6431','critic':'#7862a0'}
def rms(x):
    a=np.asarray(x);return float(np.sqrt(np.mean(a*a))) if a.size else math.nan
def finite(x):return np.asarray(x)[np.isfinite(x)]
def stat(x,op):
    a=finite(x);return float(op(a)) if a.size else math.nan
def p95(x):return stat(x,lambda y:np.percentile(y,95))
def mean(x):return stat(x,np.mean)
def maximum(x):return stat(x,np.max)
def write_csv(path,rows):
    if not rows:return
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def clean(x):
    if isinstance(x,dict):return {k:clean(v) for k,v in x.items()}
    if isinstance(x,list):return [clean(v) for v in x]
    if isinstance(x,(np.bool_,bool)):return bool(x)
    if isinstance(x,(np.integer,int)):return int(x)
    if isinstance(x,(float,np.floating)):return float(x) if np.isfinite(x) else None
    return x
def save_json(f,x):f.write_text(json.dumps(clean(x),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def trace_data(file):
    d=loadmat(file,simplify_cells=True)
    z=dict(zip(d['names'],np.atleast_2d(d['trace']).T))
    return z,np.asarray(d['gates']).reshape(-1,4),d['reference'],np.asarray(d['forks']).reshape(-1,7)
def elapsed_band(t,e):
    # Include both boundaries of the six-second window. Require at least one elapsed second.
    if len(t)<2 or t[-1]-t[0]<6-1e-7:return math.nan
    outside=np.flatnonzero(np.abs(e)>.05+1e-13);j=(outside[-1]+1) if outside.size else 0
    return float(t[j]-t[0]) if j<len(t) and t[-1]-t[j]>=1-1e-8 else math.nan
def score(job,folder):
    z,gates,ref,forks=trace_data(folder/'trajectory.mat');r=json.loads((folder/'outcome.json').read_text())
    t=z['t'];s=z['station'];e=z['ey'];cm=100*e;arm=job['arm'];case=job['case'];family=job['family'];is_track=family=='E4'
    key={k:job[k] for k in ('family','scene','seed','arm')};rows=[];fork_rows=[];findings=[]
    limits=1.05 if is_track else np.deg2rad(32);cold=t<=6+1e-8
    masks={k:np.zeros(len(e),dtype=bool) for k in ('turn','arc','switch','exit')}
    for j,(start,arc0,arc1,stop) in enumerate(gates,1):
        turn=(s>=start)&(s<stop);arc=(s>=arc0)&(s<arc1)
        hit=np.flatnonzero(s>=stop-1e-10);window=np.zeros(len(t),dtype=bool);delay=math.nan
        if hit.size:
            at=t[hit[0]];window=(t>=at-1e-8)&(t<=at+6+1e-8);delay=elapsed_band(t[window],e[window])
        masks['turn']|=turn;masks['arc']|=arc;masks['exit']|=window
        if case.get('path')=='compound_omega':
            ramp=2*case['geometry']['transitionLength']
            masks['switch']|=((s>=arc0-ramp)&(s<arc0))|((s>=arc1)&(s<arc1+ramp))
        rows.append(dict(key,turn=j,turn_entry_m=start,arc_entry_m=arc0,arc_exit_m=arc1,turn_exit_m=stop,
            reached_arc=bool(np.any(arc)),covered_arc=bool(np.any(s>=arc1-1e-8)),complete_turn=bool(hit.size),
            turn_RMS_cm=rms(cm[turn]),turn_peak_cm=maximum(abs(cm[turn])),arc_RMS_cm=rms(cm[arc]),arc_peak_cm=maximum(abs(cm[arc])),
            exit_window_complete=bool(hit.size and t[window][-1]-t[window][0]>=6-1e-7),exit_RMS_cm=rms(cm[window]),
            exit_peak_cm=maximum(abs(cm[window])),return_s=delay,retained=int(np.isfinite(delay))))
    for start in np.unique(forks[:,0]):
        fork=forks[forks[:,0]==start];dist=fork[:,2];keep=(t>=start-1e-8)&(t<=start+6+1e-8)
        valid=len(fork)==31 and np.count_nonzero(keep)==31 and np.allclose(t[keep],fork[:,1],atol=1e-8)
        delta=100*(rms(e[keep])-rms(fork[:,4])) if valid else math.nan
        fork_rows.append(dict(key,event_s=start,event='load' if start==40 else 'unload',complete=valid,
            actual_RMS_cm=rms(cm[keep]),no_step_RMS_cm=100*rms(fork[:,4]),delta_RMS_cm=delta))
    ret=sum(a['retained'] for a in rows);alpha=z['alpha'];u=z['command'];up=z['uPrev'];fresh=np.isfinite(z['uBase'])&np.isfinite(z['uRL'])
    mix=np.abs(u[fresh]-((1-alpha[fresh])*z['uBase'][fresh]+alpha[fresh]*z['uRL'][fresh]))
    faults={'amplitude':np.abs(u)>limits+1e-12,'slew':np.abs(u-up)>limits/10+1e-12,
            'plant_echo':z['echoError']>1e-12,'MPC_fallback':z['fallback']>0,'MHE_invalid':z['mheValid']==0,
            'plant_invalid':z['plantValid']==0,'RL_invalid':z['rlValid']==0}
    if arm=='dynamic':
        faults['alpha_slew']=np.abs(np.diff(alpha,prepend=0))>.15+1e-12
        faults['warm_authority']=(z['transitions']<=20)&(alpha!=0)
    for typ,mask in faults.items():
        for j in np.flatnonzero(mask):findings.append(dict(key,type=typ,t_s=t[j],station_m=s[j],command=u[j],previous=up[j]))
    if not r['complete']:findings.append(dict(key,type=r['stop'],t_s=t[-1],station_m=s[-1],command=u[-1],previous=up[-1]))
    sample=np.flatnonzero(alpha>.05);bad=np.flatnonzero(cold & ((np.abs(e)>2)|(np.abs(z['heading'])>np.pi/2)))
    cold_failure=bool((r['stop'] in ('LEFT_PATH','PLANT_INVALID')) and t[-1]<=6+1e-8)
    stable=~(cold|masks['turn']|masks['exit']);base=z['mheMs'];full=z['totalMs']
    if max(np.abs(np.diff(t)-.2),default=0)>1e-7:raise ValueError(f'Tick discontinuity: {key}')
    if np.max(np.abs(up[1:]-u[:-1]),initial=0)>1e-12:raise ValueError(f'Actuation history mismatch: {key}')
    returned=dict(key,complete=int(r['complete']),stop=r['stop'],ticks=len(t),duration_s=t[-1],planned_exits=len(rows),retained=ret,
       observed_turns=sum(a['complete_turn'] for a in rows),covered_arcs=sum(a['covered_arc'] for a in rows),cold_failure=int(cold_failure),
       cold_threshold_samples=len(bad),initial_RMS_cm=rms(cm[t<6-1e-9]),cold_peak_cm=maximum(abs(cm[cold])),whole_RMS_cm=rms(cm),
       whole_peak_cm=maximum(abs(cm)),stable_RMS_cm=rms(cm[stable]),switch_RMS_cm=rms(cm[masks['switch']]),arc_RMS_cm=rms(cm[masks['arc']]),
       turn_RMS_cm=rms(cm[masks['turn']]),turn_peak_cm=maximum(abs(cm[masks['turn']])),exit_RMS_cm=rms(cm[masks['exit']]),
       exit_time_median_s=stat([a['return_s'] for a in rows],np.median),unlock_5pct_s=t[sample[0]] if sample.size else math.nan,
       authority_max=maximum(alpha),samples_before_6s=int(sum(cold)),model_updates=maximum(z['modelUpdates']),value_updates=maximum(z['valueUpdates']),
       mix_error=maximum(mix),echo_error=maximum(z['echoError']),amplitude_violations=int(sum(faults['amplitude'])),
       slew_violations=int(sum(faults['slew'])),alpha_slew_violations=int(sum(faults.get('alpha_slew',[]))),warm_violations=int(sum(faults.get('warm_authority',[]))),
       fallbacks=int(sum(faults['MPC_fallback'])),mhe_invalid=int(sum(faults['MHE_invalid'])),rl_invalid=int(sum(faults['RL_invalid'])),
       total_p95_ms=p95(full),total_max_ms=maximum(full),above_50ms=int(sum(full>50)),deadline_misses=int(sum(full>200)),mhe_p95_ms=p95(base),mhe_max_ms=maximum(base),mhe_over15=int(sum(base>15)),
       load_delta_cm=mean([f['delta_RMS_cm'] for f in fork_rows if f['event']=='load']),fix_lost_ticks=int(sum(z['fix']==0)))
    timing=finite(full),finite(base)
    return returned,rows,fork_rows,findings,timing
def group_rows(cases,clocks):
    groups=defaultdict(list)
    for r in cases:
        setting=('shock' if r['scene'].endswith('_shock') else 'adverse') if r['family']=='E4' else r['family']
        groups[setting,r['arm']].append(r)
    out=[]
    for (setting,arm),rs in groups.items():
        g=dict(group=setting,arm=arm,planned=len(rs),complete=sum(r['complete'] for r in rs),planned_exits=sum(r['planned_exits'] for r in rs),
               retained=sum(r['retained'] for r in rs),covered_arcs=sum(r['covered_arcs'] for r in rs),
               cold_failures=sum(r['cold_failure'] for r in rs),cold_threshold_ticks=sum(r['cold_threshold_samples'] for r in rs))
        for k in ('initial_RMS_cm','whole_RMS_cm','stable_RMS_cm','switch_RMS_cm','arc_RMS_cm','turn_RMS_cm','exit_RMS_cm','load_delta_cm'):
            g[k]=mean([r[k] for r in rs])
        g['peak_cm']=maximum([r['turn_peak_cm'] for r in rs]);g['worst_cold_peak_cm']=maximum([r['cold_peak_cm'] for r in rs])
        g['unlock_5pct_median_s']=stat([r['unlock_5pct_s'] for r in rs],np.median);g['unlocked_runs']=sum(np.isfinite(r['unlock_5pct_s']) for r in rs)
        for k in ('ticks','above_50ms','mhe_over15','deadline_misses','fallbacks','mhe_invalid','rl_invalid','amplitude_violations','slew_violations','alpha_slew_violations','warm_violations'):
            g[k]=sum(r[k] for r in rs)
        pairs=[clocks[(r['family'],r['scene'],r['seed'],arm)] for r in rs]
        g['total_p95_ms']=p95(np.concatenate([v[0] for v in pairs]));g['mhe_p95_ms']=p95(np.concatenate([v[1] for v in pairs]))
        g['mhe_max_ms']=maximum([r['mhe_max_ms'] for r in rs]);g['max_echo_error']=maximum([r['echo_error'] for r in rs]);g['max_mix_error']=maximum([r['mix_error'] for r in rs]);out.append(g)
    return out
def paired_exits(cases):
    out=[]
    for suffix in ('adverse','shock'):
        xs=[r for r in cases if r['family']=='E4' and r['scene'].endswith(suffix)]
        for comparator in ('model','critic','zero'):
            rows=[]
            for name in sorted({r['scene'] for r in xs}):
                own=[r for r in xs if r['scene']==name and r['arm']=='dynamic']
                other=[r for r in xs if r['scene']==name and r['arm']==comparator]
                if not own or not other:continue
                assert sorted(r['seed'] for r in own)==sorted(r['seed'] for r in other)
                rows.append(sum(r['retained'] for r in own)-sum(r['retained'] for r in other))
            if rows:
                pos=sum(x>0 for x in rows);neg=sum(x<0 for x in rows)
                out.append(dict(environment=suffix,baseline=comparator,roads=len(rows),gain_exits=sum(rows),improved_roads=pos,
                    worse_roads=neg,tied_roads=len(rows)-pos-neg,sign_test_p=binomtest(pos,pos+neg).pvalue if pos+neg else 1,
                    route_differences='/'.join(map(str,rows))))
    return out
def main():
    ap=argparse.ArgumentParser();ap.add_argument('output',type=Path);ap.add_argument('experiment',type=int,choices=GROUPS)
    args=ap.parse_args();base=args.output.resolve();scope=GROUPS[args.experiment];proto=json.loads((Path(__file__).with_name('protocol.json')).read_text())
    jobs=[j for j in proto['jobs'] if j['family'] in scope];cases=[];turn=[];fork=[];issues=[];clocks={}
    for j in jobs:
        folder=base/'runs'/j['family']/j['scene']/str(j['seed'])/j['arm']
        if not (folder/'outcome.json').exists():raise SystemExit(f'Missing planned outcome: {folder}')
        a,b,c,d,times=score(j,folder);cases.append(a);turn.extend(b);fork.extend(c);issues.extend(d)
        clocks[j['family'],j['scene'],j['seed'],j['arm']]=times
    dest=base/('summary' if args.experiment==0 else 'E'+str(args.experiment));dest.mkdir(exist_ok=True)
    groups=group_rows(cases,clocks)
    for name,rows in [('cases',cases),('turns',turn),('load_counterfactuals',fork),('incidents',issues),('groups',groups),('paired_exits',paired_exits(cases))]:
        write_csv(dest/(name+'.csv'),rows)
    save_json(dest/'summary.json',dict(registered=len(jobs),groups=groups,paired_exits=paired_exits(cases)))
    from plot_shared import generate
    generate(base,dest,scope,jobs)
    print(f'{len(cases)} completed run records including failures, {len(turn)} planned exits; results in {dest}')
if __name__=='__main__':main()
