"""Reconstruct signed header errors at 100 Hz from physical position and the local path."""
import csv
from functools import lru_cache
from hashlib import sha256
from itertools import product
import json
from pathlib import Path
import sys

import h5py
import numpy as np

ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'results/dualtrack_20261208'
sys.path.insert(0,str(ROOT/'tests/pooled_omega'))
from train_pool import crossed, lasting_return


def readjson(file):return json.loads(file.read_text())


def csvwrite(path,rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)


@lru_cache(None)
def road(tag):
    d=OUT/'roads'/tag
    return np.loadtxt(d/'reference.csv',delimiter=','),np.loadtxt(d/'turns.csv',delimiter=',')


def saved(path,names):
    with h5py.File(path) as f:
        g=f['record'];a={}
        for k in names:
            v=g[k][:].T
            if k in ('arm','mode','finish'):a[k]=''.join(chr(int(x)) for x in v.ravel())
            elif k in ('t','fix'):a[k]=v.ravel()
            elif k in ('road','seed','turns'):a[k]=int(v.item())
            elif v.size==1:a[k]=v.item()
            else:a[k]=v
    return a


def project(fine,station_hint,ref):
    # The hint selects the correct branch on adjacent rows. The true position
    # determines the nearest segment and its fractional station independently.
    mid=np.clip(np.searchsorted(ref[:,0],station_hint)-1,0,len(ref)-2)
    best=np.full(len(fine),np.inf);best_s=np.zeros(len(fine));signed=np.zeros(len(fine))
    winner=np.zeros(len(fine),int)
    for offset in range(-7,8):
        i=np.clip(mid+offset,0,len(ref)-2);u=ref[i];delta=ref[i+1]-u
        x=fine[:,1]-u[:,1];y=fine[:,2]-u[:,2]
        frac=np.clip((x*delta[:,1]+y*delta[:,2])/(delta[:,1]**2+delta[:,2]**2),0,1)
        rx=x-frac*delta[:,1];ry=y-frac*delta[:,2];d=rx**2+ry**2;mask=d<best
        head=u[:,3]+frac*delta[:,3];best[mask]=d[mask];winner[mask]=i[mask]
        best_s[mask]=(u[:,0]+frac*delta[:,0])[mask];signed[mask]=(ry*np.cos(head)-rx*np.sin(head))[mask]
    assert not np.any((abs(winner-mid)==7)&(winner>0)&(winner<len(ref)-2)), 'Projection hit edge of local window'
    return best_s,signed*100.


def cm_rms(x):return float(np.sqrt(np.mean(x*x))) if len(x) else None


def score(path,reference=None):
    a=saved(path,['arm','mode','road','seed','turns','finish','complete','fallback','t','state','rawNav','measured','cmd','fix','fine','field','projection','contact','policyLog'])
    tag=f"r{a['road']}_{a['turns']}";ref,gates=road(tag) if reference is None else reference
    t=a['t'];ft=a['fine'][:,0];hint=np.interp(ft,t,a['projection'][:,0])
    s,e=project(a['fine'],hint,ref);actual=a['cmd'];rates=np.diff(np.vstack(([2.,2.],actual)),axis=0)/.2
    mid=actual.mean(axis=1);diff=(actual[:,1]-actual[:,0])/2
    violations=int(np.count_nonzero((actual<.25-1e-8)|(actual>3.75+1e-8))+
                   np.count_nonzero(abs(rates)>.975+1e-8)+np.count_nonzero(abs(diff)>1.05+1e-8)+
                   np.count_nonzero(abs(np.diff(np.r_[0.,diff]))/.2>.525+1e-8)+np.count_nonzero(abs(np.diff(np.r_[2.,mid]))/.2>.45+1e-8))
    echo=float(np.max(abs(actual-a['contact'][:,8:10])))
    assert echo<1e-11 and np.max(a['contact'][:,6])<1+1e-9
    assert np.max(abs(diff-a['policyLog'][:,4]))<1e-9 and np.max(abs(mid-a['policyLog'][:,5]))<1e-9
    ix=np.rint(t/.01).astype(int)
    assert np.allclose(ft[ix],t,atol=1e-8) and np.allclose(a['fine'][ix,1:3],a['rawNav'][:,:2],atol=1e-9)
    assert np.max(abs(s[ix]-a['projection'][:,0]))<1e-5 and np.max(abs(e[ix]-100*a['projection'][:,1]))<2e-5
    base=dict(road=a['road'],turns=a['turns'],mode=a['mode'],arm=a['arm'],seed=a['seed'])
    turns=[];arc_mask=np.zeros(len(s),bool);window_ok=[]
    for j,(entry,ain,aout,exit_s,radius,spacing) in enumerate(gates,1):
        tin=crossed(ft,s,entry);tout=crossed(ft,s,exit_s);longout=crossed(ft,s,aout)
        use=(s>=ain)&(s<aout);full=(s>=entry)&(s<exit_s)
        arc_mask|=use;recovery=lasting_return(ft,e,tout)
        ar=cm_rms(e[use]) if longout is not None else None
        turns.append(dict(**base,turn=j,entry_m=entry,long_in_m=ain,long_out_m=aout,exit_m=exit_s,radius_m=radius,entry_s=tin,exit_s=tout,
                     turn_rms_cm=cm_rms(e[full]) if tout is not None else None,peak_cm=float(np.max(abs(e[full]))) if tout is not None else None,
                     long_rms_cm=ar,observed=bool(recovery['exit_observed']),retained=bool(recovery['retained']),return_s=recovery['retained_s']))
        window_ok.append(ar is not None and ar<=15 and bool(recovery['retained']))
    whole=cm_rms(e);complete=bool(a['complete']);fallback=int(a['fallback'])
    row=dict(**base,complete=complete,accepted=bool(complete and whole<=15 and all(window_ok) and violations==0 and fallback==0),
             termination=a['finish'],rms_cm=whole if complete else None,observed_rms_cm=whole,
             arc_cm=cm_rms(e[arc_mask]) if complete else None,peak_observed_cm=float(np.max(abs(e))),progress=min(1.,max(s)/ref[-1,0]),
             retained=sum(z['retained'] for z in turns),observed_exits=sum(z['observed'] for z in turns),planned_exits=len(turns),
             poor_arc=sum(z['long_rms_cm'] is not None and z['long_rms_cm']>15 for z in turns),
             missed_band=sum(z['observed'] and not z['retained'] for z in turns),
             seconds=t[-1],updates=int(a['policyLog'][-1,6]),samples=int(a['policyLog'][-1,7]),actual_speed_mps=float(np.mean(a['rawNav'][:,3])),
             no_fix_seconds=.2*int(np.count_nonzero(~a['fix'].astype(bool))),max_slip_mps=float(np.max(abs(a['contact'][:,:2]))),
             saturated_differential_fraction=float(np.mean(abs(diff)>1.05*.98)),
             violations=violations,fallback=fallback,max_echo_error=echo,source=str(path.relative_to(OUT)))
    # Compact traces are retained in RAM only to test paired input histories.
    prefix=np.column_stack((t,a['state'],a['measured'],actual,a['field'],a['policyLog'][:,4:8]))
    gate2=turns[1]['exit_s']
    return row,turns,prefix[:np.searchsorted(t,(gate2+6. if gate2 is not None else t[-1])+1e-8)],prefix[t<=20+1e-8]


def avg(rows,key):
    values=[r[key] for r in rows if r[key] is not None]
    return float(np.mean(values)) if values else None


def group(rr):
    return dict(runs=len(rr),complete=sum(r['complete'] for r in rr),accepted=sum(r['accepted'] for r in rr),
          rms_cm=avg(rr,'rms_cm'),arc_cm=avg(rr,'arc_cm'),retained=sum(r['retained'] for r in rr),
          observed=sum(r['observed_exits'] for r in rr),planned=sum(r['planned_exits'] for r in rr),
          mean_progress=avg(rr,'progress'),all_observed_rms_cm=avg(rr,'observed_rms_cm'),actual_speed_mps=avg(rr,'actual_speed_mps'),
          near_limit=avg(rr,'saturated_differential_fraction'),no_fix_seconds=avg(rr,'no_fix_seconds'),
          over_threshold_arcs=sum(r['poor_arc'] for r in rr),observed_exit_misses=sum(r['missed_band'] for r in rr))


def analyze():
    p=readjson(OUT/'protocol.json');rows=[];turns=[];prefixes={};short_prefixes={}
    formal=list(product(p['evaluation_geometries'],p['route_lengths'],p['models'],p['arms'],p['initialization_seeds']))
    diagnostic=list(product(p['evaluation_geometries'],[6],['soil_only','nav_only'],['online','io'],p['initialization_seeds'][:1]))
    for stage,configs in [('runs',formal),('diagnostic',diagnostic)]:
        for g,n,mode,arm,seed in configs:
            path=OUT/stage/f'r{g}_{n}'/mode/arm/str(seed)/'run.mat'
            if not path.is_file():
                err=path.with_name('error.json')
                if not err.exists():raise FileNotFoundError(path)
                # Numeric exceptions are retained. Physical failures already carry complete tick histories.
                detail=readjson(err);raise RuntimeError('Native exception requires documented partial-trace scoring: '+str(detail))
            row,tt,first,initial=score(path);row['stage']=stage;rows.append(row);turns.extend(tt)
            if stage=='runs':
                prefixes[g,n,mode,arm,seed]=first;short_prefixes[g,n,mode,arm,seed]=initial
    equal_lengths=0;equal_freeze=0;maxlen=0.;maxbudget=0.
    for g,mode,arm,seed in product(p['evaluation_geometries'],p['models'],p['arms'],p['initialization_seeds']):
        a=prefixes[g,2,mode,arm,seed];b=prefixes[g,6,mode,arm,seed]
        assert a.shape==b.shape,(g,mode,arm,seed,a.shape,b.shape)
        diff=float(np.max(abs(a-b)));assert diff<1e-8,(g,mode,arm,seed,diff)
        maxlen=max(maxlen,diff);equal_lengths+=1
    for g,n,mode,seed,(a,b) in product(p['evaluation_geometries'],p['route_lengths'],p['models'],p['initialization_seeds'],[('online','freeze20'),('io','io20')]):
        x=short_prefixes[g,n,mode,a,seed];y=short_prefixes[g,n,mode,b,seed]
        assert x.shape==y.shape;diff=float(np.max(abs(x-y)));assert diff<1e-9
        maxbudget=max(maxbudget,diff);equal_freeze+=1
    counts=[]
    for n,mode,arm in product(p['route_lengths'],p['models'],p['arms']):
        rr=[r for r in rows if r['turns']==n and r['mode']==mode and r['arm']==arm]
        counts.append(dict(turns=n,mode=mode,arm=arm,**group(rr)))
    effects=[]
    for mode,arm in product(['mechanical','soil_only','nav_only','adverse'],['online','io']):
        ss=[r for r in rows if r['turns']==6 and r['mode']==mode and r['arm']==arm and r['seed']==p['initialization_seeds'][0]]
        effects.append(dict(mode=mode,arm=arm,**group(ss)))
    directory=OUT/'scores';csvwrite(directory/'逐场成绩.csv',rows);csvwrite(directory/'逐弯成绩.csv',turns)
    csvwrite(directory/'主试验汇总.csv',counts);csvwrite(directory/'环境拆分.csv',effects)
    check=dict(formal=len(formal),diagnostic=len(diagnostic),physical_early_stops=sum(not r['complete'] for r in rows),
         numeric_errors=len(list((OUT/'runs').rglob('error.json')))+len(list((OUT/'diagnostic').rglob('error.json'))),
         command_violations=sum(r['violations'] for r in rows),fallbacks=sum(r['fallback'] for r in rows),
         maximum_input_echo_error=max(r['max_echo_error'] for r in rows),
         short_long_prefix_pairs=equal_lengths,short_long_prefix_max_abs=maxlen,
         learning_budget_pairs=equal_freeze,budget_prefix_max_abs=maxbudget,
         source_digest_record=sha256((OUT/'implementation_lock.json').read_bytes()).hexdigest())
    (OUT/'score_verification.json').write_text(json.dumps(check,indent=2)+'\n')
    return rows,turns,counts,effects


if __name__=='__main__':analyze()
