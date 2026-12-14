"""Read raw trajectories only, independently verify signals and reuse the V2 truth scorer."""
import csv,sys,json,os
from pathlib import Path
import numpy as np
import pandas as pd
from scipy.io import loadmat
from freeze_inputs import BATCHES,read,sha,check,HERE
from design import GROUPS
if not __debug__:raise RuntimeError('Run without -O')
PROJECT=Path(os.getenv('HARVESTER_PROJECT',HERE.parents[1])).resolve()
STUDIES=PROJECT/'experiments';S=HERE/'summary'
sys.path.insert(0,str(STUDIES/'normal_measurement_v2'))
from score import metrics,lookup,bandwindow
BASES=['fixed','mhe','online','half','freeze10','freeze60']
KEY=['cohort','route','seed']
SOLVE={'fork','shared','hull','common','novalue','jointNV','progress','joint','slow','match','select','delay','grid'}
def folder(j,mode=None):
    return Path('runs')/j['cohort']/j['scene']/str(j['seed'])/(mode or j['mode'])
def root(name):return HERE if name=='feedback_v3' else STUDIES/name
def save(name,rows):
    z=pd.DataFrame(rows)
    S.mkdir(exist_ok=True)
    z.to_csv(S/(name+'.csv'),index=False,encoding='utf-8-sig',float_format='%.12g')
    return z
def load(d,cols=None):
    return loadmat(d/'trajectory.mat',simplify_cells=True,variable_names=cols),read(d/'outcome.json')
def eq(x,y):np.testing.assert_array_equal(x,y)
def close(x,y):np.testing.assert_allclose(x,y,atol=2e-10,rtol=0,equal_nan=True)
def rms(e):return float(np.sqrt(np.mean(e*e))) if len(e) else np.nan
def schedule(batches):
    old=pd.read_csv(STUDIES/'fourway/summary/evidence.csv')
    js=[]
    for j in old[old['mode'].isin(BASES)].to_dict('records'):
        m=j['mode']
        js.append(dict(**{k:j[k] for k in KEY+['scene','mode']},variant=m,anti=False,
            budget={'freeze10':50,'freeze60':300}.get(m,100000),batch='reuse',study=j['from_study'],
            oldmat=j['mat_sha256'],oldjson=j['json_sha256']))
    assert len(js)==144
    for b in batches:
        js.extend(dict(**j,study='feedback_v3',batch=b) for j in read(HERE/(b+'.json')))
    return sorted(js,key=lambda j:tuple(j[k] for k in KEY+['mode']))
def verify(j,d,r,ref):
    mode=j['mode'];variant=j['variant'];q=d['trace'];z=lookup(d);p=d['paramsLog'];n=len(q);i=np.arange(n)
    source,info=ref
    for key in KEY+['scene','mode']:assert j[key]==r[key]
    assert r['ticks']==n and not r['bad_nav'] and not r['probe'] and r['complete']==(r['stop']=='END')
    assert n>21 and r['plannedTurns']==6 and d['veh']==source['veh']
    eq(d['gates'],source['gates']);eq(d['reference'],source['reference']);eq(d['rawNav'][0],source['rawNav'][0])
    k=min(n,len(source['noise']));eq(d['noise'][:k],source['noise'][:k])
    eq(info['change_s'],r['change_s']);a,b=np.rint(np.array(r['change_s'])*5).astype(int)
    eq(z['loadKg'],200+1900*((i>=a)&(i<b)));eq(z['fix'],1);eq(z['plantValid'],1)
    close(q[:,[48,49,50,51,46,47,52,53]],d['rawNav']+d['noise']*[.004,.004,.0014,.008,.008,.002,.004,.004])
    eq(q[:,4:6],d['rawNav'][:,:2]);close(z['actual'],(d['rawNav'][:,7]-d['rawNav'][:,6])/2)
    eq(z['transitions'],i);close(z['t'],i/5);close(z['echoError'],0)
    u=z['command'];eq(z['uPrev'],np.r_[0,u[:-1]]);close((z['rightCmd']-z['leftCmd'])/2,u)
    du=u-z['uPrev'];close(du,z['commandRate']);assert max(abs(du))<=.105+1e-10 and max(abs(u))<=1.05+1e-10
    assert np.isfinite(q[:,2:4]).all()
    if r['complete']:assert q[-1,1]>=d['reference'][-1,0]-.12-1e-10 and np.linalg.norm(q[-1,4:6]-d['reference'][-1,1:3])<2+1e-9
    snap=mode.startswith('snap');bare=variant in ('mhe','fixed')
    ver=np.minimum(i,j['budget'])//10
    if snap:ver[i>300]=int(mode[4:])//2
    if bare:
        eq(z['alpha'],0);eq(u,z['uBase']);eq(z['modelUpdates'],0);eq(z['valueUpdates'],0)
        if variant=='fixed':eq(p[:,34],.85);eq(p[:,35],0)
    else:
        eq(z['modelUpdates'],ver);eq(z['valueUpdates'],np.maximum(0,ver-3))
        eq(z['learning'],(i<=j['budget']).astype(float))
        eq(z['alpha'][:21],0)
        if variant in BASES:close(u,z['uBase']*(1-z['alpha'])+z['uRL']*z['alpha'])
    if variant=='half':close(z['alpha'],np.clip(.15*(i-20),0,.5))
    active=slice(21,None);target=np.full(n,2.);fails=0;gap=np.nan;rejected=0
    if j['batch']!='reuse':
        assert all(r[k]==j[k] for k in ['variant','budget','anti'])
        if variant not in BASES:
            A=d['audit'];m=A[active];sel=m[:,4].astype(int);ix=np.arange(n-21)
            eq(A[:21,4],0);eq(u[:21],q[:21,12]);assert ((sel>=1)&(sel<=15)).all()
            close(m[ix,22+sel],u[21:]);eq(m[:,7],(sel>9).astype(float))
            assert ((m[:,0]>=0)&(m[:,0]<=1)).all()
            if variant in SOLVE:
                fails=int((m[:,9]!=1).sum());ok=m[:,9]==1
                assert np.max(m[ok,15])<=.105+1e-6 and np.max(m[ok,16])<=1.05+1e-6
                if variant!='grid':close(u[21:],m[:,8])
                if variant not in ('grid','shared','fork'):
                    lo=np.min(q[21:,12:14],axis=1);hi=np.max(q[21:,12:14],axis=1)
                    assert np.all((u[21:]>=lo-1e-8)&(u[21:]<=hi+1e-8))
                    dist=q[21:,13]-q[21:,12];distinct=abs(dist)>1e-8
                    ratio=(u[21:][distinct]-q[21:,12][distinct])/dist[distinct]
                    gap=float(ratio.mean()) if len(ratio) else np.nan
            else:
                cost=m[:,8:23];assert np.all(cost[ix,sel-1]<=np.nanmin(cost,axis=1)+1e-9)
            if 'additional' in d:
                h=d['additional'];target=h[:,1]
                if variant in ['select','delay']:
                    version=h[:,0].astype(int)
                    assert np.all(version<=ver) and min(np.diff(version))>=0
                    eq(h[:,6:],p[version*10,:18]);rejected=int(np.sum((ver-version)>1))
                else:eq(h[:,6:],p[:,:18])
                if variant in ['joint','jointNV']:
                    loss=h[21:,3:6];idx=np.argmin(loss,axis=1)
                    eq(target[21:],np.array([2,1.8,1.6])[idx])
                elif variant in ['slow','match']:eq(target[21:],1.8 if variant=='slow' else 1.999)
                else:eq(target,2)
        lon=d['longitudinal'];mean=.5*(z['rightCmd']+z['leftCmd']);close(lon[:,0],mean)
        hold=(j['anti'] & (((q[:,52]+q[:,53])*.5-q[:,51]>.18)|(abs(u)>.92)) & (q[:,51]<target))
        eq(lon[:,2],hold.astype(float))
        close(lon[:,1],np.clip(np.r_[0.,lon[:-1,1]]+(~hold)*.045*(target-q[:,51]),-.24,.55))
        last=np.r_[2.,mean[:-1]]
        close(mean,np.clip(last+np.clip(target+.48*(target-q[:,51])+lon[:,1]-last,-.09,.09),1.3,2.7))
    if j['budget']<100000:
        if variant in BASES:orig=source
        else:orig=load(HERE/folder(j,variant),['trace','paramsLog'])[0]
        end=j['budget']+1
        eq(q[:end,:35],orig['trace'][:end,:35]);eq(q[:end,37:56],orig['trace'][:end,37:56]);eq(p[:end],orig['paramsLog'][:end])
        if snap:eq(q[301,:8],orig['trace'][301,:8])
        at=int(mode[4:])*5 if snap else j['budget']
        eq(p[end:,:34],np.broadcast_to(p[at,:34],p[end:,:34].shape))
    return target,fails,gap,rejected
def score(j,d,r,ref):
    target,fails,ratio,rejected=verify(j,d,r,ref)
    z=lookup(d);s=z['station'];e=100*z['ey'];g=d['gates'];n=len(s)
    key={k:j[k] for k in KEY+['mode','batch','study']}
    row,turns=metrics(key,d,r)
    late=np.zeros(n,bool);t=z['t'];a=[]
    for b,(start,entry,end,stop) in zip(turns,g):
        arc=(s>=entry)&(s<end);total=(s>=start)&(s<stop);out=(s>=end)&(s<stop)
        if b['turn']>1:late|=arc
        def peak(mask):return max(abs(e[mask])) if mask.any() else np.nan
        b.update(transition_peak_cm=peak(out),abs_max_s=t[np.argmax(abs(e)*total)] if total.any() else np.nan,
          slow_ticks=int(np.sum(total&(target<1.99))),limit_ticks=int(np.sum(arc&(abs(z['command'])>=1.05-1e-10))))
    for tag,event in zip(['load','unload'],r['change_s']):
        i=round(event*5);ex=e[i:i+31]
        a.append(dict(key,event=tag,t_s=event,window_complete=int(len(ex)==31),station_m=s[i] if i<n else np.nan,
          retained=int(np.isfinite(bandwindow(ex))),RMS_cm=rms(ex),peak_cm=max(abs(ex)) if len(ex) else np.nan))
    cpu=z['controlMs'];assert np.isfinite(cpu).all()
    row.update(arc1_cm=turns[0]['arc_RMS_cm'],peak1_cm=turns[0]['turn_peak_cm'],arc2_cm=turns[1]['arc_RMS_cm'],
       peak2_cm=turns[1]['turn_peak_cm'],joint2=turns[1]['joint'],arc5_cm=turns[4]['arc_RMS_cm'],
       late_cm=rms(e[late]),late_joint=sum(b['joint'] for b in turns[1:]),effective_alpha=ratio,
       solver_fail=fails,older_than_one_version=rejected,slow_ticks=int(np.sum(target<1.99)),mean_target=target.mean(),
       mean_v=z['v'].mean(),mean_abs_du=np.mean(abs(z['commandRate'])),max_du=max(abs(z['commandRate'])),
       fallback=int(np.sum(z['fallback']!=0)),ticks_over_200ms=int(np.sum(cpu>.2e3)),max_ms=cpu.max(),
       p99_ms=np.percentile(cpu,99),recurrence=int(any(v['joint']==0 for v in turns[int(row['first_success_turn']):])) if row['any_turn'] else np.nan)
    return row,turns,a
def main(batches):
    check(PROJECT)
    js=schedule(batches);last=None;rows=[];turns=[];records=[];events=[]
    for j in js:
        key=tuple(j[k] for k in KEY)
        if last!=key:
            ref=load(root('feedback_v3' if key[0]=='holdout' else 'normal_measurement_v2')/folder(j,'online'))
            last=key
        f=root(j['study'])/folder(j)
        try:
            d,r=load(f);one,ts,es=score(j,d,r,ref)
        except Exception:
            print('FAILED',str(f),flush=True);raise
        rows.append(one);turns+=ts;events+=es
        h=sha(f/'trajectory.mat');hj=sha(f/'outcome.json')
        if j['batch']=='reuse':assert h==j['oldmat'] and hj==j['oldjson']
        records.append(dict(**{k:j[k] for k in KEY+['mode','batch','study']},trajectory=str(folder(j)/'trajectory.mat'),mat_sha256=h,json_sha256=hj,ticks=r['ticks']))
    x=save('cases',rows);save('turns',turns);save('events',events);save('records',records)
    assert not x.duplicated(KEY+['mode']).any()
    print('PASS',len(x),len(turns),len(events),x.ticks.sum(),x.groupby('batch').size().to_dict())
if __name__=='__main__':main(sys.argv[1:] or BATCHES)
