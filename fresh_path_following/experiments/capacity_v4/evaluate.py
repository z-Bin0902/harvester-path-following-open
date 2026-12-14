"""Rebuild performance and actuator audits from raw runs. No simulator imports."""
from common import *
from design import job
from lock import locked
from scipy.signal import lfilter
from score_experience import fit
from holdout_design import TEST,ROUTES,SEEDS

def jobs(full):
    for tag in ('development','geometry','servo')+(('holdout',) if full else ()):
        for q in read(H/(tag+'.json')):
            yield q,tag,path(H,q['cohort'],q['route'],q['seed'],q['mode'])
    for r,ss in OLD.items():
        for s in ss:
            for m in ['joint','hull','hull_anti','progress']:
                yield job('dev',r,s,m),'reuse',archive(r,s,m)

def verify(q,d,ref):
    m=q['mode'];v=q['variant'];new=q['v4'];o=d['result'];t=d['trace'];n=len(t);i=np.arange(n);p=d['paramsLog']
    z=lookup(d);u=z['command'];last=z['uPrev'];R=ref
    assert o['mode']==m and o['route']==q['route'] and o['seed']==q['seed'] and n==o['ticks']
    assert o['complete']==(o['stop']=='END') and not o['bad_nav'] and not o['probe'] and o['plannedTurns']==6
    assert n>21 and d['veh']==R['veh']
    for k in ('reference','gates'):eq(d[k],R[k])
    eq(d['rawNav'][0],R['rawNav'][0]);k=min(n,len(R['noise']));eq(d['noise'][:k],R['noise'][:k])
    eq(o['change_s'],R['result']['change_s'])
    a,b=np.rint(np.asarray(o['change_s'],dtype=float)*5).astype(int);eq(t[:,37],200+1900*((i>=a)&(i<b)))
    eq(t[:,10],1);eq(t[:,54],1)
    close(t[:,[48,49,50,51,46,47,52,53]],d['rawNav']+d['noise']*[.004,.004,.0014,.008,.008,.002,.004,.004])
    eq(t[:,4:6],d['rawNav'][:,:2]);close(z['actual'],(d['rawNav'][:,7]-d['rawNav'][:,6])/2)
    eq(z['transitions'],i);close(z['t'],i/5);close(z['echoError'],0)
    eq(last,np.r_[0,u[:-1]]);close((z['rightCmd']-z['leftCmd'])/2,u)
    du=u-last;close(du,z['commandRate']);assert max(abs(du))<=.105+1e-10 and max(abs(u))<=1.05+1e-10
    assert np.isfinite(t[:,2:4]).all()
    if o['complete']:
        assert t[-1,1]>=d['reference'][-1,0]-.12000001 and np.linalg.norm(t[-1,4:6]-d['reference'][-1,1:3])<2.000001
    bare=v in ['fixed','mhe']
    if bare:
        eq(u,z['uBase']);eq(t[:,27:29],0)
        if v=='fixed':eq(p[:,34],.85);eq(p[:,35],0)
    else:
        eq(z['learning'],i<=q['budget'])
        eq(z['modelUpdates'],np.minimum(i,min(q['budget'],q['stopResponse']))//10)
        eq(z['valueUpdates'],np.maximum(0,np.minimum(i,min(q['budget'],q['stopValue']))//10-3))
        close(u[:21],t[:21,12])
        if v in ['online','half']:
            close(u,z['uBase']*(1-z['alpha'])+z['uRL']*z['alpha'])
            if v=='half':close(z['alpha'],np.clip(.15*(i-20),0,.5))
    ctrl=t[:,51].copy();target=np.full(n,2.);fails=0
    if v not in ['fixed','mhe','online','half']:
        A=d['audit'];active=A[21:]
        if 'additional' in d:
            h=d['additional'];target=h[:,1];eq(h[:,6:],p[:,:18])
        else:
            # V3 early hull records predate speed alternatives. Check 2 m/s via PI reconstruction below.
            assert not new and v=='hull' and q['cohort']=='dev'
        eq(A[:21,4],0);eq(active[:,4],15);eq(active[:,7],1);close(u[21:],active[:,8])
        ok=active[:,9]==1;fails=int((~ok).sum());assert active[ok,15].max()<=.105001 and active[ok,16].max()<=1.050001
        if v not in ['gfree','free']:
            low,high=t[21:,12:14].min(axis=1),t[21:,12:14].max(axis=1)
            assert np.all((u[21:]>=low-1e-8)&(u[21:]<=high+1e-8))
        if new:
            # Reconstruct causal yaw gain, longitudinal slip proxy, and actuator inputs.
            aux=d['resources'];arm=v.removeprefix('g')
            phi=lfilter([.45],[1,-.55],last)
            win=lambda y: np.convolve(y,np.ones(10),'full')[:n]
            gain=np.clip((win(phi*t[:,47])+.020*.85)/(win(phi*phi)+.020),.12,2.8)
            if arm in ('prior','nominal'):gain[:]=.85
            slip=np.maximum(t[:,52:54].mean(1)-t[:,51],0)
            close(aux[:,0],gain);close(aux[:,1],slip);close(aux[:,3],1.05*gain);close(aux[:,4],np.minimum(1,aux[:,2]/aux[:,3]))
            weight=aux[:,4]**2
            if arm in ('used','act'):weight=(last/1.05)**2
            if arm in ('constant','mirror','time'):weight=np.zeros(n)
            if arm=='slip':weight=np.ones(n)
            close(aux[:,5],weight)
            if arm in ['servo','servo2','used','nominal']:ctrl[21:]+=(slip*weight)[21:]
            cost=h[21:,3:6];choices=aux[21:,7:10]
            idx=np.argmin(np.where(np.isnan(cost),np.inf,cost),axis=1)
            eq(target[21:],choices[np.arange(n-21),idx])
        elif v=='joint':eq(target[21:],np.array([2.,1.8,1.6])[np.argmin(h[21:,3:6],axis=1)])
        else:eq(target,2)
    if q['budget']<n or q['stopValue']<n or q['stopResponse']<n:
        cut=min(q['budget'],q['stopValue'],q['stopResponse'])
        if cut>0:
            source=load(path(H,q['cohort'],q['route'],q['seed'],'gservo'))
            eq(t[:cut+1,cols],source['trace'][:cut+1,cols]);eq(p[:cut+1],source['paramsLog'][:cut+1])
        for part,k in [(slice(0,18),min(q['budget'],q['stopResponse'])),(slice(18,34),min(q['budget'],q['stopValue']))]:
            if k<n:eq(p[k:,part],np.broadcast_to(p[k,part],p[k:,part].shape))
    lon=d['longitudinal'];mid=t[:,42:44].mean(1);close(mid,lon[:,0])
    hold=q['anti']&(((t[:,52]+t[:,53])*.5-t[:,51]>.18)|(abs(u)>.92))&(t[:,51]<target)
    eq(lon[:,2],hold)
    close(lon[:,1],np.clip(np.r_[0.,lon[:-1,1]]+(~hold)*.045*(target-ctrl),-.24,.55))
    lastmid=np.r_[2.,mid[:-1]];close(mid,np.clip(lastmid+np.clip(target+.48*(target-ctrl)+lon[:,1]-lastmid,-.09,.09),1.3,2.7))
    return fails,target,ctrl-t[:,51]

def score(q,d,ref):
    fail,target,credit=verify(q,d,ref)
    t=d['trace'];z=lookup(d);r=d['result'];key={k:q[k] for k in ('cohort','route','seed','mode')}
    a,b=metrics(key,d,r);events=[];long=np.zeros(len(t),bool);arcs=long.copy()
    for h,g in zip(b,d['gates']):
        seg=(t[:,1]>=g[1])&(t[:,1]<g[2]);arcs|=seg
        if h['turn']>1:long|=seg
        ix=np.flatnonzero(seg);sat=abs(t[:,15])>=1.05-1e-8
        h.update(limit_ticks=sum(seg&sat),both_ticks=sum(seg&sat&(np.min(abs(t[:,12:14]),axis=1)>=1.05-1e-8)),
           min_v=t[seg,40].min() if len(ix) else np.nan,mean_credit=credit[seg].mean() if len(ix) else np.nan,
           peak_mid=t[seg,42:44].mean(1).max() if len(ix) else np.nan,integral_max_ticks=sum(seg&(d['longitudinal'][:,1]>=.55-1e-9)))
    for label,t0 in zip(('load','unload'),r['change_s']):
        i=round(float(t0)*5);seg=slice(i,i+31);e=t[seg,2]*100;hit=int(np.isfinite(bandwindow(e)))
        events.append(dict(key,event=label,when_s=t0,station_m=t[i,1] if i<len(t) else np.nan,window_complete=int(len(e)==31),
                           rms_cm=rms(e),peak_cm=peak(e),retained=hit))
        a[label+'_rms']=rms(e);a[label+'_band']=hit
    # One-step kinematic audit on identical velocities: signed station and cross-track increments.
    # Trapezoidal quadrature with both measured endpoints for the retrospective error only.
    v=z['vMeas'];lat=z['latMeas'];h=z['measHeading'];k=z['kMeas'];e=z['measEy']
    fr=(v*np.cos(h)-lat*np.sin(h))/np.maximum(.25,1-k*e);fn=v*np.sin(h)+lat*np.cos(h)
    def err(x,pred):
        mask=arcs[:-1]&arcs[1:];return rms(100*(np.diff(x)-.1*(pred[1:]+pred[:-1]))[mask])
    ms=z['controlMs'];assert np.isfinite(ms).all()
    a.update(solve_fail=fail,late_cm=rms(t[long,2]*100),late_joint=sum(h['joint'] for h in b[1:]),
      avg_speed=t[:,40].mean(),target_below2=sum(target<2-1e-9),credit_integral_m=credit.sum()*.2,
      mean_abs_du=np.abs(z['commandRate']).mean(),max_abs_du=np.abs(z['commandRate']).max(),sat=sum(np.abs(z['command'])>=1.05-1e-8),
      integral_max=sum(d['longitudinal'][:,1]>=.55-1e-9),p99_ms=np.percentile(ms,99),max_ms=ms.max(),over200=sum(ms>200),
      ds_body_cm=err(t[:,1],v),ds_project_cm=err(t[:,1],fr),de_body_cm=err(t[:,2],v*h+lat),de_project_cm=err(t[:,2],fn))
    return a,b,events
def main(full=True):
    locked();a=[];b=[];c=[];records=[];cache={}
    archived=pd.read_csv(V/'summary/records.csv').set_index(['route','seed','mode'])
    for q,tag,f in jobs(full):
        try:
            r,s,m=q['route'],q['seed'],q['mode']
            if (r,s) not in cache:cache[r,s]=load(archive(r,s) if r in OLD else path(H,'test',r,s,'joint'))
            d=load(f);k=q['cohort'];ref=cache[r,s]
            # MATLAB string scalars are opaque in MAT v7. Read those labels from the paired JSON.
            outcome=read(f.with_name("outcome.json"))
            for field,w in outcome.items():
                if isinstance(w,str):
                    if isinstance(d['result'][field],str):assert d['result'][field]==w
                    d['result'][field]=w
                elif field=='length':close(d['result'][field],w)
                elif field=='change_s':close(d['result'][field],w)
                else:eq(d['result'][field],w)
            one,ts,ev=score(q,d,ref)
            a.append(one);b.extend(ts);c.extend(ev)
            digest=sha(f);js=sha(f.with_name('outcome.json'))
            if tag=='reuse':
                x=archived.loc[(r,s,m)];assert x.mat_sha256==digest and x.json_sha256==js
            records.append(dict(cohort=k,route=r,seed=s,mode=m,batch=tag,study='feedback_v3' if tag=='reuse' else 'capacity_v4',
                     mat=str(f.relative_to(V if tag=='reuse' else H)),ticks=len(d['trace']),sha256=digest,outcome_sha256=js))
        except Exception:
            print('Failed',f);raise
    n=360+len(TEST)*len(ROUTES)*len(SEEDS)*int(full)
    assert len(a)==n and len(b)==6*n and len(c)==2*n
    for key,val in [('cases',a),('turns',b),('events',c),('records',records)]:save(key,val)
    print('PASS scored',len(a),'runs',len(b),'scheduled turns',len(c),'load/unload windows',sum(i['ticks'] for i in a),'rows')
if __name__=='__main__':main('--dev' not in sys.argv)
