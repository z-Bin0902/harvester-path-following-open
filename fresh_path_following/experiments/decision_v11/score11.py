"""Compute on all planned starts. Never average a failed prefix into a complete-trip RMS."""
from common import *
def audit(q,d,o,ref):
    t=d['trace'];n=len(t);u=t[:,15];prev=t[:,11];m=q['mode'];w=q['cohort']=='wheel'
    assert all(o[k]==q[k] for k in K) and o['ticks']==n and o['complete']==(o['stop']=='END')
    assert np.isfinite(t[:,2:6]).all() and o['plannedTurns']==len(d['gates'])
    if o['complete']:assert t[-1,1]>=o['length']-.12000001 and np.linalg.norm(t[-1,4:6]-d['reference'][-1,1:3])<2
    i=np.arange(n);k=min(n,len(ref['trace']))
    for a in ['reference','gates']:np.testing.assert_array_equal(d[a],ref[a])
    close(d['noise'][:k],ref['noise'][:k]);close(d['rawNav'][0],ref['rawNav'][0])
    close(t[:,0],i/5);close(t[:,10],1);close(t[:,54],1);close(t[:,4:6],d['rawNav'][:,:2])
    close(t[:,[48,49,50,51,46,47]],d['rawNav'][:,:6]+d['noise'][:,:6]*[.004,.004,.0014,.008,.008,.002])
    close(prev,np.r_[0,u[:-1]]);close(t[:,17],0);close(u-prev,t[:,45])
    bound=np.deg2rad(32) if w else 1.05
    assert max(abs(u))<=bound+1e-10 and max(abs(u-prev))<=bound/10+1e-10
    if m in base:close(u,t[:,12])
    if m in solo:close(u,t[:,13])
    if m not in base:
        z=np.minimum(i,300) if m in ('freeze','rlhold') else i
        close(t[:,26],z);close(t[:,27],z//10);close(t[:,28],0 if m in ('novalue','rlmodel') else np.maximum(0,z//10-3))
        if m in ('novalue','rlmodel'):close(d['paramsLog'][:,18:34],0)
        if m in ('rlhold','freeze') and n>301:
            f=d['paramsLog'][300:];close(np.diff(f[:,np.r_[18:34,36:44]],axis=0),0)
            if not w:
                close(np.diff(d['checks'][300:,8:],axis=0),0)
                if m=='freeze':close(np.diff(d['checks'][300:,:5],axis=0),0)
    if w:
        close(t[:,52:54].mean(1),t[:,51]);close((t[:,53]-t[:,52])/2,(d['rawNav'][:,7]-d['rawNav'][:,6])/2+.004*d['noise'][:,6])
        return
    assert d['veh']==ref['veh'];close(t[:,52:54],d['rawNav'][:,6:8]+d['noise'][:,6:8]*.004)
    close((t[:,43]-t[:,42])/2,u);close(t[:,37],d['fieldLog'][:,6])
    cuts=switch(q,d)
    if q['cohort']!='mixed':
        close(d['gates'][2::2,0]+1.6,d['cuts'])
        close(t[:,37],np.where(sum(i>=ix for ix in cuts)%2,2100,200))
    else:close(t[:,37],200+1900*((i>=cuts[0])&(i<cuts[1])))
    if q['cohort']=='wave':
        time=t[:,0];close(d['fieldLog'][:,3],.032+.020*np.sin(2*np.pi*time/9))
        close(d['fieldLog'][:,4:6],.045*np.sin(2*np.pi*time[:,None]/13)*np.c_[np.cos(d['rawNav'][:,2]),np.sin(d['rawNav'][:,2])])
    target=np.full(n,2.);v=t[:,51].copy()
    if m in joint:
        close(u[:21],t[:21,12]);close(u[21:],d['audit'][21:,8]);target=d['additional'][:,1];v+=d['checks'][:,7]
        choices=d['choices'][21:].reshape(-1,3,6);pick=np.nanargmin(choices[:,:,4],axis=1)
        close(target[21:],np.array([2,1.8,1.6])[pick]);close(u[21:],choices[np.arange(n-21),pick,0])
        cost=choices[:,:,1]+choices[:,:,3]+(m!='nomargin')*choices[:,:,2]
        close(cost,choices[:,:,4]);close(d['additional'][21:,3:6],cost)
        if m=='servo':close(target,2)
        if m=='cruise':close(target,2);close(v,t[:,51])
    mid=t[:,42:44].mean(1);lon=d['longitudinal'];last=np.r_[2.,mid[:-1]]
    close(mid,lon[:,0]);close(lon[:,2],0)
    close(lon[:,1],np.clip(np.r_[0.,lon[:-1,1]]+.045*(target-v),-.24,.55))
    close(mid,np.clip(last+np.clip(target+.48*(target-v)+lon[:,1]-last,-.09,.09),1.3,2.7))
def score(q,d,o):
    k=key(q);t=d['trace'];n=len(t);s=t[:,1];e=t[:,2]*100;v=t[:,40];w=q['cohort']=='wheel'
    ms=t[:,36 if w else 61];g=d['gates'];ts=[];ev=[]
    md=q['mode'];du=t[:,45];lim=np.deg2rad(3.2) if w else .105
    for h,(a,b,c,f) in enumerate(g,1):
        ix=np.flatnonzero(s>=f-1e-10);j=ix[0] if len(ix) else n
        arc=(s>=b)&(s<c);out=(s>=c)&(s<f);ex=e[j:j+31];window=len(ex)==31
        retained=window and peak(ex[-6:])<=5+1e-11
        ok=retained and rms(e[arc])<=11.5
        ts.append(dict(k,turn=h,exit_m=f,exit_s=j/5 if j<n else np.nan,completed=int(j<n),window=int(window),
            arc_cm=rms(e[arc]) if j<n else np.nan,out_cm=rms(e[out]) if j<n else np.nan,out_peak_cm=peak(e[out]) if j<n else np.nan,
            out_v=v[out].mean() if j<n else np.nan,out_slew=sum(abs(du[out])>=lim-1e-8) if j<n else np.nan,
            retained=int(retained),passed=int(ok),exit6_cm=rms(ex) if window else np.nan,
            return_s=(max(np.flatnonzero(abs(ex)>5+1e-11),default=-1)+1)/5 if retained else np.nan))
    onset=hit(abs(e)<=5+1e-11);first=ts[0]['exit_s']+6 if ts[0]['passed'] else np.nan
    namepath=str(file(q).relative_to(H))
    z=dict(k,raw=namepath,sha256=sha(file(q)),stop=o['stop'],complete=int(o['complete']),ticks=n,
        steps=n-1,duration_s=t[-1,0],full_s=t[-1,0] if o['complete'] else np.nan,planned=len(g),windows=sum(a['window'] for a in ts),
        retained=sum(a['retained'] for a in ts),passed=sum(a['passed'] for a in ts),first_turn_s=first,first_turn_steps=first*5,
        whole_cm=rms(e) if o['complete'] else np.nan,whole_peak_cm=peak(e) if o['complete'] else np.nan,prefix_peak_cm=peak(e),
        progress_pct=min(100,100*s[-1]/o['length']),first_band_s=onset/5,first_band_steps=onset,
        vmin=v.min(),vmax=v.max(),vmean=v.mean(),vstd=v.std(),v05=np.percentile(v,5),v95=np.percentile(v,95),
        response=t[-1,27],value=t[-1,28],ms=ms.mean(),ms99=np.percentile(ms,99),over200=sum(ms>200),after21=sum(ms[21:]>200),
        maxms=max(ms),failed_qp=sum(d['audit'][21:,9]!=1) if md in joint else 0,
        slow_pct=100*np.mean(d['additional'][:,1]<2) if md in joint else 0,first6=rms(e[:31]),first6peak=peak(e[:31]))
    for j in (1,2,3,4,19,20):
        if len(g)>=j:
            u=ts[j-1]
            for key0 in ['out_cm','out_v','out_slew','arc_cm','out_peak_cm']:z[f't{j}_'+key0]=u[key0]
    for a,i in enumerate(switch(q,d),1):
        y=e[i:i+101];row=dict(k,event=a,start_s=i/5 if i<n else np.nan,at_6s=int(len(y)>=31),at_20s=int(len(y)==101),
            early_cm=rms(y[:31]) if len(y)>=31 else np.nan,steady_cm=rms(y[30:]) if len(y)==101 else np.nan,
            late_cm=rms(y[70:]) if len(y)==101 else np.nan,steady_peak_cm=peak(y[30:]) if len(y)==101 else np.nan,
            stable=int(len(y)==101 and peak(y[30:])<=5+1e-11),distance_cm=np.nan,confirm_s=np.nan)
        if i<n and s[-1]>=s[i]+30:row['distance_cm']=rms(np.interp(s[i]+np.arange(100,301)*.1,s[i:],e[i:]))
        if row['stable']:row['confirm_s']=(max(np.flatnonzero(abs(y)>5+1e-11),default=-1)+6)/5
        if a==1:z.update({k1:v1 for k1,v1 in row.items() if k1 not in K})
        ev.append(row)
    return z,ts,ev
def run(todo):
    rs=[];ts=[];es=[];last=None
    for q in todo:
        f=file(q);d=mat(f);o=read(f.with_name('outcome.json'));m=q['mode']
        if name(q)!=last:last=name(q);ref=d;prefix={}
        try:
            audit(q,d,o,ref)
            pair={'freeze':'joint','rlhold':'rl'}.get(m,m)
            if pair in ('rl','joint'):
                t=d['trace'][:301,np.r_[0:9,11:18,40:46]];pref=np.nan_to_num(t)
                if pair in prefix:close(pref,prefix[pair],1e-9)
                else:prefix[pair]=pref
            r,a,b=score(q,d,o);rs.append(r);ts.extend(a);es.extend(b)
        except Exception:print(f);raise
    return rs,ts,es
if __name__=='__main__':
    todo=jobs();partial='--partial' in sys.argv
    if partial:todo=[q for q in todo if ready(q)]
    else:assert all(map(ready,todo)) and len(todo)==1056
    r,t,e=run(todo)
    for key0,rows in [('cases',r),('turns',t),('events',e)]:save(('tmp_' if partial else '')+key0,rows)
    print('verified',len(r),len(t),len(e),sum(i['ticks'] for i in r))
