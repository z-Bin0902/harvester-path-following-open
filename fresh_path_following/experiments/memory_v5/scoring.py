"""Score complete and stopped trips. True geometry, never used by the learner."""
from data5 import *
from identify import audit_model
from register import verify
cols=np.r_[0:35,37:61]
ZONES={'A':[.70,.72,.45,.032,0,0,200,.02],'B':[.29,.21,.23,.105,0,0,2100,.10],'C':[.70,.72,.18,.032,0,0,200,.02]}
def switches(q,d):
    t=d['trace'];p=q['pattern']
    if p=='mix':return np.rint(np.asarray(d['result']['change_s'],dtype=float)*5).astype(int)
    return np.array([next(iter(np.flatnonzero(t[:,1]>=x)),len(t)) for x in d['cuts']])
def audit(q,d,o,ref):
    t=d['trace'];z=lookup(d);n=len(t);u=t[:,15];prev=t[:,11];i=np.arange(n);k=min(n,len(ref['trace']))
    p=q['pattern'];m=q['mode'];times=switches(q,d)
    for name in ('route','seed','mode','cohort','scene','variant'):assert o[name]==q[name]
    assert o['ticks']==n and o['complete']==(o['stop']=='END') and not o['bad_nav'] and not o['probe']
    if o['complete']:assert t[-1,1]>=o['length']-.12000001 and np.linalg.norm(t[-1,4:6]-d['reference'][-1,1:3])<2
    eq(d['noise'][:k],ref['noise'][:k]);eq(d['gates'],ref['gates']);eq(d['reference'],ref['reference']);eq(d['rawNav'][0],ref['rawNav'][0]);assert d['veh']==ref['veh']
    close(t[:,0],i/5);eq(t[:,10],1);eq(t[:,54],1);eq(t[:,4:6],d['rawNav'][:,:2])
    close(t[:,[48,49,50,51,46,47,52,53]],d['rawNav']+d['noise']*[.004,.004,.0014,.008,.008,.002,.004,.004])
    eq(prev,np.r_[0,u[:-1]]);close(t[:,17],0);close((t[:,43]-t[:,42])/2,u);close(u-prev,t[:,45])
    assert max(abs(u))<=1.05+1e-10 and max(abs(u-prev))<=.105+1e-10
    assert np.isfinite(t[:,2:4]).all();eq(t[:,26],i)
    if p=='mix':eq(t[:,37],200+1900*((i>=times[0])&(i<times[1])))
    else:
        close(d['gates'][2::2,0]+1.6,d['cuts']);close(d['gates'][2:]-d['gates'][:-2],o['length']/len(p))
        for a,b,c in zip([0,*times],[*times,n],p):eq(d['fieldLog'][a:b],np.broadcast_to(ZONES[c],(b-a,8)))
        close(np.where(times<n,times/5,np.inf),d['result']['change_s'])
    eq(t[:,37],d['fieldLog'][:,6])
    ctrl=t[:,51].copy();target=np.full(n,2.);fail=0
    if m in ('fixed','mhe'):
        eq(u,t[:,12]);eq(t[:,27:29],0)
        if m=='fixed':eq(d['paramsLog'][:,34],.85);eq(d['paramsLog'][:,35],0)
    else:
        eq(t[:,27],np.minimum(i,q['budget'])//10);eq(t[:,28],np.maximum(0,np.minimum(i,min(q['budget'],q['stopValue']))//10-3))
        eq(t[:,60],i<=q['budget']);eq(u[:21],t[:21,12]);eq(d['additional'][:,6:],d['paramsLog'][:,:18])
        active=d['audit'][21:];eq(active[:,4],15);eq(u[21:],active[:,8]);fail=int(sum(active[:,9]!=1))
        assert (u[21:]>=t[21:,12:14].min(1)-1e-9).all() and (u[21:]<=t[21:,12:14].max(1)+1e-9).all()
        h=d['additional'];target=h[:,1];close(target[21:],np.array([2.,1.8,1.6])[np.argmin(h[21:,3:6],axis=1)])
        aux=d['resources'];slip=np.maximum(0,t[:,52:54].mean(1)-t[:,51]);close(aux[:,1],slip)
        close(aux[:,4],np.minimum(1,aux[:,2]/aux[:,3]));close(aux[:,5],aux[:,4]**2)
        ctrl[21:]+=(slip*aux[:,5])[21:]
        audit_model(q,d)
    mid=t[:,42:44].mean(1);lon=d['longitudinal'];last=np.r_[2.,mid[:-1]];close(mid,lon[:,0]);eq(lon[:,2],0)
    close(lon[:,1],np.clip(np.r_[0.,lon[:-1,1]]+.045*(target-ctrl),-.24,.55))
    close(mid,np.clip(last+np.clip(target+.48*(target-ctrl)+lon[:,1]-last,-.09,.09),1.3,2.7))
    return times,fail
def event(k,t,j,start):
    e=100*t[start:start+101,2];hits=np.flatnonzero(np.convolve((abs(e)<=5+1e-11).astype(int),np.ones(6),'valid')==6) if len(e)>=6 else []
    done=hits[0]+5 if len(hits) else np.nan
    a=dict(k,event=['new','back'][j],when_s=t[start,0] if len(e) else np.nan,station_m=t[start,1] if len(e) else np.nan,
      initial_cm=e[0] if len(e) else np.nan,verified20=int(len(hits)>0),verify_s=done/5,verify_steps=done,band6=int(np.isfinite(bandwindow(e[:31]))))
    for window in [2,6,10,20]:
        n=5*window+1;w=e[:n] if len(e)>=n else np.array([])
        a[f'e{window}_cm']=rms(w);a[f'peak{window}_cm']=peak(w)
    return a
def score(q,d,o,ref):
    times,fail=audit(q,d,o,ref);t=d['trace'];i=key(q)
    a,b=metrics(i,d,o);ev=[event(i,t,j,x) for j,x in enumerate(times)]
    for x,g in zip(b,d['gates']):
        mask=(t[:,1]>=g[1])&(t[:,1]<g[2])
        phase=(x['turn']-1)//2
        x.update(domain='mix' if q['pattern']=='mix' else q['pattern'][phase],sat=int(sum(mask&(abs(t[:,15])>=1.05-1e-9))))
        a['arc'+str(x['turn'])]=x['arc_RMS_cm'];a['peak'+str(x['turn'])]=x['turn_peak_cm']
    for j,name in enumerate(('initial','new','back')):
        g,h=d['gates'][2*j:2*j+2]
        mask=(t[:,1]>=g[0])&(t[:,1]<h[3]);a[name+'_cm']=rms(100*t[mask,2]);a[name+'_peak']=peak(100*t[mask,2])
        a[name+'_pass']=sum(x['joint'] for x in b[2*j:2*j+2])
    ms=t[:,61];assert np.isfinite(ms).all()
    fast=d['memoryLog'][-1,55];a.update(fast_fits=fast,fail=fail,p99_ms=np.percentile(ms,99),max_ms=ms.max(),over200=sum(ms>200),sat=sum(abs(t[:,15])>1.05-1e-9),
        avg_v=t[:,40].mean(),mean_abs_du=abs(t[:,45]).mean(),new6=ev[0]['band6'],back6=ev[1]['band6'])
    return a,b,ev
def run(small=False):
    verify();cases=[];turns=[];events=[];records=[];cache={};ledger=[]
    for cohort in ['pilot','design','reverse','test']:
        for q in jobs(cohort):
            f=raw(q);j=f.with_name('outcome.json');k=(q['pattern'],q['route'],q['seed'])
            if small and not j.exists():continue
            try:
                d=load(f);o=read(j);m=q['mode']
                if k not in cache:cache[k]={}
                a=cache[k]
                if 'ref' not in a:
                    a['ref']={h:d[h] for h in ['trace','reference','gates','veh','noise','rawNav']}
                case,ts,ev=score(q,d,o,a['ref'])
                cases.append(case);turns.extend(ts);events.extend(ev)
                records.append(dict(key(q),mat=str(f.relative_to(H)),ticks=len(d['trace']),sha256=sha(f),outcome_sha256=sha(j)))
                if m in ('v4','anchor','freeze','read','adaptive'):
                    a[m]=(d['trace'][:301,cols],d['paramsLog'][:301])
                if cohort=='pilot' and q['pattern']=='mix' and q['route']!=318263 and m in ('v4','freeze'):
                    old=C/'runs/test'/('r%d_shock'%q['route'])/str(q['seed'])/('gservo' if m=='v4' else 'gservo_60')/'trajectory.mat'
                    orig=load(old);eq(orig['trace'][:,cols],d['trace'][:,cols]);eq(orig['paramsLog'],d['paramsLog'])
                    ledger.append(dict(key(q),source='../capacity_v4/'+str(old.relative_to(C)),sha256=sha(old),ticks=len(d['trace'])))
            except Exception:print('Error in',f);raise
        print('Audited',cohort,len(cases),flush=True)
    for k,a in cache.items():
        for m,l in [('v4','freeze'),('anchor','read'),('anchor','adaptive')]:
            if m in a and l in a:
                for u,v in zip(a[m],a[l]):eq(u,v)
    if small:
        z=pd.DataFrame(cases);print(z.groupby(['pattern','mode']).whole_RMS_cm.agg(['size','mean']).round(2));return
    assert len(cases)==1104 and len(ledger)==12
    for name,y in [('cases',cases),('turns',turns),('events',events),('records',records),('v4_replay',ledger)]:save(name,y)
    print('PASS',len(cases),len(turns),len(events),sum(z['ticks'] for z in records))
if __name__=='__main__':run('--partial' in sys.argv)
