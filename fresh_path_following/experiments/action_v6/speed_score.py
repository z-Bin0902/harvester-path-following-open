"""Audit secondary speed experiment from measured samples and delivered actions."""
from results import *
from query6 import queries
def check_speed(q,d):
    t=d['trace'];m=q['mode'];a=d['caution'];s=d['supportLog']
    if m in (A,NEW):assert np.isnan(a).all();return
    assert np.isnan(a[:21]).all()
    states=queries(d,np.arange(21,len(t)),s[21:,16:32]);v=states['ratio'];h=v/(1+v)
    goal={'joint':(h*(1-states['cover'])).mean(1),'maximum':h.max(1),'average':h.mean(1),'constant':1}[m]
    close(a[21:],goal,2e-7)
    assert a[21:].min()>=0 and a[21:].max()<=1+1e-10
def speed_eval(cohort):
    trip=[];turns=[];events=[];probes=[];memory=[];scores=[];records=[];refs={};visits=[]
    for q in jobs('speed/'+cohort):
        f=raw(q);d=load(f);o=read(f.with_name('outcome.json'));t=d['trace'];p=q['pattern'];r=q['route'];s=q['seed'];m=q['mode']
        if cohort=='continued':ref=get('transfer',r,s,p,NEW)
        elif cohort=='timing':ref=get('test',r,s,p,NEW)
        else:
            if (r,p,s) not in refs:refs={(r,p,s):d}
            ref=refs[(r,p,s)]
        try:
            a,b,e,at=one_trip(q,d,o,ref);check_speed(q,d)
            z=d['caution'];i=at[0];w=slice(i,i+31);j=d['additional'][:,1]
            a.update(low_pref=np.nan if m in (A,NEW) else z[21:].mean(),new_pref=np.nan if m in (A,NEW) else z[w].mean(),new_target=j[w].mean(),new_v=t[w,40].mean(),low_speed_steps=int(sum(j<1.99)))
            trip.append(a);turns.extend(b);events.extend(e)
            records.append(dict(key(q),ticks=len(t),mat=str(f.relative_to(H)),sha256=sha(f),outcome_sha256=sha(f.with_name('outcome.json'))))
            if cohort=='speedtest' and p in ['ABA','BAB']:
                tests={k:probe(r,k,H/'runs/speed_exam') for k in 'AB'};mem,cur,pr=score_one(q,d,'adaptive','own',tests)
                for x in [mem,*cur,*pr]:x['mode']=m
                probes.extend(pr);memory.append(mem);scores.extend(cur)
            if cohort=='continued':
                # No driving test from this cohort was used in designing joint.
                tests={c:probe(r,c,H/'runs/continued_exam') for c in 'AB'}
                for variant,z0 in [(A,get('transfer',r,s,p,A)),(NEW,ref),('joint',d)]:
                    ix=switches(z0['job'],z0);dep,base,slope,*_=fit(z0['trace'],'adaptive',ix)
                    close(flat(dep),z0['paramsLog'][ix,:18],2e-8)
                    for k in range(len(ix)):
                        c=p[k+1];v=tests[c];model=base[k,None,None]+v[-1][None,:,None,None]*slope[k,None,None]
                        visits.append(dict(key(q),mode=variant,target=c,event='new' if k%2==0 else 'back',visit=1+k//2,long_cm=exam(v,model)[0,0]))
        except Exception:print(f);raise
    for name,x in [('cases',trip),('turns',turns),('events',events),('records',records),('proof',probes),('memory',memory),('curve',scores),('visits',visits)]:
        if x:save(cohort+'_'+name,x)
    print('PASS',cohort,len(trip),len(turns),sum(v['ticks'] for v in trip),flush=True)
if __name__=='__main__':
    for g in sys.argv[1:] or ['timing','speedtest','continued']:speed_eval(g)
