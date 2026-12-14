from data8 import *
from audit8 import audit
from retention import score_one
from branches import reversal
GROUPS=['dev','cycles','test','long','mirror','stress','follow','confirm','reversed']
def one_trip(q,d,o,ref):
    times,fail=audit(q,d,o,ref);k=key(q);p=q['pattern'];m=q['mode'];t=d['trace'];s=t[:,1];e=t[:,2]*100;v=t[:,40];g=d['gates'];ms=t[:,61];lam=d['supportLog'][:,:16]
    case,turns=metrics(k,d,o);case['all_turns']=int(case['joint']==len(g))
    case.update(fail=fail,over200=int(sum(ms>200)),p99=np.percentile(ms,99),max_ms=ms.max(),avg_v=v.mean(),min_v=v.min(),avg_du=abs(t[:,45]).mean(),sat=int(sum(abs(t[:,15])>1.05-1e-9)),slew=int(sum(abs(t[:,45])>.105-1e-8)))
    if m not in ('mhe','fixed'):
        case['outside']=int(sum((t[:,15]>t[:,12:14].max(1)+1e-8)|(t[:,15]<t[:,12:14].min(1)-1e-8)))
    out=(s[:,None]>=g[:,2])&(s[:,None]<g[:,3])
    case['out_cm']=rms(e[out.any(1)]);case['out_peak']=peak(e[out.any(1)])
    for i,(u,b) in enumerate(zip(turns,g)):
        a=out[:,i];j=(s>=b[1])&(s<b[2]);env='mix' if p=='mix' else p[i//2]
        u.update(domain=env,side='left' if i%2==int(q['mirror']) else 'right',order=1+i%2,out_points=int(a.sum()),out_cm=rms(e[a]),out_peak=peak(e[a]),out_v=v[a].mean() if a.any() else np.nan)
        if np.isfinite(lam[21:,0]).any() and a.any() and j.any():
            u.update(gate_out=lam[a].mean(),gate_arc=lam[j].mean(),gate1_out=lam[a,0].mean(),gate16_out=lam[a,-1].mean(),proposal_mismatch=np.abs(d['supportLog'][a,16:32]-d['supportLog'][a,48:64]).mean())
        if env=='B' and a.sum()>2:
            if u['side']=='right':
                tr=t.copy();tr[:,[15,41,45,55]]*=-1
            else:tr=t
            u.update(reversal(tr,b))
        if i in (0,2,4):
            case[f'arc{i+1}']=u['arc_RMS_cm'];case[f'out{i+1}']=u['out_cm']
    if len(p)>3:
        h=18+2*int(p[0]=='B')
        for z in ['arc_RMS_cm','out_cm','out_peak','out_v','cmdlag_m','yawlag_m','mid_span','gate_arc','gate_out']:
            case['last_'+z]=turns[h][z]
        case['last_second']=turns[h+1]['out_cm']
        case['last_second_peak']=turns[h+1]['out_peak']
        case['last_pair']=rms(e[out[:,h:h+2].any(1)])
        for v in [1,2]:
            case['all_soft'+str(v)]=np.mean([a['out_cm'] for a in turns if a['domain']=='B' and a['order']==v])
        case['last_side']=turns[h]['side']
    ev=[]
    for j,start in enumerate(times):
        l=event(k,t,j%2,start);l.update(phase=j+2,target=p[j+1] if p!='mix' else 'mixed',visit=1+j//2)
        ds=s[start:]-s[start];e0=e[start:];u=t[start:start+31]
        assert (np.diff(ds[:np.searchsorted(ds,30)+1])>0).all()
        for dist in (10,30):
            l[f'e{dist}m_cm']=rms(np.interp(np.linspace(0,dist,dist*10+1),ds,e0)) if len(ds) and ds[-1]>=dist else np.nan
        l.update(dist_m=ds[30] if len(ds)>30 else np.nan,peakdu=peak(u[:,45]),excited=rms(u[:,45]),sat6=sum(abs(u[:,15])>=1.05-1e-8),slew6=sum(abs(u[:,45])>=.105-1e-8),
              pref6=np.mean(2-.4*d['caution'][start:start+31]),speed6=u[:,40].mean(),mid6=u[:,42:44].mean(),gain6=d['decision'][start:start+31,4].mean())
        ev.append(l)
    case.update(new6=ev[0]['e6_cm'],new6band=ev[0]['band6'],back6=ev[1]['e6_cm'])
    for u in ['e10m_cm','e30m_cm','dist_m','peak6_cm','excited','sat6','slew6','speed6','mid6','gain6','pref6','e2_cm','e20_cm']:
        case[u]=ev[0][u]
    case['mean_ms']=ms.mean();case['first20ms']=max(ms[:21]);case['hot_ms']=max(ms[21:])
    case['over_hot']=int(sum(ms[21:]>200))
    case['adjust']=abs(d['stage1'][21:,48]-t[21:,15]).mean()
    return case,turns,ev,times
def study(cohort):
    rows=[];turns=[];ev=[];checks=[];visits=[];cases=[];memory=[];curves=[];proof=[];prev=None
    for q in jobs(cohort):
        file=raw(q);g=(q['route'],q['pattern'],q['seed']);q0=q['mode'];p=q['pattern']
        try:
            d=load(file);outcome=read(file.with_name('outcome.json'));t=d['trace']
            if g!=prev:ref=d;prev=g
            case,ts,es,times=one_trip(q,d,outcome,ref)
            cases.append(case);turns.extend(ts);ev.extend(es);rows.append(dict(key(q),ticks=len(t),mat=str(file.relative_to(H)),sha256=sha(file),outcome_sha256=sha(file.with_name('outcome.json'))))
            if cohort in ('dev','cycles') and q0=='rateSlip':
                old=raw(dict(q,cohort='extra' if cohort=='dev' else 'repeat'),U)
                earlier=load(old);cols=np.r_[0:35,37:61];eq(t[:,cols],earlier['trace'][:,cols]);eq(d['paramsLog'],earlier['paramsLog']);eq(d['supportLog'],earlier['supportLog'])
                checks.append(dict(key(q),ticks=len(t),old='../uncertainty_v7/'+str(old.relative_to(U)),sha256=sha(old)))
            if set(p)==set('AB') and outcome['complete']:
                tests={c:probe(q['route'],c,H/'runs/exam') for c in 'AB'}
                if len(p)==3:
                    mem,b,e=score_one(q,d,q['rule'],'own',tests)
                    for r in [mem,*b,*e]:r['mode']=q0
                    memory.append(mem);curves.extend(b);proof.extend(e)
                else:
                    deploy,base,slope,*_=fit(t,q['rule'],times);close(flat(deploy),d['paramsLog'][times,:18],2e-8)
                    for j,start in enumerate(times):
                        test=tests[p[j+1]];w=base[j,None,None]+test[-1][None,:,None,None]*slope[j,None,None];v=exam(test,w)[0]
                        gate=d['gates'][2*j+2:2*j+4];a=(t[:,1]>=gate[0,0])&(t[:,1]<gate[1,3]);h=ts[2*j+2];b=ts[2*j+3]
                        visits.append(dict(key(q),phase=j+2,visit=1+j//2,target=p[j+1],event=es[j]['event'],when_s=t[start,0],long_cm=v[0],yaw=v[1],pair=rms(t[a,2]*100),first=h['arc_RMS_cm'],out=h['out_cm'],next_arc=b['arc_RMS_cm'],out2=b['out_cm'],e6=es[j]['e6_cm']))
        except Exception:print(file);raise
    for k,x in [('records',rows),('cases',cases),('turns',turns),('events',ev),('visits',visits),('memory',memory),('curve',curves),('proof',proof),('replay',checks)]:
        if x:save(cohort+'_'+k,x)
    print('PASS',cohort,len(rows),'runs',len(turns),'turns',sum(r['ticks'] for r in rows),'ticks',flush=True)
if __name__=='__main__':
    for g in (sys.argv[1:] or GROUPS):study(g)
