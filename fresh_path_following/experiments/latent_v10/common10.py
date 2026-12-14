"""Score complete and stopped trips. True geometry, never used by the learner."""
from data8 import *
from state10 import inspect
from query6 import plans
from identify import audit_model
from scipy.signal import lfilter
cols=np.r_[0:35,37:61]
ZONES={'A':[.70,.72,.45,.032,0,0,200,.02],'B':[.29,.21,.23,.105,0,0,2100,.10],'C':[.70,.72,.18,.032,0,0,200,.02]}
ZONES['H']=ZONES['A'][:6]+[2100,.02]
ZONES['S']=ZONES['B'][:6]+[200,.10]
def switches(q,d):
    t=d['trace'];p=q['pattern']
    if p=='mix':return np.rint(np.asarray(d['result']['change_s'],dtype=float)*5).astype(int)
    return np.array([next(iter(np.flatnonzero(t[:,1]>=x)),len(t)) for x in d['cuts']])
def audit(q,d,o,ref):
    t=d['trace'];z=lookup(d);n=len(t);u=t[:,15];prev=t[:,11];i=np.arange(n);k=min(n,len(ref['trace']))
    p=q['pattern'];m=q['mode'];times=switches(q,d)
    m='v7Free_reserve'  # driver always uses unconstrained first tick within physical limits and the reserve governor
    for name in ('mode','rule','route','seed','scene','cohort','pattern'):assert d['job'][name]==q[name]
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
        if "Free" not in m:assert (u[21:]>=t[21:,12:14].min(1)-1e-9).all() and (u[21:]<=t[21:,12:14].max(1)+1e-9).all()
        h=d['additional'];target=h[:,1];close(target[21:],np.array([2.,1.8,1.6])[np.nanargmin(h[21:,3:6],axis=1)])
        aux=d['resources'];slip=np.maximum(0,t[:,52:54].mean(1)-t[:,51]);close(aux[:,1],slip)
        close(aux[:,4],np.minimum(1,aux[:,2]/aux[:,3]));duty=np.abs(lfilter([.45],[1,-.55],t[:,11]))/1.05
        rho=aux[:,4]**2
        if '_belt' in m:rho=np.ones(n)
        if '_duty' in m:rho=np.maximum(rho,(prev/1.05)**2)
        if '_smooth' in m:rho=np.maximum(rho,duty)
        if '_reserve' in m:rho=np.maximum(rho,1-(1-duty)**2)
        close(aux[:,5],rho)
        ctrl[21:]+=(slip*aux[:,5])[21:]
        audit_model(q,d)
    mid=t[:,42:44].mean(1);lon=d['longitudinal'];last=np.r_[2.,mid[:-1]];close(mid,lon[:,0]);eq(lon[:,2],0)
    close(lon[:,1],np.clip(np.r_[0.,lon[:-1,1]]+.045*(target-ctrl),-.24,.55))
    close(mid,np.clip(last+np.clip(target+.48*(target-ctrl)+lon[:,1]-last,-.09,.09),1.3,2.7))
    plans(dict(q,mode=m),d)
    first=d['stage1'][21:]
    eq(first[:,16:32],d['supportLog'][21:,16:32])
    close(first[:,32],first[:,48])
    for a in (first[:,32:48],first[:,48:64]):
        assert np.isfinite(a).all() and abs(a).max()<1.05+2e-6 and abs(np.diff(np.c_[t[21:,11],a],axis=1)).max()<=.105+2e-6
    decision_check(q,dict(d,supportLog=d['stage1']),times)
    assert d['job']['mirror']==q['mirror']
    idx=np.unique(np.r_[np.linspace(21,n-1,19,dtype=int),(times[:,None]+np.array([0,1,5,30,100])).ravel(),np.searchsorted(t[:,1],d['gates'][:,2])])
    d["checked9"]=inspect(q,d,idx[(idx>=21)&(idx<n)])
    return times,fail

from witness import coupled,series,signal,driver
from reduced import reduced
from risk6 import measured
from query6 import queries
def decision_check(q,d,times):
    t=d['trace'];m=q['mode'] if q['mode'] in ['joint','rate'] else 'rateSlip';n=len(t);s=d['supportLog'];ix=np.arange(21,n)
    u=s[ix,16:32];a=d['decision'][ix];assert np.isfinite(a).all()
    z,mid,_,old,prev=series(t);r=signal(z,old,'smooth')
    effort,dv=driver(z,old);innovation=(effort-.45*dv)[ix]-r[ix-1]
    close(a[:,9],r[ix]);close(a[:,11],innovation);close(a[:,12:],np.c_[prev[ix],z[ix,3],old[ix]])
    _,L,D=measured(d,ix,u[:,:5]);close(a[:,0],L/100,2e-8);close(a[:,1],(L+D)/100,2e-8)
    chosen=np.unique(np.r_[np.linspace(21,n-1,14,dtype=int),(times[:,None]+np.array([0,1,5,30,100])).ravel()])
    chosen=chosen[(chosen<n)&(chosen>=21)]
    p,_,_,mass,lev=(reduced if m=='rateSlip' else coupled)(t,chosen,s[chosen,None,16:21])
    y=d['decision'][chosen]
    close(y[:,2],p/100,2e-8);close(y[:,10],mass,1e-7);close(y[:,8],lev,1e-6)
    diff=a[:,1]-a[:,0];proj=np.clip(diff*(a[:,2]-a[:,0])/(diff**2+np.finfo(float).eps),0,1)
    gain=diff**2/(diff**2+.01**2*(1+a[:,8]))
    sig=abs(diff)/np.hypot(.05,diff);info=queries(d,ix,u);exp=info['ratio']/(1+info['ratio']);prior=info['both']
    a0=np.mean((1-info['cover'])*exp,1);brake=a0.copy()
    if m.startswith('rate'):prior[:,:5]+=gain[:,None]*(proj[:,None]-prior[:,:5])
    if m.startswith('blend'):prior+=gain[:,None]*(proj[:,None]-prior)
    if m.startswith('full'):prior[:]=1.
    close(prior,s[ix,:16],2e-7)
    mass=a[:,10];fraction=mass/ix
    assert np.all((fraction>=0)&(fraction<=1+1e-9))
    if m.endswith('Nom'):brake*=0
    if m.endswith('Move'):brake*=sig
    if m.endswith('Cost'):brake*=1-(1-sig)**2
    if m.endswith('Risk'):brake=exp.mean(1)*sig
    if m.endswith('Union'):brake*=1-(1-sig)*fraction
    if m.endswith('Mass'):brake*=1-fraction
    if m.endswith('Spread'):brake*=np.sqrt(np.maximum(0,1-fraction))
    if m.endswith('Count'):brake*=50/(50+mass)
    if m.endswith('CountMix'):brake*=1-(1-sig)*mass/(50+mass)
    if m.endswith('Watch'):brake*=1-(1-sig)*(1-abs(innovation)/np.hypot(.05,innovation))
    close(a[:,3:8],np.c_[proj,gain,sig,a0,brake],2e-7);close(d['caution'][ix],brake,2e-7)
    return len(chosen)


from branches import reversal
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
            case['last_'+z]=turns[h].get(z,np.nan)
        case['last_second']=turns[h+1]['out_cm']
        case['last_second_peak']=turns[h+1]['out_peak']
        case['last_pair']=rms(e[out[:,h:h+2].any(1)])
        for v in [1,2]:
            case['all_soft'+str(v)]=np.mean([a['out_cm'] for a in turns if a['domain']=='B' and a['order']==v])
        case['last_side']=turns[h]['side']
    ev=[]
    for j,start in enumerate(times):
        l=event(k,t,j%2,start);l.update(phase=j+2,target=p[j+1] if p!='mix' else 'mixed',visit=1+j//2)
        if start>=len(t):
            assert not o['complete']
            ev.append(l);continue
        ds=s[start:]-s[start];e0=e[start:];u=t[start:start+31]
        if o['complete']:assert (np.diff(ds[:np.searchsorted(ds,30)+1])>0).all()
        for dist in (10,30):
            l[f'e{dist}m_cm']=rms(np.interp(np.linspace(0,dist,dist*10+1),ds,e0)) if len(ds) and ds[-1]>=dist else np.nan
        l.update(dist_m=ds[30] if len(ds)>30 else np.nan,peakdu=peak(u[:,45]),excited=rms(u[:,45]),sat6=sum(abs(u[:,15])>=1.05-1e-8),slew6=sum(abs(u[:,45])>=.105-1e-8),
              pref6=np.mean(2-.4*d['caution'][start:start+31]),speed6=u[:,40].mean(),mid6=u[:,42:44].mean(),gain6=d['decision'][start:start+31,4].mean())
        ev.append(l)
    case.update(new6=ev[0]['e6_cm'],new6band=ev[0]['band6'],back6=ev[1]['e6_cm'])
    for u in ['e10m_cm','e30m_cm','dist_m','peak6_cm','excited','sat6','slew6','speed6','mid6','gain6','pref6','e2_cm','e20_cm']:
        case[u]=ev[0].get(u,np.nan)
    case['mean_ms']=ms.mean();case['first20ms']=max(ms[:21]);case['hot_ms']=max(ms[21:])
    case['over_hot']=int(sum(ms[21:]>200))
    case['adjust']=abs(d['stage1'][21:,48]-t[21:,15]).mean()
    return case,turns,ev,times
