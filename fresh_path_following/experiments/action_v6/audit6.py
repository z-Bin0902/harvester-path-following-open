"""Score complete and stopped trips. True geometry, never used by the learner."""
from data6 import *
from query6 import plans
from identify import audit_model
from scipy.signal import lfilter
cols=np.r_[0:35,37:61]
ZONES={'A':[.70,.72,.45,.032,0,0,200,.02],'B':[.29,.21,.23,.105,0,0,2100,.10],'C':[.70,.72,.18,.032,0,0,200,.02]}
def switches(q,d):
    t=d['trace'];p=q['pattern']
    if p=='mix':return np.rint(np.asarray(d['result']['change_s'],dtype=float)*5).astype(int)
    return np.array([next(iter(np.flatnonzero(t[:,1]>=x)),len(t)) for x in d['cuts']])
def audit(q,d,o,ref):
    t=d['trace'];z=lookup(d);n=len(t);u=t[:,15];prev=t[:,11];i=np.arange(n);k=min(n,len(ref['trace']))
    p=q['pattern'];m=q['mode'];times=switches(q,d)
    if m in ('average','maximum','constant','joint') and q['cohort'] in ('timing','continued','speedtest'):
        m='bothFree_reserve'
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
    return times,fail
