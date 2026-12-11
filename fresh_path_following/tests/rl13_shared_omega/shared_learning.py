"""Use only the steering policy's own sensor trajectories and realized return."""
import numpy as np
from shared_plan import OUT, START, SW, read, save, digest, immutable
from omega_score import true_windows
import learn

LOW={'turns_exit':.62,'exit':.25,'switch':.08,'straight':.04,'initial':.01}
HIGH={'mean4':.48,'max4':.17,'exit':.24,'turns':.08,'straight':.02,'initial':.01}
METRICS=('initial','straight',*SW,'switch','turns','exit1','exit2','exit','turns_exit')


def observations(folder):
    raw=np.loadtxt(folder/'phase_trace.csv',delimiter=',',ndmin=2)
    seg=np.loadtxt(folder/'segments.csv',delimiter=',',ndmin=2)
    t,station,err,valid=raw.T
    s=read(folder/'result.json')
    assert len(t)==s['ticks'] and seg.shape==(17,4) and np.all(np.isfinite(raw))
    assert np.allclose(t,np.arange(len(t))*.2,rtol=0,atol=1e-8)
    assert np.array_equal(np.flatnonzero(seg[:,2]*seg[:,3]<-1e-12),(3,5,11,13))
    # Phase starts latch the first time the sensor projection reaches a boundary.
    station=np.maximum.accumulate(station)
    masks,_=true_windows(t,station,seg,s['complete'])
    masks['turns_exit']=masks['turns']|masks['exit']
    masks={k:m&(valid>.5) for k,m in masks.items()}
    return 100*err,masks


def compute(folder,need_curve=False):
    cache=folder/'sensor_metrics.json';s=read(folder/'result.json')
    if cache.exists() and not need_curve:
        value=read(cache);assert value['network_sha256']==s['network_sha256'];return value
    c=read(folder/'request.json')['scene']
    data=dict(safe=bool(s['safe']),speed=c['speed_mps'],wave=c['wave'],case_id=c['case_id'],
        network_sha256=s['network_sha256'],cost=1000.,**{k:None for k in METRICS})
    curve=None
    if s.get('native_trajectory') is not False:
        error,masks=observations(folder)
        prefix={}
        for k in METRICS:
            m=masks[k]
            path=np.sqrt(np.cumsum(np.where(m,error**2,0.))/np.maximum(1,np.cumsum(m)))
            prefix[k]=path
            if s['safe']:
                assert m.any(),(folder,k)
                data[k]=float(path[-1])
        stack=np.array([prefix[k] for k in SW])
        prefix.update(mean4=stack.mean(axis=0),max4=stack.max(axis=0))
        terms=HIGH if c['speed_mps']==2 else LOW
        curve=sum(weight*prefix[k] for k,weight in terms.items())
        if s['safe']:data['cost']=float(curve[-1])
    immutable(cache,data)
    return (data,curve) if need_curve else data


def normalized_episode(folder,scales):
    x,a,_,s=learn.episode(folder)
    m,curve=compute(folder,True)
    scale=scales[str(m['speed'])]
    increments=-np.diff(np.r_[0.,curve])*scale
    reward=np.zeros(len(x))
    reward[0]=increments[0]
    np.add.at(reward,np.minimum(np.arange(len(increments)-1),len(x)-1),increments[1:])
    target=m['cost']*scale
    reward[-1]+=-target-reward.sum()
    assert np.all(np.isfinite(reward)) and abs(target+sum(reward))<1e-6
    return x,a,reward,dict(s,cost=float(target))


def basis_and_scale(plan):
    summary=OUT/'learning_basis.json'
    if summary.exists():return read(summary)
    params=learn.unpack(read(START))
    moments={k:[] for k in ('switch','low','exit','straight')}
    values={}
    for panel in plan['bank']:
        for c in panel:
            folder=OUT/'bank'/c['case_id'];m=compute(folder)
            assert m['safe']
            values.setdefault(str(c['speed_mps']),[]).append(m['cost'])
            x=np.loadtxt(folder/'trace.csv',delimiter=',',ndmin=2)[:,1:23]
            _,(_,_,h,y)=learn.forward(x,params)
            h=np.column_stack((h,np.ones(len(h))))*(1-y[:,None]**2)
            jac=.5*(h[:len(x)]-h[len(x):])
            _,masks=observations(folder)
            if c['speed_mps']==2:
                sw=masks['switch'].copy()
                for j in range(1,5):sw[:-j]|=masks['switch'][j:]
                groups={'switch':sw,'exit':masks['exit'],'straight':masks['straight']}
            else:groups={'low':masks['turns_exit'],'straight':masks['straight']}
            for k,sel in groups.items():
                mat=jac[sel]
                moments[k].append(mat.T@mat/len(mat))
    grams={k:np.mean(v,axis=0) for k,v in moments.items()}
    a=grams['switch'];b=.55*grams['low']+.35*grams['exit']+.10*grams['straight']
    ridge=max(1e-7,1e-3*np.trace(b)/len(b))
    chol=np.linalg.cholesky(b+np.eye(len(b))*ridge)
    temp=np.linalg.solve(chol,a)
    white=np.linalg.solve(chol,temp.T).T
    val,rot=np.linalg.eigh(.5*(white+white.T))
    dirs=np.linalg.solve(chol.T,rot[:,-8:][:,::-1]).T
    for i,d in enumerate(dirs):
        d*=np.sign(d[np.argmax(abs(d))])
        d/=max(np.sqrt(d@a@d),1e-6)
        # Unit amplitude corresponds to unit normalized-action RMS at switches.
        # Limit extrapolation along extremely weak readout coordinates.
        d*=min(1.,3.0*np.linalg.norm(params[4]) / (.13*np.linalg.norm(d)))
    info=dict(directions=dirs.tolist(),eigenvalues=val[-8:][::-1].tolist(),ridge=float(ridge),
        initial_sha256=digest(START),scales={k:10/max(1.,float(np.median(v))) for k,v in values.items()},
        training_base_costs=values,reference_episodes=sum(map(len,values.values())))
    immutable(summary,info)
    return info


def readout(dirs,coeff):
    params=learn.unpack(read(START))
    delta=coeff@dirs
    params[4]=params[4]+delta[:-1];params[5]=params[5]+delta[-1]
    return learn.pack(params)


def training_score(folders,refs):
    ms=[compute(f) for f in folders]
    failures=sum(not m['safe'] for m in ms)
    if failures:return 1000+failures
    def ratios(which,key):
        aa=[(m[key],r[key]) for m,r in zip(ms,refs) if (m['speed']==2)==which]
        return np.array([x/max(y,.2) for x,y in aa])
    each=np.array([ratios(True,k).mean() for k in SW])
    scalar=.48*each.mean()+.17*each.max()+.15*ratios(True,'exit').mean()+.08*ratios(True,'turns').mean()+.12*ratios(False,'turns_exit').mean()
    for hi,key,w in ((True,'exit',2.3),(False,'exit',1.5),(False,'turns_exit',2.4),(False,'straight',.30)):
        scalar+=w*np.mean(np.maximum(0,ratios(hi,key)-1.))
    return float(scalar)
