"""On-policy clipped PPO for the deployed, reflection-symmetric steering actor."""
from pathlib import Path
from runpy import run_path

import numpy as np

from design import ROOT, read
previous=run_path(str(ROOT/"tests/rl_hidden_closed_loop/learn.py"))
_censored=previous["_censored"]
_backsum=previous["_backsum"]


KEYS=("w1","b1","w2","b2","w3","b3")
SIGN=np.full(22,-1.);SIGN[2]=1.


def unpack(network):
    params=[np.asarray(network[k],dtype=float) for k in KEYS]
    params[4]=params[4].reshape(-1)
    params[5]=params[5].reshape(())
    assert [p.shape for p in params]==[(64,22),(64,),(64,64),(64,),(64,),()]
    return params


def pack(params):
    return {k:np.asarray(v,dtype=np.float32).tolist() for k,v in zip(KEYS,params)}


def forward(x,params):
    w1,b1,w2,b2,w3,b3=params
    twins=np.vstack((x,x*SIGN))
    h1=np.maximum(twins@w1.T+b1,0)
    h2=np.maximum(h1@w2.T+b2,0)
    y=np.tanh(h2@w3+b3)
    n=len(x)
    return .5*(y[:n]-y[n:]),(twins,h1,h2,y)


def backward(tape,params,dmu):
    x,h1,h2,y=tape
    dy=.5*np.r_[dmu,-dmu]*(1-y*y)
    d2=dy[:,None]*params[4]*(h2>0)
    d1=(d2@params[2])*(h1>0)
    return [d1.T@x,d1.sum(axis=0),d2.T@h1,d2.sum(axis=0),dy@h2,dy.sum()]


def episode(folder):
    s=read(folder/"result.json");j=read(folder/"request.json")
    assert s["phase"]==j["phase"]=="train" and s["sigma"]>0 and s["network_sha256"]==j["network_sha256"]
    data=np.loadtxt(folder/"trace.csv",delimiter=",",ndmin=2)
    assert data.shape==(s["ticks"],26) and np.all(np.isfinite(data))
    valid=data[:,-1]>.5
    n=int(valid.sum());assert n>=2 and np.array_equal(valid,np.arange(len(valid))<n)
    t=data[:,0];x=data[:,1:23];a=data[:,23];u=data[:,24]
    assert np.all(abs(a)<=1+1e-10) and np.max(abs(u-np.clip(np.r_[0,u[:-1]]+np.deg2rad(3.2)*a,-np.deg2rad(32),np.deg2rad(32))))<1e-7
    # The potential below is the original cumulative stage cost at each tick.
    # Differences telescope; the terminal adjustment preserves the native 1000 failure cost.
    curved=abs(x[:,6])>1e-7
    arc_idx=np.flatnonzero(curved)
    bend=curved.copy()
    if len(arc_idx):
        last=arc_idx[-1]
        bend[last+1:last+31]=True
    initial=t<6
    error=200*x[:,0]
    potential=np.zeros(len(t))
    for sel,coefficient in ((initial,.018),(bend,1.),(~(initial|bend),.32)):
        count=np.cumsum(sel)
        potential+=coefficient*np.sqrt(np.cumsum(np.where(sel,error**2,0))/np.maximum(1,count))
    if s["safe"]:assert abs(potential[-1]-s["cost"])<1e-6
    step=-np.diff(np.r_[0,potential])
    rewards=np.zeros(n)
    rewards[0]+=step[0]
    for i,value in enumerate(step[1:]):
        rewards[min(i,n-1)]+=value
    rewards[-1]+=-s["cost"]-rewards.sum()
    assert abs(rewards.sum()+s["cost"])<1e-7
    return x[:n],a[:n],rewards,s


def values(x,time):
    # Fit the critic from the current training batch only, with no actions, weights or labels from MPC.
    e=abs(x)
    z=time/50
    return np.column_stack((np.ones(len(x)),z,z*z,np.minimum(1,z*5),e[:,:9],
                  np.clip(e[:,0]**2,0,4),abs(x[:,7]-x[:,5]),e[:,[9,14,21]],(e[:,6]>.01).astype(float)))


def advantages(episodes):
    # Leave-one-rollout-out baseline for the maximum term of the original 60/40 objective.
    # Given the other sampled episodes, their maximum is independent of this episode's actions.
    costs=np.array([ep[3]["cost"] for ep in episodes])
    feats=[];returns=[];rewards=[]
    for i,(x,_,r,_) in enumerate(episodes):
        risk=.6*r.copy()
        risk[-1]-=.4*len(episodes)*max(0.,costs[i]-np.max(np.delete(costs,i)))
        feats.append(values(x,np.arange(len(x))*.2));returns.append(_backsum(risk,1.));rewards.append(risk)
    gram=[f.T@f/len(f) for f in feats]; cross=[f.T@y/len(f) for f,y in zip(feats,returns)]
    ridge=np.eye(gram[0].shape[0])*.09;ridge[0,0]=.003
    result=[]
    for i,(f,r) in enumerate(zip(feats,rewards)):
        w=np.linalg.solve(sum(gram)-gram[i]+ridge,sum(cross)-cross[i])
        v=f@w
        result.append(_backsum(r+np.r_[v[1:],0.]-v,.98))
    a=np.concatenate(result)
    return (a-a.mean())/max(a.std(),1e-8)


def fit(network,folders,seed,sigma,*,episode_loader=episode):
    episodes=[episode_loader(Path(f)) for f in folders]
    assert len({ep[3]["network_sha256"] for ep in episodes})==1
    assert all(abs(ep[3]["sigma"]-sigma)<1e-8 for ep in episodes)
    x=np.concatenate([ep[0] for ep in episodes]);a=np.concatenate([ep[1] for ep in episodes])
    advantage=advantages(episodes)
    base=unpack(network);mu,_=forward(x,base);log_old,_=_censored(a,mu,sigma)
    mid=abs(mu)<.35
    exploration=float(np.sqrt(np.mean((a[mid]-mu[mid])**2)))
    if mid.sum()>=100:assert .65*sigma<exploration<1.35*sigma,(exploration,sigma)
    clip=.20;kl_cap=.075;lr=.00045

    def objective(weights):
        proposed,_=forward(x,weights);logp,_=_censored(a,proposed,sigma)
        ratio=np.exp(np.clip(logp-log_old,-30,30))
        objective=np.mean(np.minimum(ratio*advantage,np.clip(ratio,1-clip,1+clip)*advantage))
        return float(objective),float(.5*np.mean(((proposed-mu)/sigma)**2))

    params=[p.copy() for p in base];mom=[np.zeros_like(p) for p in base];var=[p.copy() for p in mom]
    best=[p.copy() for p in base];baseline,_=objective(base);best_obj=baseline;best_kl=0.;step=0
    rng=np.random.default_rng(seed)
    for _ in range(7):
        for ix in np.array_split(rng.permutation(len(x)),4):
            current,tape=forward(x[ix],params);logp,dl=_censored(a[ix],current,sigma)
            ratio=np.exp(np.clip(logp-log_old[ix],-30,30));adv=advantage[ix]
            active=((adv>=0)&(ratio<1+clip))|((adv<0)&(ratio>1-clip))
            g=backward(tape,params,adv*ratio*dl*active/len(ix))
            step+=1
            for j,grad in enumerate(g):
                mom[j]=.9*mom[j]+.1*grad;var[j]=.999*var[j]+.001*grad**2
                params[j]=params[j]+lr*(mom[j]/(1-.9**step))/(np.sqrt(var[j]/(1-.999**step))+1e-8)
            trial=unpack(pack(params));obj,kl=objective(trial)
            if kl<=kl_cap and obj>best_obj:
                best,best_obj,best_kl=trial,obj,kl
            if kl>kl_cap:
                f=min(.90,.95*np.sqrt(kl_cap/kl))
                for _ in range(6):
                    limited=unpack(pack([u+f*(v-u) for u,v in zip(base,trial)]));value,dist=objective(limited)
                    if dist<=kl_cap and value>best_obj:best,best_obj,best_kl=limited,value,dist
                    f*=.5
                break
        else:continue
        break
    new_mu,_=forward(x,best)
    return pack(best),dict(ticks=len(x),episodes=len(episodes),complete=sum(e[3]["complete"] for e in episodes),
        costs=[e[3]["cost"] for e in episodes],sigma=sigma,observed_noise_rms=exploration,steps=step,
        objective_gain=best_obj-baseline,kl=best_kl,mean_changed_deg=float(3.2*np.mean(abs(new_mu-mu))),
        changed_by_tensor={k:int(np.count_nonzero(v-u)) for k,u,v in zip(KEYS,base,best)})
