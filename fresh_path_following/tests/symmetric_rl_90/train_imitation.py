"""Fit the tied branches on historical, new expert, and recovery-state labels."""
import json
import runpy

import numpy as np
from train_design import *


def load_datasets():
    actor=runpy.run_path(str(ROOT/'tests/symmetry_followup_20261127/replay_actor.py'))
    previous=ROOT/'results/rl_bc_coverage_r4_20261112/data/teacher_data_M.mat'
    assert digest(previous)=='68a0de12c8a7e7a9c1355ca0144a8232186359a48b87b0a653debb0b4a50f895'
    matrices=actor['READ'](previous,['/expertTrain/obs','/expertTrain/action','/expertHoldout/obs','/expertHoldout/action'])
    def pair(part):
        x,y=(np.asarray(matrices['/'+part+'/'+k],dtype=np.float32) for k in ('obs','action'))
        return x,y.ravel()
    nets=actor['frozen_network']()
    current=np.load(TEACH,allow_pickle=False)
    x=np.asarray(current['X'],dtype=np.float32)
    y=np.asarray(current['y'],dtype=np.float32).reshape(-1)
    source=np.array(current['source']).astype(str)
    assert len(x)==len(y)==len(source) and x.shape[1]==12
    assert np.isfinite(x).all() and np.isfinite(y).all() and np.abs(y).max()<=1.00001
    data=[pair('expertTrain')]
    for kind in ('teacher','correction'):
        mask=source==kind
        assert mask.any(),set(source)
        data.append((x[mask],y[mask]))
    assert len(data[0][0])==30008
    return nets,data,pair('expertHoldout')


def base(params,x):
    h1=np.maximum(x@params['w1'].T+params['b1'],0)
    h2=np.maximum(h1@params['w2'].T+params['b2'],0)
    out=np.tanh(h2@params['w3']+params['b3'])
    return h1,h2,out


def batch(params,x,y,backprop=False):
    z=np.concatenate([x,x*SIGNS])
    h1,h2,out=base(params,z)
    a,b=np.split(out,2)
    err=.5*(a-b)-y
    if not backprop:
        return float(np.sqrt(np.mean(err**2)))
    # Exact chain rule through the two evaluations of the same weights.
    delta=np.concatenate([err,-err])*(1.-out**2)/len(x)
    d2=delta[:,None]*params['w3']*(h2>0)
    d1=(d2@params['w2'])*(h1>0)
    return dict(w1=d1.T@z,b1=d1.sum(0),w2=d2.T@h1,b2=d2.sum(0),w3=h2.T@delta,b3=delta.sum())


def strata(x):
    arc=np.abs(x[:,6])>1e-7
    preview=(np.abs(x[:,9:12])>1e-7).any(axis=1)
    straight=~(arc|preview)
    correcting=(np.abs(x[:,0])>.035)|(np.abs(x[:,1])>.035)
    return [np.flatnonzero(m) for m in (arc,~arc&preview,straight&correcting,straight&~correcting) if m.any()]


def fit():
    params,groups,held=load_datasets()
    gen=np.random.default_rng(SEED)
    first={k:np.zeros_like(v) for k,v in params.items()}
    second={k:np.zeros_like(v) for k,v in params.items()}
    strata_by_source=[strata(x) for x,y in groups]
    history=[]
    def record(step):
        scores=[batch(params,x,y) for x,y in groups+[held]]
        history.append(dict(step=step,**dict(zip(('original_train','new_teacher_train','corrective_train','historical_holdout'),scores))))
    record(0)
    for step in range(1,601):
        xs=[];ys=[]
        for (x,y),bins,n in zip(groups,strata_by_source,[64,96,96]):
            ids=np.concatenate([gen.choice(b,(n+i)//len(bins),replace=True) for i,b in enumerate(bins)])
            assert len(ids)==n
            xs.append(x[ids]);ys.append(y[ids])
        grad=batch(params,np.concatenate(xs),np.concatenate(ys),True)
        lr=.00015 if step<=400 else .00005
        for k,g in grad.items():
            first[k]=.9*first[k]+.1*g
            second[k]=.999*second[k]+.001*g*g
            params[k]=np.asarray(params[k]-lr*(first[k]/(1-.9**step))/(np.sqrt(second[k]/(1-.999**step))+1e-8),dtype=np.float32)
        if step%100==0:record(step)
    store(OUT/'imitation.json',dict(teacher_archive_sha256=digest(TEACH),seed=SEED,
          sample_counts=[len(g[0]) for g in groups],heldout_count=len(held[0]),loss_type='normalized steering increment RMSE',
          checkpoints=history,updates=600,batch_size=256))
    store(OUT/'weights'/'bc.json',serial(params))
    return params
