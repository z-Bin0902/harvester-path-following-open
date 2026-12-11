"""Learn from each driving policy's own commands and errors on the four sign changes."""
from pathlib import Path

import numpy as np

from reversal_plan import START, read, save
from learn import episode, pack, unpack

REVERSALS = (3,5,11,13)  # Zero-based indices in the native 17-segment path.
SPEED_TOL = 1e-9


def phase_data(folder):
    phase=np.loadtxt(folder/"phase_trace.csv",delimiter=",",ndmin=2)
    seg=np.loadtxt(folder/"segments.csv",delimiter=",",ndmin=2)
    t,station,error,valid=phase.T
    assert np.all(np.isfinite(phase)) and seg.shape==(17,4)
    assert np.array_equal(np.flatnonzero(seg[:,2]*seg[:,3]<-1e-12),REVERSALS)
    assert np.allclose(t,np.arange(len(t))*.2,rtol=0,atol=1e-8)
    masks=np.array([(station>=seg[k,0])&(station<seg[k,0]+seg[k,1])&(valid>.5) for k in REVERSALS])
    turns=((station>=seg[1,0])&(station<seg[8,0]) | (station>=seg[9,0])&(station<seg[16,0]))&(valid>.5)
    assert not np.any(masks.sum(axis=0)>1) and not np.any(masks.any(axis=0)&~turns)
    return error*100.,masks,turns


def prefix_cost(error,masks):
    counts=np.cumsum(masks,axis=1)
    squares=np.cumsum(np.where(masks,error[None,:]**2,0.),axis=1)
    values=np.sqrt(squares/np.maximum(1,counts))
    return .65*values.mean(axis=0)+.15*values.max(axis=0)


def measured(folder):
    folder=Path(folder)
    result=read(folder/"result.json")
    c=read(folder/"request.json")["scene"]
    file=folder/"reversal_metrics.json"
    if file.exists():
        m=read(file)
        assert m["network_sha256"]==result["network_sha256"]
        return m
    m=dict(network_sha256=result["network_sha256"],case_id=c["case_id"],speed=c["speed_mps"],
           safe=result["safe"],complete=result["complete"],base_cost=result["cost"],
           cost=1000.,switch=None,turns=None,segments=[None]*4,counts=[0]*4)
    if result.get("native_trajectory") is not False:
        error,masks,turns=phase_data(folder)
        m["counts"]=masks.sum(axis=1).tolist()
        if result["safe"]:
            assert len(error)==result["ticks"] and min(m["counts"])>=4
            def rms(mask):
                return float(np.sqrt(np.mean(error[mask]**2)))
            m.update(segments=[rms(mask) for mask in masks],turns=rms(turns),switch=rms(masks.any(axis=0)))
            if abs(c["speed_mps"]-2.)<SPEED_TOL:
                m["cost"]=.65*np.mean(m["segments"])+.15*max(m["segments"])+.20*result["cost"]
            else:
                m["cost"]=result["cost"]
    save(file,m)
    return m


def task_episode(folder):
    x,action,reward,summary=episode(folder)
    m=measured(folder)
    if abs(m["speed"]-2.)>=SPEED_TOL:
        return x,action,reward,summary
    error,masks,_=phase_data(folder)
    running=prefix_cost(error,masks)
    switch_step=-np.diff(np.r_[0.,running])
    n=len(x)
    assigned=.20*reward.copy()
    # Error observed at tick k credits the action at k-1. The first tick has
    # no predecessor; an invalid terminal observation belongs to the last action.
    assigned[0]+=switch_step[0]
    np.add.at(assigned,np.minimum(np.arange(len(switch_step)-1),n-1),switch_step[1:])
    if summary["safe"]:
        assert abs(-assigned.sum()-m["cost"])<1e-5
    assigned[-1]+=-m["cost"]-assigned.sum()
    assert np.all(np.isfinite(assigned)) and abs(assigned.sum()+m["cost"])<1e-7
    return x,action,assigned,dict(summary,cost=float(m["cost"]))


def transform(gains):
    """Fold a preview timing change and channel gains into the existing first layer."""
    params=unpack(read(START))
    preview=[6,*range(9,22)]  # Current curvature and all thirteen known future samples.
    T=np.eye(22)
    for j,dest in enumerate(preview):
        position=float(np.clip(j+2*gains[8],0,13))
        left=int(position);alpha=position-left
        T[dest,:]=0
        T[dest,preview[left]]=1-alpha
        T[dest,preview[min(left+1,13)]]+=alpha
    T[6,preview[4]]+=gains[9]
    T[6,preview[0]]-=gains[9]
    for value,indices in zip(gains[:7],((0,),(1,),(3,4),(5,7,8),tuple(preview[:5]),tuple(preview[5:9]),tuple(preview[9:]))):
        T[list(indices)]*=np.exp(value)
    params[0]=params[0]@T
    params[4]*=np.exp(gains[7]);params[5]*=np.exp(gains[7])
    return pack(params)
