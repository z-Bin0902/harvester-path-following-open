"""Build dense lookaheads from the causal reference station and speed of every admitted recovery label."""
from pathlib import Path
import hashlib
import json
import runpy
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
CODE = Path(__file__).resolve().parent
OUT = ROOT/'results/dense_preview_90/training'
PREV = ROOT/'results/symmetric_rl_90'
COMMON = list(range(9))+[10,14,21]
TIMES = np.arange(1,14)/5
SIGNS = np.full(22,-1,dtype=np.float32)
SIGNS[2]=1
sys.path.append(str(ROOT/'tests/symmetric_rl_90'))
import train_imitation as original
from train_design import digest,store,serial

def recovery():
    archive=PREV/'teacher/new_labels.npz'
    original_data=np.load(archive,allow_pickle=False)
    cases=json.loads((PREV/'teacher/protocol.json').read_bytes())
    reader=runpy.run_path(str(ROOT/'tests/force_switch/analyze.py'))['read_mat_matrices']
    sparse=original_data['X']
    dense=np.empty((len(sparse),22),np.float32)
    dense[:,:9]=sparse[:,:9]
    hashes={}
    for case in cases:
        cid=case['id']
        folder=PREV/'teacher/runs'/cid
        idx=np.flatnonzero(original_data['group']==cid)
        t=original_data['t'][idx]
        keys=['/r/logs/controller/t','/r/logs/controller/values','/r/logs/sensor/t','/r/logs/sensor/values']
        ds=reader(folder/'run.mat',keys)
        ct,ctrl,st,sensor=[np.asarray(ds[k]) for k in keys]
        ctl=np.searchsorted(ct.ravel(),t+1e-9,side='right')-1
        sen=np.searchsorted(st.ravel(),t+1e-9,side='right')-1
        assert max(abs(ct.ravel()[ctl]-t))<1e-8
        s=ctrl[2,ctl]
        vx=sensor[4,sen]
        assert max(abs(vx-sparse[idx,2]*2))<2e-6
        stations=s[:,None]+np.maximum(vx,0)[:,None]*TIMES
        curve=(stations>=case['lead_in']) & (stations<case['lead_in']+case['radius']*np.pi/2)
        dense[idx,9:]=curve*(1 if case['side']=='left' else -1)*5.2/case['radius']
        hashes[cid]=digest(folder/'run.mat')
    assert np.array_equal(dense[:,COMMON],sparse)
    out=OUT/'recovery_dense.npz'
    if not out.exists():
        np.savez_compressed(out,X=dense,y=original_data['y'],source=original_data['source'])
    chk=np.load(out,allow_pickle=False)
    assert np.array_equal(chk['X'],dense) and np.array_equal(chk['y'],original_data['y'])
    store(OUT/'recovery_audit.json',dict(labels=len(sparse),raw_hashes=hashes,source_sha256=digest(archive),
           dense_sha256=digest(out),all_original_features_bit_equal=True))
    return out

def datasets():
    params,legacy,legacy_held=original_loader()
    hist=np.load(OUT/'historical_dense.npz',allow_pickle=False)
    new=np.load(OUT/'recovery_dense.npz',allow_pickle=False)
    groups=[(hist['X_train'],hist['y_train'].reshape(-1))]
    for name in ('teacher','correction'):
        keep=new['source'].astype(str)==name
        groups.append((new['X'][keep],new['y'].reshape(-1)[keep]))
    held=(hist['X_holdout'],hist['y_holdout'].reshape(-1))
    for (x,y),(old_x,old_y) in zip(groups+[held],legacy+[legacy_held]):
        assert x.dtype==np.float32 and np.array_equal(x[:,COMMON],old_x) and np.array_equal(y,old_y)
        assert np.isfinite(x).all()
    w=np.zeros((64,22),dtype=np.float32);w[:,COMMON]=params['w1']
    params['w1']=w
    return params,groups,held

original_loader=original.load_datasets
original_strata=original.strata

def fit():
    prev=original.TEACH
    def get():
        original.TEACH=prev
        try:return datasets()
        finally:original.TEACH=OUT/'recovery_dense.npz'
    original.load_datasets=get
    original.SIGNS=SIGNS
    original.strata=lambda x:original_strata(x[:,COMMON])
    original.OUT=OUT;original.TEACH=OUT/'recovery_dense.npz'
    original.fit()

if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    recovery()
    if '--fit' in sys.argv:fit()
