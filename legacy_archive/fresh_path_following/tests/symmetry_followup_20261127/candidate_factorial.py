"""Fit the preregistered same-state FG-label factorial. No simulated state is consumed."""
import csv
import argparse
import hashlib
import json
from pathlib import Path
import runpy

import numpy as np

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]
OUT = ROOT/'results/symmetry_followup_20261127'
LABELS = OUT/'candidate_labels'
R = runpy.run_path(str(BASE/'replay_actor.py'))
ARMS = ('FG','RL')
CONDITIONS = ('off_0','straight_1000','straight_-1000')
LIMIT = .25  # normalized increment, equivalent to 0.8 degrees per tick
RIDGE = .01
HIST = [0,1,3,4]  # e_y, e_psi, v_y, yaw rate, as scaled in the original inputs


def identity(name):
    s,c,arm=name.split('_',1)[0],name[4:name.rfind('_')],name.rsplit('_',1)[1]
    return int(s[1:]),c,arm


def record_csv(name, rows):
    with (OUT/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def inputs(x, history):
    prior=np.vstack((x[:1],x[:-1]))
    extra=(x-prior)[:,HIST] if history else np.zeros((len(x),4))
    return np.column_stack((x,extra))


def model_data(net, name, d):
    x=np.column_stack([d['obs'+str(i)] for i in range(1,13)])
    t=d['t_s']
    assert np.max(abs(np.diff(t)-.2))<1e-6
    bent=np.abs(x[:,6])>1e-9
    active=np.flatnonzero(bent)
    assert len(active)>0
    bend=np.zeros(len(bent),dtype=bool)
    for i in active:
        bend[i:min(i+31,len(bend))]=True
    a=R['action'](net,x)
    if name.endswith('_RL'):
        old=np.r_[0.,d['applied_rad'][:-1]]
        replay=np.clip(old+np.deg2rad(3.2)*a,-np.deg2rad(32),np.deg2rad(32))
        assert np.max(abs(replay-d['applied_rad']))<2e-6
    else:
        assert np.max(abs(d['applied_rad']-d['teacher_request_rad']))<1e-6
    return dict(name=name,x=x,a=a,y=d['teacher_increment'],bend=bend)


def standardize(f,center,scale):
    return np.column_stack((np.ones(len(f)),np.clip((f-center)/scale,-4.,4.)))


def train(recs, history, students):
    # Equal tick count per design arm and same scene weights. Pair expert/student
    # ticks by index only for subsampling; every label is always queried on its own state.
    names=['s02_off_0_FG','s02_straight_-1000_FG']
    chunks=[];targets=[];ws=[]
    for name in names:
        a=recs[name]; b=recs[name[:-2]+'RL']
        n=min(len(a['a']),len(b['a']))
        for parity,data in [(0,a),(1,b if students else a)]:
            idx=np.arange(parity,n,2)
            chunks.append(inputs(data['x'],history)[idx]);targets.append((data['y']-data['a'])[idx])
            ws.append(np.full(len(idx),1/(n*len(names))))
    f=np.vstack(chunks);y=np.concatenate(targets);w=np.concatenate(ws); assert np.isclose(sum(w),1)
    center=w@f; scale=np.maximum(.02,np.sqrt(w@((f-center)**2)))
    x=standardize(f,center,scale);reg=RIDGE*np.eye(x.shape[1]);reg[0,0]=0
    b=np.linalg.solve(x.T@(w[:,None]*x)+reg,x.T@(w*y))
    return dict(history=history,students=students,step_limit=LIMIT,ridge=RIDGE,center=center.tolist(),
                scale=scale.tolist(),beta=b.tolist(),training_ticks=len(w),history_indices_one_based=[i+1 for i in HIST])


def score(model,rec):
    f=inputs(rec['x'],model['history'])
    d=standardize(f,np.asarray(model['center']),np.asarray(model['scale']))@np.asarray(model['beta'])
    return np.clip(rec['a']+np.clip(d,-model['step_limit'],model['step_limit']),-1.,1.)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--weights-only',action='store_true',help='Use training routes only; no evaluation files are read')
    opt=ap.parse_args()
    net=R['frozen_network'](); recs={}
    names=[f's02_{c}_{a}' for c in ('off_0','straight_-1000') for a in ARMS]
    if not opt.weights_only:
        for n in (6,10,14):
            for c in (CONDITIONS if n==6 else ('off_0',)):
                pair=[f's{n:02d}_{c}_{a}' for a in ARMS]
                if all((LABELS/(name+'.csv')).exists() for name in pair):
                    names.extend(pair)
        assert any(k.startswith('s06') for k in names)
    for name in names:
        d=np.genfromtxt(LABELS/(name+'.csv'),delimiter=',',names=True)
        recs[name]=model_data(net,name,d)
    allrows=[]; models={}
    for mix in (False,True):
        for hist in (False,True):
            label=('student' if mix else 'expert')+'_'+('history' if hist else 'current')
            model=train(recs,hist,mix);models[label]=model
            weightfile=OUT/f'candidate_{label}.json'; payload=json.dumps(model,indent=2)+'\n'
            if weightfile.exists():
                assert weightfile.read_text()==payload,weightfile
            else:
                weightfile.write_text(payload)
    if opt.weights_only:
        return
    for name,rec in recs.items():
        scene,condition,arm=identity(name)
        if scene==2: continue
        pred={'frozen':rec['a'],'odd_projection':.5*(rec['a']-R['action'](net,rec['x']*R['SIGN']))}
        pred.update({k:score(v,rec) for k,v in models.items()})
        for k,yhat in pred.items():
            for phase,mask in [('all',np.ones(len(yhat),dtype=bool)),('bend',rec['bend'])]:
                e=(yhat-rec['y'])[mask]*3.2
                allrows.append(dict(run=name,scene=scene,condition=condition,source=arm,phase=phase,model=k,
                                    n=len(e),rmse_deg=float(np.sqrt(np.mean(e**2))),mae_deg=float(np.mean(abs(e))),
                                    maximum_error_deg=float(np.max(abs(e)))))
    record_csv('candidate_action_scores.csv',allrows)
    manifest=dict(splits={'train':['s02_off_0','s02_straight_-1000'],'test_completed':sorted({name.rsplit('_',1)[0] for name in names if not name.startswith('s02')})},frozen_previously_saw_related_teacher_data=True,
                  labels='Fixed-MPC FG second-order steady-state blended (not MHE-MPC); raw synchronized sensors and previous actually applied control',
                  tests='Logged actions only. Primary per-route scores on curved phases exclude the shared start.',
                  center_scale_training_only=True,training_samples_equal=True,
                  hashes={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in LABELS.glob('*.csv')})
    (OUT/'candidate_factorial_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')

if __name__=='__main__':
    main()
