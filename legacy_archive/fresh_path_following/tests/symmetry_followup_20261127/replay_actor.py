"""Offline, one-step replay of the frozen M-s04 actor, without running a vehicle simulator."""
import csv
import hashlib
import json
from math import comb
from pathlib import Path
import runpy

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
RESULTS = ROOT / 'results'
RUNS = RESULTS / 'force_switch_20261127/runs'
OUT = RESULTS / 'symmetry_followup_20261127'
SIGN = np.array([-1,-1,1,-1,-1,-1,-1,-1,-1,-1,-1,-1], dtype=np.float32)
GROUPS = {'tracking_errors': [0,1], 'body_motion': [2,3,4], 'measured_steer': [5],
          'measured_steer_rate': [8], 'previous_command': [7], 'current_curvature': [6],
          'preview_curvatures': [9,10,11]}
READ = runpy.run_path(str(ROOT/'tests/force_switch/analyze.py'))['read_mat_matrices']


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_csv(name, rows):
    with (OUT/name).open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def frozen_network():
    policy = RESULTS/'rl_bc_coverage_r4_20261112/bc_M_s04/bc_policy.mat'
    network = RESULTS/'rl_closed_loop_search_20261124/network.json'
    provenance = json.loads((RESULTS/'rl_hidden_closed_loop_20261124/training_inputs.json').read_bytes())
    assert digest(policy)==provenance['source_policy_sha256']=='3820c71852a3b6bab39a8ea5a28ab5251a873c3fb75c8c3f8009f4949c82f6a8'
    assert digest(network)==provenance['network_sha256']=='07929b2da9459eb44cc958bca52d37c6d4320e6e71426fc08f7dad55c76a5a4d'
    return {k:np.asarray(v,dtype=np.float32) for k,v in json.loads(network.read_bytes()).items()}


def action(net,x):
    # MATLAB actor uses single precision. The returned action is normalized.
    h1=np.maximum(x.astype(np.float32)@net['w1'].T+net['b1'],0)
    h2=np.maximum(h1@net['w2'].T+net['b2'],0)
    return np.tanh(h2@net['w3']+net['b3']).astype(np.float64)


def load(folder):
    with (folder/'series.csv').open() as f:
        scored=list(csv.DictReader(f))
    base='/r/logs/policy_trace/'
    control='/r/logs/controller/values'
    ds=READ(folder/'run.mat',[base+'values',base+'t',control])
    n=len(scored)
    t=np.asarray(ds[base+'t']).ravel()[:n]
    assert np.allclose(t,[float(r['t_s']) for r in scored],atol=1e-10,rtol=0)
    assert np.all(np.asarray(ds[control])[[4,10],:n]>.5)
    z=np.asarray(ds[base+'values']).T[:n]
    assert np.allclose(z[:,13],[float(r['delta_cmd_rad']) for r in scored],atol=1e-12,rtol=0)
    assert np.allclose(z[1:,7]*32,np.rad2deg(z[:-1,13]),atol=1e-7,rtol=0)
    return t,z


def forward_checks(net, t, z, name):
    x=z[:,:12]
    req=action(net,x)
    degrees=3.2*req
    total=np.clip(32*x[:,7]+degrees,-32,32)
    diff=degrees-3.2*z[:,12]
    err=float(max(abs(diff)))
    cerr=float(max(abs(total-np.rad2deg(z[:,13]))))
    assert err<2e-5 and cerr<2e-5,(name,err,cerr)
    mirror=3.2*action(net,x*SIGN)
    defect=degrees+mirror
    table=[dict(run=name,t_s=round(ti,7),increment_deg=a,mirrored_increment_deg=b,
                mirror_sum_deg=c,recorded_increment_deg=d*3.2) for ti,a,b,c,d in zip(t,degrees,mirror,defect,z[:,12])]
    return table,dict(run=name,scored_ticks=len(t),max_increment_replay_error_deg=err,
        max_command_replay_error_deg=cerr,mean_abs_mirror_error_deg=float(np.mean(abs(defect))),
        max_abs_mirror_error_deg=float(max(abs(defect))),argmax_t_s=float(t[np.argmax(abs(defect))]))


def paired_replay(net, source, target, run):
    t,b=source
    tt,f=target
    n=min(len(tt),len(t))
    assert np.array_equal(t[:n],tt[:n])
    t,b,f=t[:n],b[:n,:12],f[:n,:12]
    keys=list(GROUPS)
    ng=len(keys)
    mask_count=2**ng
    masks=np.zeros((mask_count,12),dtype=bool)
    for i in range(mask_count):
        for j,key in enumerate(keys):
            if i&(1<<j):
                masks[i,GROUPS[key]]=True
    mixed=np.where(masks[:,None,:],f[None,:,:],b[None,:,:])
    increments=3.2*action(net,mixed.reshape(-1,12)).reshape(mask_count,n)
    shap=np.zeros((ng,n))
    for j in range(ng):
        bit=1<<j
        for i in range(mask_count):
            if not i&bit:
                shap[j]+=(increments[i|bit]-increments[i])/(ng*comb(ng-1,i.bit_count()))
    total=increments[-1]-increments[0]
    assert np.allclose(shap.sum(axis=0),total,atol=1e-9,rtol=0)
    carry=32*(f[:,7]-b[:,7])
    cmd=np.clip(32*f[:,7]+increments[-1],-32,32)-np.clip(32*b[:,7]+increments[0],-32,32)
    sol=[]
    for k,ti in enumerate(t):
        out=dict(run=run,t_s=round(ti,7),zero_increment_deg=increments[0,k],force_increment_deg=increments[-1,k],
                 force_minus_zero_increment_deg=total[k],previous_command_carry_deg=carry[k],
                 force_minus_zero_applied_deg=cmd[k],clamp_contribution_deg=cmd[k]-carry[k]-total[k])
        for j,key in enumerate(keys):
            out[key+'_shapley_deg']=shap[j,k]
            out[key+'_one_swap_deg']=increments[1<<j,k]-increments[0,k]
        out['nonadditivity_deg']=total[k]-sum(out[key+'_one_swap_deg'] for key in keys)
        sol.append(out)
    return sol


def preview_history_interaction(net, traces):
    """Keep both measured states at the switch and manipulate their common far preview."""
    t,b=traces['s06_off_0_RL']
    tt,f=traces['s06_straight_-1000_RL']
    rows=[]
    for i in np.flatnonzero((t>=17-1e-9)&(t<=17.4+1e-9)):
        assert tt[i]==t[i] and np.array_equal(b[i,9:12],f[i,9:12])
        for preview in [b[85,11],b[86,11]]:
            xb,xf=b[i,:12].copy(),f[i,:12].copy()
            xb[11]=xf[11]=preview
            xb_history=xb.copy()
            xb_history[7]=xf[7]
            xf_history=xf.copy()
            xf_history[7]=xb[7]
            z=3.2*action(net,np.stack([xb,xf,xb_history,xf_history]))
            rows.append(dict(t_s=round(t[i],7),common_far_preview_norm=preview,
                             observed_at_tick=bool(b[i,11]==preview),
                             force_minus_zero_increment_deg=z[1]-z[0],
                             previous_command_swap_zero_background_deg=z[2]-z[0],
                             previous_command_swap_forced_background_deg=z[1]-z[3]))
    return rows


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    net=frozen_network()
    traces={}
    logs=[]
    audits=[]
    for folder in sorted(RUNS.glob('*_RL')):
        t,z=load(folder)
        traces[folder.name]=(t,z)
        log,audit=forward_checks(net,t,z,folder.name)
        logs.extend(log)
        audits.append(audit)
    assert len(audits)==14
    pairs=[]
    for run,target in traces.items():
        if '_off_' in run:
            continue
        pairs.extend(paired_replay(net,traces[run[:3]+'_off_0_RL'],target,run))
    write_csv('replay_mirror_ticks.csv',logs)
    write_csv('replay_audit.csv',audits)
    write_csv('replay_counterfactual.csv',pairs)
    write_csv('replay_preview_history.csv',preview_history_interaction(net,traces))
    print(f'{len(audits)} runs, {len(logs)} scored decisions, {len(pairs)} paired interventions; max error {max(r["max_increment_replay_error_deg"] for r in audits):.4g} degrees')

if __name__=='__main__':
    main()
