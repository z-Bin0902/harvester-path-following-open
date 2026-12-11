"""Blind operational readout of cross-trip and first-bend learning on new matched routes."""
import argparse
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from study import ARMS, SEEDS, OUT, ROOT, CODE, job, read, retain, scene, submit, fleet
from launch_final import hashfile

def register():
    routes=[]
    for i,(radius,length,spacing,trans) in enumerate([(5.483197,47.83,3.114,2.928),(5.682413,45.96,3.217,2.991)]):
        for wave in [False,True]:
            routes.append(scene(('M','N')[i]+('_wave' if wave else '_steady'),radius,length,spacing,trans,
                                833879+i, (2350+400*i)*wave,2,1 if i else -1))
    p=dict(routes=routes,seeds=SEEDS,groups=['P0','P1','T0','T1'],
           design='P0/P1 start from PPO15, T0/T1 inherit all six training trips of the selected method for the corresponding seed. In all four groups explore identically on bend one until its recovery window closes. Groups ending 1 take one on-policy update at that boundary. For the remaining drive all four execute the policy mean, with no further gradients. Compare each 1 against its own 0 for causal second-turn effect; T0 vs P0 measures accumulated learning. Each matched geometry/condition has three paired exploration seeds. No reset between bends.',
           selection='Use only the three no-exploration validation runs at trip six per method and the shared pretraining checkpoint. Rank by all-route completion, then prefer mean long-arc RMS no greater than initial, then most sustained exits, then lowest mean complete-turn-2 RMS, then lowest mean whole RMS. Fixed tie order penalty,short,turn,critic,gae,band. Take all three actors of the selected method, never pick a seed.',
           timing='Supplement specified after initial G-J engineering results and before evaluating the two reserved M/N geometries. MATLAB trajectories must be newly generated. Distinguish conditional exploratory selection from primary registered ablations.')
    retain(OUT/'readout_protocol.json',p)
    runtime=OUT/'readout_runtime';runtime.mkdir(exist_ok=True)
    for name, new_name, edits in [('bend_case.m','readout_case.m',[('function bend_case(','function readout_case('),('learner=BendLearner(','learner=ReadoutBendLearner(')]),
          ('bend_worker.m','readout_worker.m',[('function bend_worker(','function readout_worker('),('bend_case(root,out,job','readout_case(root,out,job'),
          ('Simulink.fileGenControl(','addpath(fullfile(root,\'tests\',\'online_omega_bends\'),fullfile(root,\'tests\',\'online_omega_bends\',\'readout_suite\'));\nSimulink.fileGenControl(')])]:
        s=(CODE/name).read_text()
        for before,after in edits:
            assert s.count(before)==1;s=s.replace(before,after)
        file=runtime/new_name
        if file.exists():assert file.read_text()==s
        else:file.write_text(s)
    retain(OUT/'readout_implementation.json',{str(f.relative_to(ROOT)):hashfile(f) for f in [Path(__file__),HERE/'ReadoutBendLearner.m',*runtime.glob('*.m')]})
    return p
def calc(folder):
    # Use the scored header truth only to validate/select on V_wave, never to update a policy.
    data=np.genfromtxt(folder/'series.csv',delimiter=',',names=True)
    sg=np.loadtxt(folder/'segments.csv',delimiter=',');t=data['t_s'];s=data['s_truth_m'];e=100*data['ey_truth_m']
    sys.path.insert(0,str(ROOT/'tests/fusion_continuous'))
    from score import lasting_return,crossed
    b2=(s>=sg[9,0])&(s<sg[16,0]);arcs=((s>=sg[4,0])&(s<sg[5,0]))|((s>=sg[12,0])&(s<sg[13,0]))
    value=lambda m:float(np.sqrt(np.mean(e[m]**2))) if m.any() else 1e5
    return dict(complete=read(folder/'result.json')['complete'],arc=value(arcs),turn2=value(b2),whole=value(np.ones(len(t),bool)),
                recovered=sum(bool(lasting_return(t,e,crossed(t,s,sg[i,0]))['retained']) for i in (8,16)))
def run():
    rp=register();p=read(OUT/'protocol.json');origin=calc(OUT/'runs/evaluation/base')
    ranks={};order=['penalty','short','turn','critic','gae','band']
    for arm in order:
        rows=[calc(OUT/f'runs/evaluation/{arm}/s{s}/e6') for s in SEEDS]
        ranks[arm]=dict(completions=sum(r['complete'] for r in rows),recoveries=sum(r['recovered'] for r in rows),
                        **{k:float(np.mean([r[k] for r in rows])) for k in ('arc','turn2','whole')})
    def key(a):
        r=ranks[a];return (-r['completions'],r['arc']>origin['arc'],-r['recoveries'],r['turn2'],r['whole'],order.index(a))
    selected=min(order,key=key)
    retain(OUT/'readout_selection.json',dict(method=selected,initial=origin,validation=ranks))
    w=read(ROOT/p['actor']['file']);base=(np.r_[np.ravel(w['w3']),np.ravel(w['b3'])].tolist(),read(OUT/'critic_init.json')['value'])
    jobs=[]
    for i,c in enumerate(rp['routes']):
        for seed in SEEDS:
            prev=read(OUT/f'runs/train/{selected}/s{seed}/t6/checkpoint.json')
            for group in rp['groups']:
                state=(prev['head'],prev['value']) if group.startswith('T') else base
                j=job(f'readout/{c["id"]}/s{seed}/{group}',selected,c,state,seed+131071*(1+i//2),group.endswith('1'),True)
                j.update(readout_group=group,training_seed=seed,readout_hash=hashfile(OUT/'readout_protocol.json'))
                jobs.append(j)
    submit(jobs,fleet.workers(OUT),'All 48 blind M/N readout branches complete')
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('mode',choices=['register','serve','run']);mode=ap.parse_args().mode
    if mode=='register':register()
    elif mode=='serve':fleet.serve(6,study=OUT,code=OUT/'readout_runtime',entry='readout_worker',prepare=lambda:None)
    else:run()
