"""Generate supervised MPG and on-student MPG queries on a disjoint training geometry."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import concurrent.futures
import time
import fcntl
import numpy as np

CODE=Path(__file__).resolve().parent
ROOT=CODE.parents[1]
OUT=ROOT/'results/symmetric_rl_90/teacher'
MP='/Applications/MATLAB_R2026b.app/bin/matlab'
JAVA=(os.environ.get('MATLAB_JAVA') or str(Path.home() / '.local/opt/temurin_jre_17.0.20.1_1/jdk-17.0.20.1+1-jre/Contents/Home'))
def plan():
    rows=[]
    for g,(rad,lead,exit) in enumerate([(5.35,15,17),(5.65,17,15)]):
        for i,(ey,ep) in enumerate([(.6,10),(-.6,-10),(-.6,5),(-.3,5)]):
            for side,sgn in [('left',1),('right',-1)]:
                for behavior in ('teacher',('raw','projected')[(g+i)%2]):
                    rows.append(dict(id=f'g{g}_{i}_{side}_{behavior}',group=f'g{g}_{i}_{side}',behavior=behavior,
                        side=side,ey=sgn*ey,epsi=sgn*ep,seed=2026112801+g*4+i,radius=rad,lead_in=lead,lead_out=exit))
    return rows

def patched():
    src=(ROOT/'src/anmpc_sfun.m').read_bytes()
    assert hashlib.sha256(src).hexdigest()=='ec8f9afa60f35ca93d9cd5b69814b22a8498bf8657f456f163107923f50e9111'
    s=src.decode(); p='stageSnapshot(block, acfg, qualified, snapshot);'
    assert s.count(p)==1
    s=s.replace(p,p+"""
% Training-only arbitration; preserve the frozen expert action in diagnostic field 13.
expertProposal = u0;
global PF_TRAIN_STUDENT
if PF_TRAIN_STUDENT.enabled
    u0 = teacher_student_action(u,path,refCfg,rs,misc(1));
    mem.lastU = u0;
end
""")
    assert s.count('double(meas.enable); costOut; u0;')==1
    return s.replace('double(meas.enable); costOut; u0;','double(meas.enable); costOut; expertProposal;')

def run_group(arg):
    idx,group=arg
    todo=[c for c in group if not (OUT/'runs'/c['id']/'ok.json').exists()]
    if not todo:return
    folder=OUT/'jobs'/f'worker{idx}'/f'job{int(time.time())}'
    folder.mkdir(parents=True)
    (folder/'anmpc_sfun.m').write_text(patched())
    spec=folder/'spec.json'
    spec.write_text(json.dumps(dict(root=str(ROOT),out=str(OUT),cases=todo),indent=2))
    expr=f"addpath('{CODE}');teacher_collect('{spec}');"
    with (folder/'console.log').open('wb') as log:
        t=time.monotonic()
        result=subprocess.run([MP,'-singleCompThread','-batch',expr],cwd=folder,env=dict(os.environ,MATLAB_JAVA=JAVA,OMP_NUM_THREADS='1'),stdout=log,stderr=subprocess.STDOUT)
        (folder/'duration.json').write_text(json.dumps(dict(seconds=time.monotonic()-t,exitcode=result.returncode)))
        if result.returncode:raise RuntimeError(str(folder/'console.log'))

def publish(cases):
    blocks=[]; labels=[];src=[];groups=[];tick=[];accepted=[]
    for c in cases:
        folder=OUT/'runs'/c['id'];d=np.genfromtxt(folder/'ticks.csv',names=True,delimiter=',')
        good=d['valid']>.5; good &= np.isfinite(d['label'])
        x=np.column_stack([d[f'x{i}'] for i in range(1,13)])[good]
        y=np.clip(d['label'][good],-1,1)
        assert np.allclose(x[:,7]*np.deg2rad(32),d['prev_u'][good],atol=1e-8)
        assert np.max(np.abs(y-(d['proposal_u'][good]-d['prev_u'][good])/np.deg2rad(3.2)))<3e-6
        blocks.extend(x);labels.extend(y);src.extend(['teacher' if c['behavior']=='teacher' else 'correction']*len(y));groups.extend([c['id']]*len(y));tick.extend(d['t_s'][good]);accepted.append(len(y))
    np.savez_compressed(OUT/'labels.partial.npz',X=np.asarray(blocks,'f4'),y=np.asarray(labels,'f4'),source=np.array(src),group=np.array(groups),t=np.array(tick))
    (OUT/'labels.partial.npz').replace(OUT/'new_labels.npz')
    (OUT/'labels_manifest.json').write_text(json.dumps(dict(cases=cases,valid_per_run=accepted,teacher=src.count('teacher'),correction=src.count('correction'),
        mirrored_rows_appended=False,source='Frozen JOINT_PAPER MPG; live teacher optimizer and estimator at measured behavior states using behavior commands.'),indent=2))
if __name__=='__main__':
    cases=plan(); OUT.mkdir(exist_ok=True,parents=True)
    with (OUT/'study.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        protocol=OUT/'protocol.json'
        if protocol.exists():assert json.loads(protocol.read_bytes())==cases
        else:protocol.write_text(json.dumps(cases,indent=2))
        with concurrent.futures.ThreadPoolExecutor(2) as pool:
            list(pool.map(run_group,[(i,cases[i::2]) for i in range(2)]))
        publish(cases)
