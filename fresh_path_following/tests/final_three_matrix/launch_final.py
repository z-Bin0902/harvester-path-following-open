"""Start isolated native MATLAB processes, or dispatch fresh frozen-controller runs."""
import hashlib
import json
from pathlib import Path
import sys
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
OUT = ROOT / 'results/final_three_matrix_20261201'
sys.path.insert(0,str(ROOT/'tests/rl13_self_drive'))
import fleet


def hashfile(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_name(path.name+'.partial');tmp.write_text(json.dumps(value,ensure_ascii=False,indent=2));tmp.replace(path)


def launch(mode):
    if mode=='serve':
        fleet.serve(6,study=OUT,code=CODE,entry='final_matrix_worker',prepare=lambda:OUT.mkdir(exist_ok=True));return
    if mode=='stop':
        fleet.halt(study=OUT);return
    manifest=OUT/'protocol.json'
    plan=json.loads(manifest.read_text());lock=hashfile(manifest)
    assert json.loads((OUT/'lock.json').read_text())['protocol']==lock
    until=time.monotonic()+300
    while (not (OUT/'workers/current.json').exists() or
           any((f/'stop').exists() for f in fleet.workers(OUT))):
        if time.monotonic()>until:raise RuntimeError('Waiting for independently started MATLAB workers')
        time.sleep(.5)
    owners={c['id']:(OUT,c,lock) for c in plan['scenes']}
    manifest_by_root={OUT:lock}
    exact=OUT/'wave_exact'
    if (exact/'protocol.json').exists():
        correction=json.loads((exact/'protocol.json').read_text());assert correction['parent_protocol']==lock
        exact_hash=hashfile(exact/'protocol.json');assert exact_hash==json.loads((exact/'lock.json').read_text())['protocol']
        for c in correction['scenes']:owners[c['id']]=(exact,c,exact_hash)
        manifest_by_root[exact]=exact_hash
    # A stopped dispatcher leaves ongoing native simulations intact. Let their
    # results land before determining which requests are still outstanding.
    workers=fleet.workers(OUT)
    while any((w/'next.json').exists() for w in workers):
        if any((w.parent/'end.json').exists() for w in workers):raise RuntimeError('Previous worker pool exited')
        time.sleep(.5)
    todo=[];arms=['rl','fixed','mhe']
    for owner,c,scene_hash in owners.values():
        for a in arms:
            folder=owner/'runs'/c['id']/a
            job=dict(scene=c,arm=a,directory=str(folder),study_hash=scene_hash)
            req=folder/'request.json';result=folder/'result.json'
            if req.exists(): assert json.loads(req.read_text())==job
            else:write(req,job)
            if result.exists():
                s=json.loads(result.read_text());assert s['study_hash']==scene_hash and s['id']==c['id'] and s['arm']==a
            else:todo.append(job)
    workers=fleet.workers(OUT);active={};done=3*len(plan['scenes'])-len(todo)
    while todo or active:
        for worker in workers:
            if worker in active:
                job,ack=active[worker]
                if ack.exists():
                    resp=json.loads(ack.read_text());del active[worker]
                    if not resp['ok']:
                        print('Pipeline error; corrections can resume native outputs',job['scene']['id'],job['arm'],resp,flush=True);raise RuntimeError(str(ack))
                    done+=1
                    if done%12==0:print('Finished',done,'of',3*len(plan['scenes']),flush=True)
                elif (worker.parent/'end.json').exists():raise RuntimeError('Worker pool exited')
            queue=worker/'next.json'
            if worker not in active and todo and not queue.exists():
                job=todo.pop(0);folder=Path(job['directory']);ack=folder/('ack%03d.json'%(1+len(list(folder.glob('ack*.json')))))
                write(queue,dict(job,ack=str(ack)));active[worker]=(job,ack)
        if todo or active:time.sleep(.5)
    for root,root_hash in manifest_by_root.items():
        nc=sum(1 for owner,_,_ in owners.values() if owner==root)
        write(root/'done.json',dict(conditions=nc,fresh_runs=3*nc,protocol=root_hash))
    assert done==len(owners)*3
    fleet.halt(study=OUT)

if __name__=='__main__':launch(sys.argv[1])
