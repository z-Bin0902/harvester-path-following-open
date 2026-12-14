"""Lock protocol, all MATLAB code, schedules and historical dependencies before testing."""
from pathlib import Path
import hashlib, json, sys, os
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1])).resolve()
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def locked(register=False):
    roots=[*H.glob('*.m'),*(H/'+capacity_v4').glob('*.m'),*H.glob('*.inc'),*H.glob('*build.py'),*H.glob('*design.py')]
    roots+=[H/n for n in ['lock.py','protocol.md','development.json','geometry.json','servo.json','holdout.json']]
    manifest={str(f.relative_to(H)):digest(f) for f in sorted(roots)}
    v=P/'experiments/feedback_v3'
    for name in ['locked.json','results_sha256.json']:
        manifest['feedback_v3/'+name]=digest(v/name)
    sys.path.insert(0,str(v))
    try:
        # Check the registered V3 files directly to avoid a name collision with design.py.
        for k,want in json.loads((v/'results_sha256.json').read_text()).items():
            if digest(v/k)!=want:raise ValueError(k)
        for k,want in json.loads((v/'locked.json').read_text()).items():
            path=P/k[8:] if k.startswith('project/') else v/k
            if digest(path)!=want:raise ValueError(k)
        for which in ['normal_measurement_v2','counterfactual_v2']:
            folder=v.parent/which
            for k,want in json.loads((folder/'registered_sha256.json').read_text()).items():
                a,_,b=k.partition('/')
                if digest(P/b if a in ['project','v1'] else folder/k)!=want:raise ValueError(k)
    finally:sys.path.pop(0)
    f=H/'locked.json'
    if register:
        if (H/'runs/test').exists():raise ValueError('Test runs already exist')
        with f.open('x') as stream:json.dump(manifest,stream,indent=2);stream.write('\n')
    if json.loads(f.read_text())!=manifest:raise ValueError('Trial input changed')
    print('PASS locked protocols, code, schedules, V3 and legacy inputs')
if __name__=='__main__':locked('--register' in sys.argv)
