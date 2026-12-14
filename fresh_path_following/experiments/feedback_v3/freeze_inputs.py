"""Verify the controller, protocol and planned comparisons before any held-out run."""
import json,hashlib,sys
from pathlib import Path
from design import HERE
BATCHES=['development','constrained','extensions','ablation','holdout','snapshots']
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def read(path):return json.loads(path.read_text())
def check(root,register=False):
    source=list(HERE.glob('*.m'))+list((HERE/'+feedback_v3').glob('*.m'))+[HERE/f for f in ['design.py','freeze_inputs.py','protocol.md','feedback_rollout.cpp']]+[HERE/(s+'.json') for s in BATCHES]
    hashes={str(f.relative_to(HERE)):sha(f) for f in sorted(source)}
    for which in ['counterfactual_v2','normal_measurement_v2']:
        path=root/'experiments'/which/'registered_sha256.json'
        hashes['project/'+str(path.relative_to(root))]=sha(path)
        for name,expected in read(path).items():
            prefix,_,rest=name.partition('/')
            f=root/rest if prefix in ['v1','project'] else path.parent/name
            if sha(f)!=expected:raise ValueError(f'Original source changed: {name}')
    for f in ['experiments/normal_measurement_v2/score.py','experiments/fourway/summary/evidence.csv']:
        hashes['project/'+f]=sha(root/f)
    locked=HERE/'locked.json'
    if register:
        if (HERE/'runs/holdout').exists():raise RuntimeError('Holdout already exists.')
        with locked.open('x') as f:json.dump(hashes,f,indent=2);f.write('\n')
    if read(locked)!=hashes:raise ValueError('Locked input mismatch')
    print('PASS frozen study inputs and V2 dependencies')
if __name__=='__main__':check(Path(sys.argv[1]).resolve(),'--register' in sys.argv)
