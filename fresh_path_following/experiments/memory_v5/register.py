from pathlib import Path
import hashlib,os,json,sys
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1])).resolve()
C=P/'experiments/capacity_v4'
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def verify(create=False):
    files=[*H.glob('*.m'),*(H/'+memory_v5').glob('*.m'),*(H/n for n in ['protocol.md','register.py','build.py','plan.py','holdout.py','pilot.json','design.json','reverse.json','test.json'])]
    frozen={str(f.relative_to(H)):sha(f) for f in sorted(files)}
    for name in ('locked.json','results_sha256.json'):
        frozen['capacity_v4/'+name]=sha(C/name)
    for k,h in json.loads((C/'results_sha256.json').read_text()).items():
        if sha(C/k)!=h:raise ValueError(k)
    sys.path.insert(0,str(C))
    from lock import locked
    locked()
    file=H/'registered.json'
    if create:
        assert not (H/'runs/test').exists() and not (H/'runs/exam').exists()
        with file.open('x') as f:json.dump(frozen,f,indent=2)
    if frozen!=json.loads(file.read_text()):raise ValueError('Study inputs changed')
    print('PASS V5 study schedule, methods and prior dependencies')
if __name__=='__main__':verify('--create' in sys.argv)
