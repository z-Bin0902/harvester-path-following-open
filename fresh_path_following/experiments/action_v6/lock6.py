from build6 import *
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def verify(create=False):
    files=[*H.glob('*.m'),*(H/'+action_v6').glob('*.m'),*(H/'diagnostics').glob('*.m'),*(H/n for n in ['protocol.md','matrix.py','schedule.py','lock6.py','test.json','longrun.json','recheck.json','pilot.json','drive.json','design.json','adapt.json'])]
    data={str(p.relative_to(H)):sha(p) for p in sorted(files)}
    for f in ['registered.json','extended/locked.json','results_sha256.json','extended/cycles.m','zone.m','+memory_v5/Learner.m','identify.py','retention.py','scoring.py','plan.py']:
        data['../memory_v5/'+f]=sha(M/f)
    p=H/'registered.json'
    if create:
        assert not any((H/'runs'/n).exists() for n in ['longrun','test','recheck','exam','probe'])
        with p.open('x') as f:json.dump(data,f,indent=2)
    assert data==json.loads(p.read_text()),'Study protocol, schedule or controller changed'
    print('PASS V6 method and study manifests')
if __name__=='__main__':verify('--create' in sys.argv)
