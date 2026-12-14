from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from build import build,drive
from matrix import A,NEW
from build6 import *
from lock6 import sha,verify
def check(create=False):
    verify();root=H/'speed'
    if create:
        assert not (H/'runs/speedtest').exists() and not (H/'runs/continued').exists()
        build()
        r=[4001737,4179529,4337581,4497157];s=[787123,813137,853189]
        drive('speedtest',r,s,['ABA','BAB'],[A,NEW,'joint','constant'])
        a=json.loads((root/'speedtest.json').read_text())
        # Append controls before sealing the new schedule.
        from schedule import task
        for route in r:
            for p in ['AAA','ACA','mix']:
                for seed in s:
                    for m in [NEW,'joint']:
                        q=task('speedtest',route,seed,p,m);q['rule']='adaptive';a.append(q)
        (root/'speedtest.json').write_text(json.dumps(a,indent=1)+'\n');print(len(a))
        drive('continued',[3458311,3591527,3741119,3861821],[683213,719023,751027],['ABABABABABA','BABABABABAB'],['joint'])
        prog=(H/'action_exam.m').read_text().replace('action_exam','speed_exam').replace("'runs','exam'","'runs','speed_exam'")
        prog='\n'.join("q=jsondecode(fileread(fullfile(here,'speed','speedtest.json')));" if line.startswith('q=jsondecode') or line.startswith('q=[') else line for line in prog.splitlines())
        put('speed/speed_exam.m',prog+'\n')
    files=[*(root/'+speed_v6').glob('*.m'),*root.glob('*.m'),*(root/i for i in ['build.py','timing.json','speedtest.json','continued.json','study_speed.py','protocol.md']),H/'registered.json',H/'transfer/frozen.json']
    data={str(f.relative_to(H)):sha(f) for f in files};p=root/'frozen.json'
    if create:
        with p.open('x') as f:json.dump(data,f,indent=2)
    assert data==json.loads(p.read_text());print('PASS speed preference')
if __name__=='__main__':check('--create' in sys.argv)
