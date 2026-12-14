from build7 import *
ROUTES=[4611737,4791113,4930217,5098373,5226151,5351881]
SEEDS=[887213,913117,956039]
LROUTES=[5518283,5691967,5811193,5998171]
LSEEDS=[983033,1019429,1056023]
def prepare():
    jobs7=[]
    for r in ROUTES:
        for p in (['ABA','BAB']+(['AAA','ACA','mix'] if r in ROUTES[:4] else [])):
            for s in SEEDS:
                for m in (['joint','rate','baseNom','rateNom','full','jointUnion','rateUnion'] if p in ['ABA','BAB'] else ['joint','rate','baseNom','rateUnion']):
                    jobs7.append(dict(task('test',r,s,p,m),rule='adaptive'))
    logjobs('test',jobs7)
    schedule('longrun',LROUTES,LSEEDS,dict.fromkeys(['ABABABABABA','BABABABABAB'],['joint','rate']))
def verify(create=False):
    files=[*H.glob('*.m'),*(H/'+uncertainty_v7').glob('*.m'),*H.glob('*.inc'),*(H/s for s in ['protocol.md','lock7.py','build7.py','dev7.py','witness.py','data7.py','test.json','longrun.json','dev.json','tune.json','fork.json'])]
    a={str(f.relative_to(H)):sha(f) for f in sorted(files)}
    for s in ['results_sha256.json','predict6.py','query6.py','risk6.py','action_exam.m','speed/+speed_v6/support.m','+action_v6/geometry.m']:
        a['../action_v6/'+s]=sha(V6/s)
    for s in ['results_sha256.json','identify.py','retention.py','extended/cycles.m','zone.m','+memory_v5/Learner.m']:
        a['../memory_v5/'+s]=sha(M/s)
    if create:
        assert not any((H/'runs'/g).exists() for g in ('test','longrun','exam'))
        with (H/'registered.json').open('x') as f:json.dump(a,f,indent=2)
    assert a==read(H/'registered.json')
    print('PASS V7 protocol, methods, cases and dependencies')
if __name__=='__main__':
    prepare()
    verify('--create' in sys.argv)
