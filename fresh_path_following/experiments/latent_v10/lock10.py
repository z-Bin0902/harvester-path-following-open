from data10 import *
from lock9 import roads
CONT=roads(12400001);SM=roads(13500001);SEEDS=[2081931,2104153,2131859];SS=[2170259,2206283,2254679]
ARMS=['sync','direct','observer','flat10','deep'];SHORT=ARMS+['fixed10']
def schedule(k,roads,seeds,patterns,modes,mirror=False):
    qs=[]
    for r in roads:
        for p in patterns:
            for s in seeds:
                for m in modes:
                    q=task(k,r,s,p,m);q['rule']='adaptive'
                    if mirror:q['scene']+='_mirror'
                    qs.append(dict(q,mirror=mirror))
    writejobs(k,qs)
def design():
    schedule('long',CONT,SEEDS,['ABABABABABA','BABABABABAB'],ARMS)
    schedule('mirror',CONT,SEEDS,['ABABABABABA','BABABABABAB'],ARMS,True)
    schedule('short',SM,SS,['ABA','BAB'],SHORT)
    schedule('load',SM,SS,['AHA'],SHORT)
    schedule('opposite',SM,SS,['AHA'],['direct','deep'],True)
    schedule('stress',SM,SS,['AAA','ACA','BSB','mix'],['direct','deep'])
    qs=[]
    for k in ['long','mirror','stress']:
        for q in oldjobs(k):
            if q['mode']=='direct' and (k!='stress' or q['pattern']=='AHA'):
                qs.append(dict(q,cohort='review',mode='deep',archive=k))
    writejobs('review',qs)
    for k in ['dev','long','short','mirror','stress','prefix']:
        for key0,vals in [('route',CONT+SM),('seed',SEEDS+SS)]:
            assert not set(vals).intersection(q[key0] for q in oldjobs(k))
def verify(create):
    names=['dev','refine','span','long','mirror','short','load','opposite','stress','review']
    files=[*H.glob('*.m'),*H.glob('+*/*.m'),*H.glob('*.inc'),*(H/n for n in ['protocol.md','data10.py','dev10.py','build10.py','build_observer.py','build_horizon.py','lock10.py']),*(H/(n+'.json') for n in names)]
    d={str(p.relative_to(H)):sha(p) for p in sorted(files)}
    for name in ['experiments/consistency_v9/results_sha256.json','experiments/consistency_v9/+history9/update.m','experiments/lookup_v8/speed/+sync8/update.m','experiments/memory_v5/+memory_v5/Learner.m','experiments/uncertainty_v7/slip/+slip71/Model.m','src/+dualtrack/advance.cpp','src/+dualtrack/vehicle.m','tests/dualtrack/track_route.m']:
        d['../../'+name]=sha(P/name)
    if create:
        assert not any((H/'runs'/n).exists() for n in names[3:])
        with (H/'registered.json').open('x') as f:json.dump(d,f,indent=2)
    assert d==read(H/'registered.json')
    print('PASS fixed V10 design',CONT,SM)
if __name__=='__main__':design();verify('--create' in sys.argv)
