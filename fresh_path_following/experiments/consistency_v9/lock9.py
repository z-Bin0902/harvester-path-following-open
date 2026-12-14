from data9 import *
from plan import task
import math
def roads(base):
    # Select four vehicle draws across the mismatch range without running the routes.
    return [next(j for j in range(base+i*105000,base+i*105000+10000) if abs(math.sin(j*.0097)-z)<.01) for i,z in enumerate([-.95,-.37,.37,.95])]
CONT=roads(9300001);SF=roads(10300001);CS=[1712951,1746277,1783027];SS=[1820183,1842893,1870049]
ARMS=['sync','pure','history','direct']
def schedule(k,rs,seeds,patterns,modes,mirror=False):
    qs=[]
    for r in rs:
        for p in patterns:
            for s in seeds:
                for m in modes:
                    t=task(k,r,s,p,m);t['rule']='adaptive'
                    if mirror:t['scene']+='_mirror'
                    qs.append(dict(t,mirror=mirror))
    put(k+'.json',json.dumps(qs,indent=1)+'\n');print(k,len(qs))
def design():
    schedule('long',CONT,CS,['ABABABABABA','BABABABABAB'],ARMS)
    schedule('mirror',CONT,CS,['ABABABABABA','BABABABABAB'],ARMS,True)
    schedule('short',SF,SS,['ABA','BAB'],ARMS)
    schedule('stress',SF,SS,['AAA','ACA','AHA','BSB','mix'],['sync','direct'])
    for key,chosen in [('route',CONT+SF),('seed',CS+SS)]:
        for k in ('confirm','follow','long','test','dev','cycles'):
            assert not {q[key] for q in read(B/(k+'.json'))}.intersection(chosen)
def verify(create=False):
    files=[*H.glob('*.m'),*(H/'+history9').glob('*.m'),*H.glob('*.inc'),*(H/p for p in ['lock9.py','data9.py','build9.py','prefix_plan.py','dev9.py','protocol.md','prefix.json','dev.json','long.json','mirror.json','short.json','stress.json'])]
    groups={str(f.relative_to(H)):sha(f) for f in sorted(files)}
    for f in [B/'results_sha256.json',B/'speed/+sync8/update.m',B/'+lookup_v8/geometry.m',B/'exam8.m',U/'slip/+slip71/Model.m',M/'+memory_v5/Learner.m',P/'src/+dualtrack/advance.cpp',P/'src/+dualtrack/vehicle.m',P/'tests/dualtrack/track_route.m']:
        groups['../../'+str(f.relative_to(P))]=sha(f)
    if create:
        assert not any((H/'runs'/k).exists() for k in ('short','long','mirror','stress'))
        with (H/'registered.json').open('x') as f:json.dump(groups,f,indent=2)
    assert read(H/'registered.json')==groups
    print('PASS locked evaluation')
if __name__=='__main__':design();verify('--create' in sys.argv)
