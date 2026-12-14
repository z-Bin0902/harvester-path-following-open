from data10 import *
from lock10 import schedule
def gradient(r):
    u=np.random.RandomState(r).rand(4)
    return 1/((5.2+.6*u[1])*(1.9+1.15*u[2]))
def make():
    roads=[next(j for j in range(15000000+i*150000,15150000+i*150000) if abs(np.sin(j*.0097)-z)<.01 and gradient(j)>.09) for i,z in enumerate([-.95,-.37,.37,.95])]
    print(roads,list(map(gradient,roads)))
    schedule('sharp',roads,[2340983,2371019,2397953],['AAA','AHA'],['sync','direct','flat10','deep'])
    d={f:sha(H/f) for f in ['challenge.py','challenge.md','sharp.json','registered.json']}
    if '--create' in sys.argv:
        assert not (H/'runs/sharp').exists()
        with (H/'challenge_sha.json').open('x') as f:json.dump(d,f,indent=2)
    assert d==read(H/'challenge_sha.json')
if __name__=='__main__':make()
