"""Fully specified additional tests. Leave all main sources and runs intact."""
from run import *
def supplement():
    b=H/'build'/'validation';b.mkdir(parents=True,exist_ok=True)
    for f in ('core.hpp','core.cpp','replan.cpp','sim.cpp','fork.hpp','plant.hpp'):
        s=(H/f).read_text()
        if f=='core.hpp':
            s=s.replace('struct Core {','#include "validation.hpp"\nstruct Core {\n    ForecastCheck check;\n    double use=0;')
        if f=='core.cpp':
            s=s.replace('bool hidden=mode==','bool hidden=mode=="checked"||mode=="begin"||mode=="after"||mode==')
            s=s.replace('enabled=mode!="fixed"', '''if(mode=="begin")gated=tick<20;
    if(mode=="after")gated=tick>=20;
    if(mode=="checked")gated=false;
    enabled=mode!="fixed"''')
            s=s.replace('if(gated&&update)rel.step','if((gated||mode=="after")&&update)rel.step')
            s=s.replace('    lastRate=rate;', '''    if(mode=="checked")check.step(n,bank,fit,hist,speed,sent,lastSent);
    use=enabled?bank.trust*(mode=="checked"?check.permission:1.):0.;
    lastRate=rate;''')
            s=s.replace('&&bank.trust>0','&&use>0').replace('*bank.trust;','*use;')
        if f=='replan.cpp':s=s.replace('auto eff=bank.trust*blend;', 'auto eff=use*blend;')
        if f=='sim.cpp':s=s.replace('encoder,gap,stop','encoder,gap,use_score,validated,stop').replace("<<ctl.bank.gap<<','<<stop","<<ctl.bank.gap<<','<<ctl.check.lower<<','<<ctl.use<<','<<stop")
        (b/f).write_text(s)
    cxx=[os.environ.get('CXX','clang++'),'-std=c++17','-Wall','-Wextra','-O3','-I.','-Ibuild']
    subprocess.run(cxx+['-c',str(b/'core.cpp'),'-o',str(b/'core.o')],cwd=H,check=True)
    subprocess.run(cxx+[str(b/'sim.cpp'),str(b/'replan.cpp'),str(b/'core.o'),'-o',str(b/'sim')],cwd=H,check=True)
def rows(batch):
    novel=batch.startswith('new_')
    origin=batch.split('_')[1]
    for o in read(origin):
        if o['mode']!='state':continue
        d=dict(o,batch=batch,probe=0)
        if novel:
            d.update(phase=d['phase']+1.21,seed=d['seed']+7073,z=-d['z']*.88+.08,lag=d['lag']+.05)
        modes=['online','gate4','checked']
        if batch in ('test_wide','test_tight'):modes+=['begin','after']
        for m in modes:yield dict(d,mode=m)
def execute(q):
    dest=raw(q);dest.parent.mkdir(parents=True,exist_ok=True)
    if dest.exists() and not os.getenv('REPLACE'):return
    tmp=str(dest)+'.tmp'
    args=[str(H/'build/validation/sim'),str(H/'paths'/(q['path']+'.txt')),tmp]+[str(q[k]) for k in 'mode kind seed z lag ref event phase soft miss probe alt'.split()]
    subprocess.run(args,check=True)
    Path(tmp).replace(dest)
extra=['test_wide','test_tight','test_alternate','test_drift','new_fresh','new_alternate','new_drift']
if __name__=='__main__':
    if 'prepare' in sys.argv:
        for b in extra:save_manifest(b,rows(b))
    else:
        supplement()
        for b in extra:
            jobs=read(b);print(b,len(jobs),flush=True)
            with ThreadPoolExecutor(max_workers=6) as pool:list(pool.map(execute,jobs))
