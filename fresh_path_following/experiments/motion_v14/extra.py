"""Explicit modifications of the frozen core for the supplemental experiment."""
from design import *
def build_extra():
    folder=H/'build'
    if not (folder/'chassis.hpp').exists():subprocess.run([sys.executable,'-B','build.py'],cwd=H,check=True)
    header=(H/'core.hpp').read_text().replace('struct Core {','#include "confidence.hpp"\nstruct Core {\n    Confidence trust;')
    ctl=(H/'core.cpp').read_text().replace('if(update)fit.observe','if(mode=="evidence")trust.observe(rate,hist,base,fit);\n        if(update)fit.observe')
    ctl=ctl.replace('const auto& m=enabled?fit:base;','const auto m=!enabled?base:mode=="evidence"?trust.combine(base,fit):fit;')
    # A second illustrative converter, with new output registers still calculated only on receives.
    plant=(H/'plant.hpp').read_text().replace('double remainder=0;', 'bool alternate=false;double remainder=0;')
    plant=plant.replace('held=cmd;', '''held=cmd;
        if(alternate){
            // A different internal calibration for effort and curvature.
            cmd.v*=.92;
            if(kind!=Brake)cmd.omega*=.80;
        }''')
    plant=plant.replace('remainder+=cmd.omega/', '''if(alternate){
                // Three-position hysteresis without an accumulating timer.
                out.side=abs(cmd.omega)>=.115?(cmd.omega>0?1:-1):
                         abs(cmd.omega)<.075?0:out.side;
                return;
            }
            remainder+=cmd.omega/''')
    main=(H/'sim.cpp').read_text()
    main=main.replace('auto clone=state;','auto clone=state,other=state;other.bus.alternate=!state.bus.alternate;')
    main=main.replace('auto prior=core.base,learned=core.fit;', 'auto prior=core.base,learned=core.mode=="evidence"?core.trust.combine(prior,core.fit):core.fit;')
    main=main.replace('assert(clone.valid);','other.bus.write(other.kind,cmd,other.z,tick+j);other.step(tick+j,200,0);assert(clone.valid&&other.valid);')
    main=main.replace('sqrt(evB/10)<<',"sqrt(evB/10)<<','<<wrap(other.read().psi-before.psi)/rad<<").replace('fixed_speed,fit_speed','fixed_speed,fit_speed,alternative_deg')
    main=main.replace('if(argc!=14)','if(argc!=15)').replace('Core ctl(mode,ref);','plant.bus.alternate=atoi(argv[14]);\\n    Core ctl(mode,ref);'.replace('\\n','\n'))
    main=main.replace('risk,stop','risk,weight,stop').replace("<<ctl.risk<<','<<stop","<<ctl.risk<<','<<ctl.trust.weight<<','<<stop")
    for name,src in [('core.hpp',header),('extra_core.cpp',ctl),('plant.hpp',plant),('extra_main.cpp',main)]:
        (folder/name).write_text(src)
    cc=[os.environ.get('CXX','clang++'),'-Wall','-Wextra','-I.','-O3','-std=c++17']
    subprocess.run(cc+['-c','build/extra_core.cpp','-o','build/extra_core.o'],cwd=H,check=True)
    subprocess.run(cc+['build/extra_main.cpp','build/extra_core.o','-o','build/extra'],cwd=H,check=True)
def extra_design(batch):
    again=batch in ('review','review_tight')
    base=read('tight' if batch=='review_tight' else 'wide')
    for q in base:
        if q['mode']!='online':continue
        d=dict(q,batch=batch,alt=int(batch=='alternate'))
        if not again:
            _,s,mir,*_=q['path'].replace('r','r_').split('_')
            path,event=shape(25150854 if s=='25000387' else 25450999,int(mir),1.5,5.6)
            d.update(path=path,event=event,z=q['z']*.86,phase=q['phase']+.8,lag=q['lag']+.04,seed=q['seed']+2015)
        for mode in (['online','evidence'] if again else ['online','evidence','fixed','stop60']):
            yield dict(d,mode=mode,probe=int(mode in ('evidence','online')))
def execute(q):
    path=raw(q);path.parent.mkdir(parents=True,exist_ok=True)
    if path.exists() and not os.getenv('REPLACE'):return
    name=str(path)+'.tmp'
    args=[str(H/'build/extra'),str(H/'paths'/(q['path']+'.txt')),name]+[str(q[c]) for c in 'mode kind seed z lag ref event phase soft miss probe alt'.split()]
    subprocess.run(args,check=True)
    if q['probe']:Path(name+'.fork').replace(path.with_suffix('.fork.csv'))
    Path(name).replace(path)
def launch_extra(b):
    print(b,len(read(b)),flush=True)
    with ThreadPoolExecutor(max_workers=6) as pool:list(pool.map(execute,read(b)))
if __name__=='__main__':
    build_extra()
    for b in sys.argv[1:]:
        if os.getenv('DESIGN'):save_manifest(b,extra_design(b))
        else:launch_extra(b)
