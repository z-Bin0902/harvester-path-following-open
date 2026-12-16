"""Generate auditable alternatives from the frozen primary implementation."""
from run import *
from itertools import product
def generate():
    folder=H/'build'
    base=(H/'policy.hpp').read_text()
    # Alternative A keeps a learned speed context but removes the imposed factor v.
    code=base.replace('phi[i]=v*hist[i]','phi[i]=hist[i]').replace('r+=v*coeff','r+=coeff').replace('j<taps?v*coeff','j<taps?coeff').replace('coeff[0]*v*action','coeff[0]*action').replace('coeff[j]*v*hist','coeff[j]*hist')
    assert 'v*coeff' not in code and '*v*hist' not in code
    # Alternative B coordinates feasible discrete pulses across the preview.
    # All studies are tracked-only. The action grid must be identical to the transmitted signal.
    main=(H/'main.cpp').read_text().replace('    if(argc==21)','    assert(!wheel);\\n    ctl.grid=quantum/200.;\\n    if(argc==21)'.replace('\\n','\n'))
    def compile_spec(key,s,plant,extra=''):
        (folder/(key+'.hpp')).write_text(s.replace('struct Policy {','struct Policy {\n    double grid=0;'))
        (folder/(key+'_plant.hpp')).write_text(plant)
        entry=main.replace('policy.hpp',key+'.hpp').replace('hydraulic.hpp',key+'_plant.hpp')
        (folder/(key+'.cpp')).write_text(entry)
        subprocess.run([os.getenv('CXX','clang++'),'-std=c++17','-O3','-I.','build/'+key+'.cpp','-o','build/'+key],cwd=H,check=True)
    disc=code.replace('            trajectory=plan;', '''            for(double& q:plan)q=grid*std::round(q/grid);
            for(int pass=0;pass<6;pass++)for(int s=0;s<N;s++){
                int i=pass%2?s:N-1-s;
                double r=b[i];
                for(int j=0;j<N;j++)if(i!=j)r-=H[i][j]*plan[j];
                plan[i]=grid*std::round(clip(r/H[i][i],-1.,1.)/grid);
            }
            trajectory=plan;''')
    assert disc!=code
    plant=(H/'hydraulic.hpp').read_text()
    for prefix,pp in [('nom',plant),('high',plant.replace('35500.:38200.','71000.:76400.'))]:
        for key,s in [('speed',base),('free',code),('grid',disc)]:
            compile_spec(prefix+key,s,pp)
def new_routes():
    for i,r in enumerate([22000024,22152802,22301706,22450534]):
        # Four route shapes from other recorded long sequences with different vehicle draws.
        ids=[23002093,23150583,23300937,23450500]
        routeids=sorted([v.name for v in (P/'experiments/decision_v11/runs/long').glob('r*')])
        rid=routeids[i]
        f=next((P/'experiments/decision_v11/runs/long'/rid).glob('*/joint/trajectory.mat'))
        d=loadmat(f,variable_names=['gates','reference'],simplify_cells=True)
        g=d['gates'][:4];ref=d['reference'];ref=ref[ref[:,0]<=g[-1,3]+18]
        for side in [0,1]:
            key='extra_'+rid[1:]+'_'+str(side)
            a=ref.copy()
            if side:a[:,2:]*=-1
            np.savetxt(H/'paths'/(key+'.txt'),a,fmt='%.12g')
            np.savetxt(H/'paths'/(key+'.gates'),g,fmt='%.12g')
            for soft in [0,1]:
                for j,seed in enumerate([55139,55163,55189]):
                    yield dict(path=key,kind='track',scene='soft' if soft else 'hard',seed=seed,z=[-.70,-.14,.52,.79][i],
                        lag=[.32,.12,.42][j],q=20,speed=1.2,event=g[2,0]+1.6,soft=soft,wave=1,phase=(i*.95-j*1.9),unload=g[-1,3]+8)
def supplemental(batch):
    cfg={'unscaled':('free','colearn'),'unscaledhold':('free','cofreeze'),'unscaledmodel':('free','comodel'),'unscalednow':('free','conow'),
         'discrete':('grid','colearn'),'discretehold':('grid','cofreeze'),'discretemodel':('grid','comodel'),'discretenow':('grid','conow'),
         'proportional':('speed','colearn'),'p_hold':('speed','cofreeze')}
    if batch=='repeat':
        data=[j for j in read('field') if j['mode']=='colearn']
    elif batch=='pulse':
        data=[j for g in ('delay','granularity') for j in read(g) if j['mode']=='colearn']
        cfg={k:cfg[k] for k in ['proportional','unscaled','discrete']}
    else:data=list(new_routes())
    return [dict(d,batch=batch,id=i,mode=name,proxy=m,sim=('high' if batch=='strong' else 'nom')+s)
        for i,d in enumerate(data) for name,(s,m) in cfg.items()]
def launch(q):
    p=file(q);p.parent.mkdir(parents=True,exist_ok=True)
    cmd=[str(H/'build'/q['sim']),str(H/'paths'/(q['path']+'.txt')),str(p)+'.writing',q['kind'],q['proxy']]+[str(q[x]) for x in ['seed','z','lag','q','speed','event','soft','wave','phase','unload']]
    subprocess.run(cmd,check=True);Path(cmd[2]).replace(p)
if __name__=='__main__':
    generate()
    for batch in ['repeat','pulse','extra','strong']:
        q=supplemental(batch);print(batch,len(q),flush=True)
        (H/(batch+'.json')).write_text(json.dumps(q,indent=1)+'\n')
        if os.getenv('PREPARE')!='1':
            with ThreadPoolExecutor(max_workers=6) as pool:list(pool.map(launch,q))
