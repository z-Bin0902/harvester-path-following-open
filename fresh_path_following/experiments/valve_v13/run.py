"""Generate repeatable paths, then run one deterministic cold start per policy and case."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import os,numpy as np,pandas as pd,subprocess,sys,tempfile,json,hashlib
from scipy.io import loadmat
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1]))
A=P/'experiments/drive_v12'
modes=['twist','pursuit','valvepd','fixed','response','freeze','currentcontext','online','colearn','comodel','cofreeze','conow']
def route(key,shape,mirror=False):
    path=H/'paths'/(key+'.txt')
    if shape=='omega':
        routeid=key.split('_')[1]
        if key.startswith('dev'):source=next((P/'experiments/decision_v11/runs/hard'/('r'+routeid)).glob('*/joint/trajectory.mat'))
        else:source=A/'runs/test/hard'/('r'+routeid)/'4511083/linked/trajectory.mat'
        q=loadmat(source,variable_names=['gates','reference'],simplify_cells=True);g=q['gates'][:4];r=q['reference']
        r=r[r[:,0]<=g[-1,3]+18].copy()
        if mirror:r[:,2:]*=-1
        event=g[2,0]+1.6;unload=g[-1,3]+8
    else:
        s=np.arange(0,90.01,.04)
        if shape=='straight':k=s*0
        if shape=='sine':k=.115*np.sin(2*np.pi*s/44)
        if shape=='lane':
            k=s*0
            for a,sign in [(16,1),(52,-1)]:
                b=(s>=a)&(s<=a+16);k[b]=sign*.097*np.sin((s[b]-a)*np.pi/8)
        h=np.r_[0,np.cumsum((k[1:]+k[:-1])*.02)];c=(h[1:]+h[:-1])*.5
        r=np.c_[s,np.r_[0,np.cumsum(.04*np.cos(c))],np.r_[0,np.cumsum(.04*np.sin(c))],h,k]
        g=np.empty((0,4));event=unload=1e5
    if not path.is_file():np.savetxt(path,r,fmt='%.12g')
    np.savetxt(path.with_suffix('.gates'),g,fmt='%.12g')
    return event,unload
def cases(batch):
    dev=batch=='dev'
    if batch in ('dev','field'):
        ids=[22000024,22152802] if dev else [25000387,25150854,25300534,25450999]
        for i,r in enumerate(ids):
            for mirror in [False,True]:
                key=('dev' if dev else 'test')+'_'+str(r)+'_'+str(int(mirror))
                event,end=route(key,'omega',mirror)
                for kind in ['track','wheel']:
                    for scene in (['hard','soft'] if kind=='track' else ['load']):
                        for j,seed in enumerate([9127] if dev else [12109,12143,12203]):
                            z=[-.75,.75][i] if dev else [-.93,-.31,.27,.94][i]
                            yield dict(path=key,kind=kind,scene=scene,seed=seed,z=z,lag=([.14,.34][i] if dev else [.1,.24,.4][j]),q=20,
                                    speed=1.2,event=event,soft=int(scene=='soft'),wave=1,phase=(i*.8+j*2.09),unload=end)
    elif batch=='wheellane':
        for shape in ['sine','lane']:
            event,end=route(shape,shape)
            for v in [1.2,2.]:
                for j,seed in enumerate([11551,11621,11657,11717]):
                    yield dict(path=shape,kind='wheel',scene=shape,seed=seed,z=[-.83,-.37,.26,.86][j],lag=[.1,.25,.4,.3][j],q=20,speed=v,event=event,
                               soft=0,wave=0,phase=j*1.4,unload=end)
    elif batch in ('literature','pilot'):
        for shape,speeds in [('straight',[.55,.83,1.11]),('sine',[.5,.8,1.]),('lane',[.5,.8,1.])]:
            event,end=route(shape,shape)
            for v in speeds:
                for j,(seed,z,lag) in enumerate([(8723,-.55,.24)] if batch=='pilot' else [(11551,-.83,.1),(11621,-.37,.25),(11657,.26,.4),(11717,.86,.3)]):
                    yield dict(path=shape,kind='track',scene=shape,seed=seed,z=z,lag=lag,q=20,speed=v,event=event,
                               soft=0,wave=0,phase=j*1.4,unload=end)
def manifest(batch):
    if batch in ('delay','granularity','fast'):
        base=[q for q in cases('field') if batch=='fast' or q['seed']==12143]
        data=[]
        for q in base:
            if batch=='delay':data.extend([dict(q,lag=z) for z in [.04,.48]])
            if batch=='granularity' and q['kind']=='track':data.extend([dict(q,q=z) for z in [10,100,200]])
            if batch=='fast':data.append(dict(q,speed=2))
        mm=['online','freeze','fixed','colearn','cofreeze'] if batch=='fast' else ['online','colearn']
    else:
        data=list(cases(batch))
        mm=modes
    return [dict(d,batch=batch,id=i,mode=m) for i,d in enumerate(data) for m in mm if not (d['kind']=='wheel' and (m in ('valvepd','twist') or m.startswith('co')))]
def file(q):return H/'runs'/q['batch']/str(q['id']).zfill(3)/(q['mode']+'.csv')
def params(q):
    if 'params' in q:return q['params']
    return json.loads((H/'gains.json').read_text())[q['kind']+'_'+q['mode']]
def one(q):
    p=file(q);p.parent.mkdir(parents=True,exist_ok=True)
    cmd=[str(H/'build'/q.get('sim','simulate')),str(H/'paths'/(q['path']+'.txt')),str(p)+'.writing']+[str(q[x]) for x in ['kind','mode','seed','z','lag','q','speed','event','soft','wave','phase','unload']]
    if q['mode'] in ('pursuit','twist','valvepd'):
        cmd+=list(map(str,params(q)))
    subprocess.run(cmd,check=True);Path(cmd[2]).replace(p)
def read(batch):return json.loads((H/(batch+'.json')).read_text())
if __name__=='__main__':
    for batch in sys.argv[1:]:
        lst=manifest(batch)
        (H/(batch+'.json')).write_text(json.dumps(lst,indent=1)+'\n')
        print(batch,len(lst),flush=True)
        if os.getenv('PREPARE')!='1':
            with ThreadPoolExecutor(max_workers=6) as ex:list(ex.map(one,lst))
