from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import json,hashlib,sys,os,subprocess
import numpy as np,pandas as pd
H=Path(__file__).resolve().parent
V=Path(os.environ.get('V',H.parent/'valve_v13'))
S=H/'summary'
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def make_path(src,immediate=True):
    base=V/'paths'/src;d=np.loadtxt(base.with_suffix('.txt'));g=np.loadtxt(base.with_suffix('.gates'))
    if immediate:
        cut=int((g[0,0]-5.6)/.04);d=d[cut:].copy();g-=d[0,0]
        d[:,:3]-=d[0,:3].copy()
    name=('near' if immediate else 'far')+src[src.index('_'):]
    f=H/'paths'/name
    np.savetxt(f.with_suffix('.txt'),d,fmt='%.12g')
    np.savetxt(f.with_suffix('.gates'),g,fmt='%.12g')
    return name,g[2,0]+1.6
def case(batch,i,mode,kind,path,event,z,seed,lag,ref,ph,soft,miss=0):
    return dict(batch=batch,id=i,mode=mode,kind=kind,path=path,event=event,z=z,seed=seed,lag=lag,ref=ref,phase=ph,soft=soft,miss=miss,probe=int(mode=='online'))
def pilot():
    for j,n in enumerate(['dev_22000024_0','dev_22152802_1']):
        path,event=make_path(n)
        for k in range(3):
            for m in ('online','fixed','response','stop4'):
                yield case('pilot',3*j+k,m,k,path,event,[-.69,.65][j],[4139,4177][j],[.12,.36][j],1.2,.54+j*2.5,j)
def raw(q):return H/'runs'/q['batch']/('%03d'%q['id'])/(q['mode']+'.csv')
def run(q):
    dest=raw(q);dest.parent.mkdir(parents=True,exist_ok=True)
    if dest.exists() and not os.getenv('REPLACE'):return
    tmp=str(dest)+'.tmp'
    cmd=[str(H/'build/sim'),str(H/'paths'/(q['path']+'.txt')),tmp]+[str(q[k]) for k in 'mode kind seed z lag ref event phase soft miss probe'.split()]
    subprocess.run(cmd,check=True)
    if q['probe']:Path(tmp+'.fork').replace(dest.with_suffix('.fork.csv'))
    Path(tmp).replace(dest)
def read(b):return json.loads((H/(b+'.json')).read_text())
def save_manifest(b,jobs):(H/(b+'.json')).write_text(json.dumps(list(jobs),indent=1)+'\n')
def launch(b):
    jobs=read(b);print(b,len(jobs),flush=True)
    with ThreadPoolExecutor(max_workers=int(os.environ.get('JOBS','6'))) as pool:list(pool.map(run,jobs))
if __name__=='__main__':
    for b in sys.argv[1:]:
        if b=='pilot':save_manifest(b,pilot())
        launch(b)
