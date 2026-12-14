from pathlib import Path
import os,sys,json,hashlib
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1])).resolve()
U=P/'experiments/uncertainty_v7'
sys.path.insert(0,str(U))
V6=P/'experiments/action_v6'
M=P/'experiments/memory_v5'
sys.path.insert(0,str(V6))
from data6 import lookup,np,pd,read,load,sha,eq,close,rms,peak,metrics,bandwindow,key,switches,event,inputs,stats,fit,flat,FAST,probe,exam,parts
from identify import EXT
from plan import task
S=H/'summary';F=H/'figures'
def put(name,s):
    p=H/name
    if p.exists():assert p.read_text()==s,name
    else:p.parent.mkdir(parents=True,exist_ok=True);p.write_text(s)
def save(k,x):
    S.mkdir(exist_ok=True)
    x=pd.DataFrame(x);x.to_csv(S/(k+'.csv'),encoding='utf-8-sig',index=False,float_format='%.12g')
    return x
def tab(k):return pd.read_csv(S/(k+'.csv'))
def raw(q,root=H):return root/'runs'/q['cohort']/q['scene']/str(q['seed'])/q['mode']/'trajectory.mat'
def jobs(k):return read(H/(k+'.json'))
def get(cohort,r,p,s,m,root=H):return load(root/f'runs/{cohort}/r{r}_{p}/{s}/{m}/trajectory.mat')
def logjobs(name,rows):
    put(name+'.json',json.dumps(rows,indent=1)+'\n');print(name,len(rows))
def once(s,a,b):
    assert s.count(a)==1,a
    return s.replace(a,b)
