from pathlib import Path
import sys,os,json,hashlib
H=Path(__file__).resolve().parent;P=Path(os.getenv('P',H.parents[1]));Q=P/'experiments/consistency_v9'
sys.path.insert(0,str(Q))
from data9 import np,pd,load,sha,read,eq,close,rms,peak,key,series,features,mv,lat,switches,probe,exam,fit,flat,once
from data9 import jobs as oldjobs,path as orig
from plan import task
from screen9 import coef9,rollout9
from witness import signal
S=H/'summary';F=H/'figures'
def jobs(k):return read(H/(k+'.json'))
def path(q,base=H):return orig(q,base)
def save(k,data):
    S.mkdir(exist_ok=True);x=pd.DataFrame(data)
    x.to_csv(S/(k+'.csv'),index=False,encoding='utf-8-sig',float_format='%.12g')
    return x
def tab(k):return pd.read_csv(S/(k+'.csv'))
def put(k,s):
    f=H/k;f.parent.mkdir(parents=True,exist_ok=True)
    if f.exists():assert f.read_text()==s,k
    else:f.write_text(s)
def writejobs(k,qs):put(k+'.json',json.dumps(qs,indent=1)+'\n');print(k,len(qs))
