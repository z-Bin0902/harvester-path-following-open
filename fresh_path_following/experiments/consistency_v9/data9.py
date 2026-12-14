from pathlib import Path
import os,sys,json,hashlib
from prefix_plan import H,P,B
sys.path.insert(0,str(B))
from data8 import np,pd,load,sha,eq,close,rms,peak,metrics,bandwindow,key,event,fit,flat,probe,exam,once,read,raw as oldraw, U,M,V6
from predict8 import series,identify14,memory,lat,states,rollout,features,mv
from audit8 import switches
S=H/'summary';F=H/'figures'
def jobs(name):return read(H/(name+'.json'))
def put(k,s):
    f=H/k
    if f.exists():assert f.read_text()==s,k
    else:f.parent.mkdir(parents=True,exist_ok=True);f.write_text(s)
def save(k,data):
    S.mkdir(exist_ok=True);x=pd.DataFrame(data)
    x.to_csv(S/(k+'.csv'),index=False,encoding='utf-8-sig',float_format='%.12g')
    return x
def tab(k):return pd.read_csv(S/(k+'.csv'))
def path(q,root=H):return root/'runs'/q['cohort']/q['scene']/str(q['seed'])/q['mode']/'trajectory.mat'
def prefix(q):return H/'runs/prefix'/q['scene']/str(q['seed'])/'forks.mat'
def src(q):return path(q,B)
def setting(q):
    return dict(origin=q['origin'],scene=q['scene'],route=q['route'],seed=q['seed'],target=q['pattern'][1],side='right' if q['mirror'] else 'left')
