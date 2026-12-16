from pathlib import Path
import numpy as np,pandas as pd,sys,os,hashlib,json
from scipy.io import loadmat
H=Path(__file__).resolve().parent;P=Path(os.environ.get('P',H.parents[1]))
S=H/'summary';F=H/'figures';B=P/'experiments/latent_v10'
sys.path.insert(0,str(B))
ID=['cohort','scene','route','seed'];K=ID+['mode']
def read(p):return json.loads(p.read_text())
def jobs(names=('bare','solo','main','wheel','extra')):
    return sorted([j for n in names for j in read(H/(n+'.json'))],key=lambda j:tuple(j[k] for k in K))
def key(q):return {k:q[k] for k in K}
def file(q):return H/'runs'/q['cohort']/q['scene']/str(q['seed'])/q['mode']/'trajectory.mat'
def mat(f,*fields):return loadmat(f,simplify_cells=True,variable_names=fields or None)
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def close(a,b,tol=2e-10):np.testing.assert_allclose(a,b,rtol=0,atol=tol)
def rms(e):return np.sqrt(np.mean(np.square(e))) if len(e) else np.nan
def peak(e):return max(abs(e),default=np.nan)
def save(k,x):
    a=pd.DataFrame(x);a.to_csv(S/(k+'.csv'),index=False,encoding='utf-8-sig',float_format='%.11g');return a
def tab(k):return pd.read_csv(S/(k+'.csv'))
def hit(x,k=6):
    ok=np.flatnonzero(np.convolve(x.astype(int),np.ones(k),'valid')==k)
    return int(ok[0])+k-1 if len(ok) else np.nan
def switch(q,d):
    if q['cohort']=='wheel':return []
    if q['cohort']=='mixed':return [round(5*v) for v in d['result']['change_s']]
    t=d['trace'];return [int(np.flatnonzero(t[:,1]>=cut)[0]) if np.any(t[:,1]>=cut) else len(t) for cut in np.ravel(d['cuts'])]
def ready(q):return file(q).with_name('outcome.json').is_file()
def name(q):return '/'.join(str(q[k]) for k in ['cohort','scene','seed'])
base=['fixed','mhe'];solo=['rl','rlhold','rlmodel']
joint=['joint','freeze','novalue','cruise','nomemory','nomargin','servo','expected']
names={'servo':'仅滑移反馈','expected':'平均余量代价','fixed':'Fixed-MPC','mhe':'MHE-MPC','rl':'独立 RL','rlhold':'独立 RL 冻结','rlmodel':'独立 RL 去价值',
'joint':'联合在线','freeze':'联合冻结','novalue':'联合去价值','cruise':'联合恒速目标','nomemory':'联合去记忆','nomargin':'联合去余量'}
scene={'hard':'硬地加载','soft':'软地加载','wave':'起伏加载','mixed':'混合地块','long':'连续原向','mirror':'连续镜像','wheel':'轮式双 Ω'}
colors={'servo':'#B45375','expected':'#887128','fixed':'#687887','mhe':'#985CBB','rl':'#CD5923','rlhold':'#C09335','rlmodel':'#925033','joint':'#007769','freeze':'#3769C1','novalue':'#6D8493','cruise':'#BF5164','nomemory':'#5967A4','nomargin':'#B47B0A'}
style={'fixed':(0,(5,2)),'mhe':(0,(3,1,1,1)),'rl':'-','rlhold':'--','joint':'-','freeze':'--','nomemory':':','nomargin':(0,(5,1,1,1))}
