"""Read archived traces and the original, independently frozen scorer."""
from pathlib import Path
import numpy as np, pandas as pd, json, os, sys, hashlib
from scipy.io import loadmat
from design import HERE as H,OLD
P=Path(os.environ.get('P',H.parents[1])).resolve()
V=P/'experiments/feedback_v3'; S=H/'summary';F=H/'figures'
sys.path.insert(0,str(P/'experiments/normal_measurement_v2'))
from score import metrics,bandwindow,rms,peak,lookup
if not __debug__:raise RuntimeError('Use normal Python')
def read(p):return json.loads(Path(p).read_text(encoding='utf-8'))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def tab(name):return pd.read_csv(S/(name+'.csv'))
def save(name,rows):
    S.mkdir(exist_ok=True)
    t=pd.DataFrame(rows)
    t.to_csv(S/(name+'.csv'),index=False,float_format='%.12g',encoding='utf-8-sig')
    return t
def eq(x,y):np.testing.assert_array_equal(x,y)
def close(x,y,tol=1e-10):np.testing.assert_allclose(x,y,atol=tol,rtol=0,equal_nan=True)
def load(f):return loadmat(f,simplify_cells=True)
def path(base,c,r,s,m):return base/'runs'/c/f'r{r}_shock'/str(s)/m/'trajectory.mat'
def archive(r,s,m='joint'):
    return path(V,'holdout' if r>=300000 else 'new',r,s,m)
cols=np.r_[0:35,37:61]
def basic(f):
    d=load(f);o=read(f.with_name("outcome.json"))
    a,b=metrics({},d,o)
    return dict(route=o['route'],seed=o['seed'],m=o['mode'],completed=int(o['complete']),rms=a['whole_RMS_cm'],peak=a['whole_peak_cm'],joint=a['joint'],ret=a['retained'],time=a['duration_s'],a1=b[0]['arc_RMS_cm'],a5=b[4]['arc_RMS_cm'],a6=b[5]['arc_RMS_cm'])
def quick(name):
    jobs=read(H/(name+'.json'));lst=[]
    for q in jobs:
        f=path(H,q['cohort'],q['route'],q['seed'],q['mode'])
        if f.with_name('outcome.json').exists():lst.append(basic(f))
    x=pd.DataFrame(lst)
    print(len(x),'/',len(jobs))
    if len(x):
        print(x.groupby('m').agg(n=('rms','size'),comp=('completed','sum'),rms=('rms','mean'),peak=('peak','max'),joint=('joint','sum'),ret=('ret','sum'),duration=('time','mean'),a1=('a1','mean')).round(2))
        print(x.pivot_table(index='route',columns='m',values='rms').round(2))
if __name__=='__main__':quick(sys.argv[1])
