"""Paths, standard scoring and paired run access."""
from pathlib import Path
import numpy as np,pandas as pd,json,os,sys,hashlib
from scipy.io import loadmat
from plan import H
P=Path(os.environ.get('P',H.parents[1])).resolve()
C=P/'experiments/capacity_v4'
S=H/'summary';F=H/'figures'
sys.path.insert(0,str(P/'experiments/normal_measurement_v2'))
from score import rms,peak,lookup,bandwindow,metrics
if not __debug__: raise RuntimeError('Use Python without -O')
def read(f):return json.loads(Path(f).read_text())
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def eq(x,y):np.testing.assert_array_equal(x,y)
def close(x,y,tol=1e-10):np.testing.assert_allclose(x,y,atol=tol,rtol=0,equal_nan=True)
def save(name,rows):
    S.mkdir(exist_ok=True)
    t=pd.DataFrame(rows)
    t.to_csv(S/(name+'.csv'),encoding='utf-8-sig',float_format='%.12g',index=False)
    return t
def tab(name):return pd.read_csv(S/(name+'.csv'))
def raw(q):return H/'runs'/q['cohort']/q['scene']/str(q['seed'])/q['mode']/'trajectory.mat'
def jobs(group):return read(H/(group+'.json'))
def load(f):return loadmat(f,simplify_cells=True)
def get(group,r,s,p,m):return load(H/'runs'/group/f'r{r}_{p}'/str(s)/m/'trajectory.mat')
def key(q):return {k:q[k] for k in ('cohort','pattern','route','seed','mode')}
def table(group):
    rows=[]
    for q in jobs(group):
        f=raw(q);j=f.with_name('outcome.json')
        if not j.is_file():continue
        d=load(f);o=read(j);z=d['trace']
        a,b=metrics(key(q),d,o)
        rows.append(dict(key(q),ok=a['complete'],rms=a['whole_RMS_cm'],peak=a['whole_peak_cm'],arc=a['arc_RMS_cm'],joint=a['joint'],ex=a['retained'],time=a['duration_s'],**{f"t{i+1}":h['arc_RMS_cm'] for i,h in enumerate(b)}))
    return pd.DataFrame(rows)
def quick(group):
    t=table(group);print(len(t),'of',len(jobs(group)))
    if len(t):
        print(t.groupby(['pattern','mode']).agg(n=('ok','size'),ok=('ok','sum'),rms=('rms','mean'),peak=('peak','max'),arc=('arc','mean'),joint=('joint','sum'),ex=('ex','sum'),t1=('t1','mean'),t3=('t3','mean'),t4=('t4','mean'),t5=('t5','mean'),t6=('t6','mean'),time=('time','mean')).round(2))
        print(t.pivot_table(index=['route','pattern'],columns='mode',values='t3').round(2))
if __name__=='__main__':quick(sys.argv[1])
