"""Compare the phase of reversal, independent of different speeds and trajectories."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data5 import *
def cross(p,x):
    j=np.flatnonzero((x[:-1]>0)&(x[1:]<=0))[0]+1
    return p[j-1]-x[j-1]*(p[j]-p[j-1])/(x[j]-x[j-1])
a=tab('exit_forks');rows=[]
for r in a[a.point==2].itertuples():
    d=load(H/r.mat);z=d['Z'];s=z[:,1]-d['g'][2];ix=s>=0
    k=cross(s[ix],z[ix,55]);u=cross(s[ix],z[ix,15]);yaw=cross(s[ix],z[ix,41])
    w=(s>=k)&(s<=yaw)
    rows.append(dict(route=r.route,seed=r.seed,pattern=r.pattern,mode=r.mode,turnout=r.turnout,zero_ref_m=k,command_m=u,yaw_m=yaw,
        lag_cmd_m=u-k,lag_yaw_m=yaw-k,u_at_zero=np.interp(k,s,z[:,15]),v_at_zero=np.interp(k,s,z[:,40]),ticks=sum(w),
        same=sum(w&(abs(z[:,12]-z[:,13])<1e-9)),rate_limit=sum(w&(z[:,45]<=-.105+1e-8)),peak=r.peak,mat=r.mat))
x=save('reversal',rows)
print(x.groupby(['mode'])[['turnout','lag_cmd_m','lag_yaw_m','u_at_zero','v_at_zero','ticks','same','rate_limit']].mean().round(3))
for var in ['turnout','lag_cmd_m','lag_yaw_m','u_at_zero']:
    w=x.pivot(index=['pattern','route','seed'],columns='mode',values=var)
    print(var,'read < latest',sum(w['read']<w.latest),'early < latest',sum(w.early<w.latest))
print('live',x[x['mode']=='live'][['ticks','same','rate_limit']].sum())
