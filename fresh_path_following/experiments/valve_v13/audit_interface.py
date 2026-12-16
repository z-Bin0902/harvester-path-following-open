"""Check prior action semantics on intervals actually stepped, excluding the final zero-duration row."""
from pathlib import Path
import os
import pandas as pd
import numpy as np
from scipy.io import loadmat
H=Path(__file__).resolve().parent
P=Path(os.environ.get('P',H.parents[1]))
def audit():
    out=[]
    for study,mode,kind in [('drive_v12','linked','track'),('drive_v12','rl','track'),('decision_v11','rl','wheel')]:
        h=P/'experiments'/study
        rows=pd.read_csv(h/'summary/cases.csv')
        for _,q in rows[(rows['mode']==mode)&((rows.cohort=='wheel')==(kind=='wheel'))].iterrows():
            t=loadmat(h/q.raw,variable_names=['trace'])['trace']
            z=t[:-1];u=z[:,15];assert np.allclose(t[1:,11],u)
            r=dict(study=study,kind=kind,mode=mode,route=q.route,seed=q.seed,cohort=q.cohort,source='../'+study+'/'+q.raw,n=len(u),nonzero=sum(abs(u)>1e-9))
            if kind=='track':
                assert np.max(abs(.5*(z[:,43]-z[:,42])-u))<1e-9
                lo=z[:,42:44].min(axis=1)
                key=abs(u)>=.05
                r.update(both_forward=sum(lo>0),different=sum(key),inner_min_ms=lo.min(),
                        desired_diff_min_ms=u.min(),desired_diff_max_ms=u.max(),
                        both_sides_moved=sum((abs(np.diff(z[:,42:44],axis=0))>1.e-5).all(axis=1)),
                        cmd_actual_rms_ms=np.sqrt(np.mean((t[1:,16]-u)**2)))
            else:
                r.update(target_abs_max_deg=np.rad2deg(abs(u).max()),next_angle_rmse_deg=np.rad2deg(np.sqrt(np.mean((u-t[1:,16])**2))),
                    limited_intervals=sum(abs(z[:,45])>=np.deg2rad(3.2)-1e-7))
            out.append(r)
    x=pd.DataFrame(out)
    assert len(x)==168
    x.to_csv(H/'summary/input_audit.csv',index=False)
    print(x.groupby(['kind','mode']).sum(numeric_only=True)[['n','nonzero','both_forward','different','limited_intervals']])
    print(x.groupby(['kind','mode']).agg({'inner_min_ms':'min','target_abs_max_deg':'max','next_angle_rmse_deg':'mean','cmd_actual_rms_ms':'mean'}).to_string())
if __name__=='__main__':audit()
