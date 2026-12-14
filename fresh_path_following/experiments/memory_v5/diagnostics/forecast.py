"""Post hoc forecasts on exactly the SAME measured prefix and real V5 command sequence.
No predictions or interventions here are sent back to any controller.
"""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from identify import *
from retention import exam
a=tab('exit_forks').query('point==2')
rows=[]
for (pat,r,s),group in a.groupby(['pattern','route','seed']):
    root=H/'runs/longrun'/f'r{r}_{pat}'/str(s)/'adaptive/trajectory.mat'
    d=load(root);t=d['trace'];x,y,c=inputs(t);z=d['rawNav'];u=t[:,15]
    G=stats(x,x,.90);B=stats(x,y,.90)
    q=group.set_index('mode');f=load(H/q.loc['live','mat']);start=int(f['tick'])-1;g=f['g']
    i=np.arange(start+1,np.flatnonzero(t[:,1]>=g[3])[0]-5+1);end=i+5
    vert=np.c_[z[:,5],z[:,4],(z[:,7]-z[:,6])/2]
    pos=t[i,1]-g[2];curv=t[i,55]
    h=z[i,2];dy=(z[end,1]-z[i,1])*np.cos(h)-(z[end,0]-z[i,0])*np.sin(h)
    Z=(u,z,i,end,dy,vert,c[i])
    mask0=(pos<0)&(t[end,1]<g[2]);mask1=(t[i,55]>=0)&(t[end,55]<0)
    mask2=(t[i,1]>=g[2])&(t[end,1]<g[3])
    assert mask0.sum()>0 and mask1.sum()>0 and mask2.sum()>0
    for mode in ['live','latest','read','early','earlyread']:
        if mode=='live':
            W=d['paramsLog'][i,:18].reshape(-1,3,6).transpose(0,2,1)
        else:
            C=load(H/q.loc[mode,'mat'])['stored']
            W=C[:6]+c[i,None,None]*C[6:]
            if mode in ['early','latest']:
                W=W+np.linalg.solve(G[i-1]+FAST,B[i-1]-G[i-1]@W)
        for label,mask in [('arc',mask0),('cross',mask1),('out',mask2)]:
            trial=(u,z,i[mask],end[mask],dy[mask],vert,c[i[mask]])
            vals=exam(trial,W[mask][None,:,:,:])[0]
            rows.append(dict(pattern=pat,route=r,seed=s,mode=mode,part=label,n=int(mask.sum()),dy_cm=vals[0],yaw_rad_s=vals[1],lat_m_s=vals[2],belt_m_s=vals[3],umax=abs(u[i[mask]]).max()))
q=save('matched_forecast',rows)
h=q.groupby(['part','mode']).agg(n=('route','size'),windows=('n','sum'),dy_cm=('dy_cm','mean'),yaw=('yaw_rad_s','mean'),lat=('lat_m_s','mean'),above_test=('umax',lambda z:sum(z>.64823))).reset_index()
print(save('forecast_groups',h).round(4).to_string(index=False))
