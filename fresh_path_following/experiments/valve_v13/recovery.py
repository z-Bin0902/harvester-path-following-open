"""Post-load first and lasting in-band checks. Do not credit a trajectory that never leaves twice."""
from aggregate import *
def study():
    out=[]
    for b in ['locked','lockfast','minimum']:
        for r in table(b+'_cases').itertuples():
            if r.mode not in ('unscaled','unscaledhold','unscaledmodel','blind','grid40'):continue
            d=pd.read_csv(H/r.raw,usecols=['ey','kg','time','updates','critic_samples'])
            i=np.flatnonzero(d.kg.to_numpy()==2100)[0]
            e=d.ey.iloc[i:i+101].to_numpy()*100
            assert len(e)==101
            ok=abs(e)<=5
            # Endpoint of first 1 s interval in band that stays in through t=20 s.
            last=1+max(np.flatnonzero(~ok),default=-1)
            confirmed=last+5 if last<=95 else np.nan
            first=np.flatnonzero(np.convolve(ok.astype(int),np.ones(6),'valid')==6)
            before=d.iloc[i]
            out.append(dict(batch=b,id=r.id,mode=r.mode,scene=r.scene,step=i,updates=before.updates,critic_samples=before.critic_samples,
                           kept=r.inside,first_1s_steps=first[0]+5 if len(first)>0 else np.nan,stays_steps=confirmed,
                           stays_s=.2*confirmed,first_30_steps=int(len(first)>0 and first[0]<=25),kept_count=(abs(e[30:])<=5).sum(),
                           peak_cm=abs(e[30:]).max(),raw=r.raw))
    a=save('recovery',out)
    print(a[a.batch=='locked'].groupby(['scene','mode'])[['kept','first_30_steps','kept_count','peak_cm','stays_steps']].agg({'kept':'sum','first_30_steps':'sum','kept_count':'sum','peak_cm':'mean','stays_steps':'count'}).to_string())
if __name__=='__main__':study()
