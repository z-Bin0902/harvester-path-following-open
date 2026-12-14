"""Retrospective check of the rate-limit observation, including its counterexamples."""
from data8 import *
def score():
    keep=[]
    for k in ['reversed','review']:
        v=tab(k+'_series').query("mode=='sync'")
        if k=='review':v=v.query("origin=='mirror'")
        for (p,r,s),a in v.groupby(['pattern','route','seed']):
            eq(a.sec.values,np.arange(101)/5)
            z=a.ey_cm.values;du=np.diff(a.u.values)[28:31];id0=30+abs(z[30:]).argmax()
            bad=30+np.flatnonzero(abs(z[30:])>5);m=len(bad)
            keep.append(dict(cohort=k,pattern=p,target=p[1],route=r,seed=s,
               hit=sum(du<=-.105+1e-8),du=du.sum(),breaches=m,over=int(m>0),first_s=bad[0]/5 if m else np.nan,last_s=bad[-1]/5 if m else np.nan,
               signed_peak=z[id0],peak_s=id0/5,distance_m=a.station.iloc[id0]))
    x=save('repeat',keep)
    print(x.groupby(['cohort','target','over']).agg(n=('hit','size'),multiple=('hit',lambda s:sum(s>=2))))
if __name__=='__main__':score()
