"""Exploratory time alignment. Labels are outcomes of sync, never available online."""
from data8 import *
def study():
    labels=tab('reversed_hold').query("mode=='sync' and pattern=='BABABABABAB'").set_index(['route','seed']).stable.to_dict()
    rows=[];totals=[]
    for q in jobs('reversed'):
        if q['pattern'][0]!='B':continue
        d=load(raw(q));t=d['trace'];ix=switches(q,d)[0]
        j=np.arange(20,41);z=t[ix+j];miss=1-labels[q['route'],q['seed']]
        base=dict(key(q),miss=miss)
        for s,a in zip(j,z):
            rows.append(dict(base,sec=s/5,ey_cm=a[2]*100,station=a[1],mid=(a[42]+a[43])/2,
                u=a[15],du=a[45],right_limit=int(a[45]<=-.105+1e-8),v=a[40],yaw=a[41],measured_curvature=a[55]))
        t0=z[(j>=29)&(j<=31)];late=t[ix+30:ix+101];bad=late[abs(late[:,2])>.05]
        totals.append(dict(base,limiting=sum(t0[:,45]<=-.105+1e-8),du=t0[:,45].sum(),
            start_u=z[8,15],end_u=z[11,15],start_yaw=z[8,41],end_yaw=z[11,41],
            peak_cm=peak(late[:,2]*100),bad=len(bad),mean620=rms(late[:,2]*100)))
    save('lag',rows);v=save('lag_trips',totals)
    print(v.groupby(['miss','mode'])[['limiting','du','start_u','end_u','start_yaw','end_yaw','peak_cm','bad','mean620']].mean().round(3))
if __name__=='__main__':study()
