"""Track the actual 6-20 s error and progress. Separate this from the open-loop exam."""
from data8 import *
def evaluate(k):
    rows=[];curves=[]
    for q in jobs(k):
        d=load(raw(q));t=d['trace'];start=switches(q,d)[0];w=t[start:start+101];e=100*w[:,2]
        assert len(w)==101
        s=t[start:,1]-w[0,1];assert s[-1]>=30
        dist=np.interp(np.arange(100,301)/10,s,100*t[start:,2])
        bad=np.flatnonzero(abs(e[30:])>5+1e-11);early=np.flatnonzero(abs(e)>5+1e-11)
        since=0 if not len(early) else int(early[-1])+1
        r=dict(key(q),e620=rms(e[30:]),peak620=peak(e[30:]),stable=int(not len(bad)),nOK=71-len(bad),v620=w[30:,40].mean(),
             late_dist=s[100]-s[30],e10m30=rms(dist),ready_s=since/5 if since<=95 else np.nan,confirmed_s=(since+5)/5 if since<=95 else np.nan,
             ready_interactions=since+5 if since<=95 else np.nan,duration20=s[100],speed6=w[:31,40].mean(),last6=rms(e[70:]))
        if k=='review':r['origin']=q['origin']
        rows.append(r)
        for j in range(101):
            curves.append(dict(key(q),sec=j/5,steps=j,ey_cm=e[j],station=s[j],v=w[j,40],u=w[j,15],x=w[j,4],y=w[j,5]))
            if k=='review':curves[-1]['origin']=q['origin']
    x=save(k+'_hold',rows);save(k+'_series',curves)
    g=x.groupby((['origin'] if k=='review' else [])+['pattern','mode'])
    a=g.agg(n=('route','size'),e620=('e620','mean'),peak620=('peak620','mean'),stable=('stable','sum'),nOK=('nOK','sum'),v620=('v620','mean'),speed6=('speed6','mean'),e10m30=('e10m30','mean'),ready_s=('ready_s','median'),confirmed_s=('confirmed_s','median'),confirmed=('confirmed_s','count'),last6=('last6','mean')).reset_index()
    save(k+'_hold_groups',a)
    print(k,len(rows),flush=True)
if __name__=='__main__':
    for k in sys.argv[1:] or ['test','long','mirror','stress','follow','confirm','reversed']:evaluate(k)
