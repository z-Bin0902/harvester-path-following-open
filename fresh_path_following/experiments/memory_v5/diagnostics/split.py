"""Account for every sample between entry of the first and exit of the second turn."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from data5 import *
rows=[]
for q in jobs('extended/schedule'):
    d=load(raw(q));t=d['trace'];pos=t[:,1];e=t[:,2]*100
    for k in range(1,11):
        g,h=d['gates'][2*k:2*k+2]
        bounds=np.r_[g,h];allpts=sum((pos>=g[0])&(pos<h[3]))
        for name,lo,hi in zip(['entry1','arc1','end1','between','entry2','arc2','end2'],bounds,bounds[1:]):
            mask=(pos>=lo)&(pos<hi);z=e[mask]
            rows.append(dict(key(q),target=q['pattern'][k],visit=(k+1)//2,phase=k+1,part=name,n=len(z),pair_n=allpts,contribution_cm2=np.sum(z*z)/allpts,rms=rms(z),peak=peak(z)))
x=save('segments',rows)
v=tab('long_visits').set_index(['route','seed','pattern','mode','phase']).sort_index()
a=x.groupby(['route','seed','pattern','mode','phase']).contribution_cm2.sum();close(a.values,v.pair.values**2,1e-7)
h=x.groupby(['pattern','target','mode','visit','part']).agg(n=('route','size'),mean_cm2=('contribution_cm2','mean'),rms=('rms','mean'),worst=('peak','max')).reset_index()
h['fraction']=h.mean_cm2/h.groupby(['pattern','target','mode','visit']).mean_cm2.transform('sum')
save('segment_groups',h)
print(h[(h.target=='B') & (h.pattern.str.startswith('A')) & (h['mode']=='adaptive') & h.visit.isin([1,5])].round(3).to_string(index=False))
