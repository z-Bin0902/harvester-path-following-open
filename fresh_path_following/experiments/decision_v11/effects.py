"""Predefined within-system contrasts. Never merge stopped prefixes with completed trips."""
from common import *
def main():
    rows=[];parts=[];c=tab('cases')
    for wheel in (True,False):
        b=c[(c.cohort=='wheel')==wheel]
        for m,r in [('rl','rlhold'),('rl','rlmodel'),('joint','freeze'),('joint','novalue'),('joint','cruise'),('joint','nomargin'),('joint','nomemory'),('joint','servo'),('joint','expected')]:
            x=b[b['mode']==m].merge(b[b['mode']==r],on=ID,suffixes=('_on','_ref'),validate='1:1')
            if len(x)==0:continue
            shared=x[(x.complete_on==1)&(x.complete_ref==1)].copy()
            tag=dict(family='wheel' if wheel else 'track',on=m,reference=r)
            shared['delta']=shared.whole_cm_on-shared.whole_cm_ref
            rows.append(dict(tag,n=len(x),done_on=x.complete_on.sum(),done_ref=x.complete_ref.sum(),shared=len(shared),
                rms_on=shared.whole_cm_on.mean(),rms_ref=shared.whole_cm_ref.mean(),rms_gain_pct=100*(1-shared.whole_cm_on.mean()/shared.whole_cm_ref.mean()),
                lower=sum(shared.delta<0),seconds_on=shared.full_s_on.mean(),seconds_ref=shared.full_s_ref.mean(),
                seconds_delta_pct=100*(shared.full_s_on.mean()/shared.full_s_ref.mean()-1)))
            for dim in ('route','seed'):
                for (co,id0),h in x.groupby(['cohort',dim]):
                    k=h.dropna(subset=['whole_cm_on','whole_cm_ref'])
                    parts.append(dict(tag,cohort=co,dimension=dim,group=id0,n=len(h),done_on=h.complete_on.sum(),done_ref=h.complete_ref.sum(),
                         shared=len(k),on_cm=k.whole_cm_on.mean(),ref_cm=k.whole_cm_ref.mean(),delta_cm=(k.whole_cm_on-k.whole_cm_ref).mean(),
                         stable_on=h.stable_on.sum(),stable_ref=h.stable_ref.sum()))
    save('effects',rows);save('by_route_seed',parts)
if __name__=='__main__':main()
