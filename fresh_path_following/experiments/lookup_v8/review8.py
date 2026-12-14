"""Post-hoc check on previously observed cases. Never count old controls again."""
from results8 import one_trip
from tables8 import trips,pair
from late8 import evaluate
from data8 import *
def score():
    records=[];cases=[];turns=[];events=[];over=[]
    for q in jobs('review'):
        x=raw(q);origin=q['origin'];old=raw(dict(q,cohort=origin,mode='local'));d=load(x)
        a,b,c,times=one_trip(q,d,read(x.with_name('outcome.json')),load(old))
        for y in (a,*b,*c):y.update(origin=origin)
        cases.append(a);turns.extend(b);events.extend(c)
        records.append(dict(key(q),origin=origin,ticks=len(d['trace']),mat=str(x.relative_to(H)),matched=str(old.relative_to(H)),sha256=sha(x),outcome_sha256=sha(x.with_name('outcome.json'))))
        for j in np.flatnonzero(d['trace'][:,61]>200):over.append(dict(key(q),origin=origin,row=j+1,ms=d['trace'][j,61],mat=str(x.relative_to(H))))
    for k,r in [('records',records),('cases',cases),('turns',turns),('events',events)]:save('review_'+k,r)
    save('review_overruns',pd.DataFrame(over,columns=['cohort','pattern','route','seed','mode','origin','row','ms','mat']))
    evaluate('review')
def compare():
    keys=['origin','pattern','mode','route','seed']
    rows=[];delta=[];wins=[]
    new=tab('review_cases').merge(tab('review_hold').drop(columns=['cohort','speed6']),on=keys,validate='1:1')
    for k,v in new.groupby('origin'):
        old=trips(k);both=pd.concat([v,old[old['mode'].isin(['rateSlip','local'])]],ignore_index=True)
        ms=['whole_RMS_cm','whole_peak_cm','duration_s','arc_RMS_cm','new6','peak6_cm','e620','peak620','last6','e10m_cm','e30m_cm','e10m30','v620']
        if k in ['long','mirror']:ms+=['last_out_cm','last_second','last_pair','last_out_peak','last_second_peak','all_soft1','all_soft2']
        groups=list(both.groupby('pattern'))
        if k in ['long','mirror']:groups+=[('all',both)]
        for p,x in groups:
            for m,y in x.groupby('mode'):
                rows.append(dict(origin=k,pattern=p,mode=m,n=len(y),complete=y.complete.sum(),retained=y.retained.sum(),joint=y.joint.sum(),turns=y.planned_exits.sum(),within6=y.new6band.sum(),stay620=y.stable.sum(),**y[ms].mean().to_dict()))
            for m in ['local','rateSlip']:
                a,b,d=pair(x,ms,m,'sync')
                if p!='all':
                    for z,r in d.iterrows():delta.append(dict(origin=k,pattern=p,route=z[1],seed=z[2],before=m,after='sync',**r.to_dict()))
                if k in ['long','mirror']:
                    i=d.last_out_cm<0;j=d.last_second<0
                    wins.append(dict(origin=k,pattern=p,before=m,after='sync',n=len(d),first=i.sum(),second=j.sum(),both=(i&j).sum(),neither=(~i&~j).sum(),pair=(d.last_pair<0).sum(),all=(d.whole_RMS_cm<0).sum()))
    save('review_groups',rows);save('review_changes',delta);save('review_both',wins)
    print(new[['ticks','complete','joint','planned_exits','retained','fail','over200','over_hot']].sum().to_dict())
if __name__=='__main__':score();compare()
