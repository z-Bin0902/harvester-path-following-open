"""By-trip comparisons. Mirror trials and the two batches stay separate."""
from data8 import *
from results8 import GROUPS
MAIN=['test','long','mirror','stress','follow','confirm','reversed']
CONT=['cycles','long','mirror','confirm','reversed']
DIAG=['joint','rate','rateSlip','query','refine','both','local','sync']
COMPARE=[('rateSlip','local'),('joint','local'),('rateSlip','query'),('rateSlip','refine'),('rateSlip','both'),('both','local'),('local','sync'),('rateSlip','sync')]
def trips(k):
    x=tab(k+'_cases');keys=['pattern','mode','route','seed']
    if k in MAIN:x=x.merge(tab(k+'_hold').drop(columns=['cohort','speed6']),on=keys,validate='1:1')
    if k in CONT:
        first='last_out_cm' if k not in ('mirror','reversed') else 'last_second'
        second='last_second' if first=='last_out_cm' else 'last_out_cm'
        x['left_cm']=x[first];x['right_cm']=x[second]
        x['group']='all'
    else:x['group']=x.pattern
    return x
def pair(x,cols,m0,m1):
    def extract(m):return x[x['mode']==m].set_index(['pattern','route','seed'])
    a=extract(m0);b=extract(m1)
    assert set(a.index)==set(b.index)
    return a,b,b[cols]-a[cols]
def build(groups=GROUPS):
    out=[];timing=[];rawpairs=[];summary=[];byroute=[];byseed=[];over=[];visits=[];jointwin=[];memo=[];exams=[]
    for k in groups:
        x=trips(k)
        for m,a in x.groupby('mode'):
            timing.append(dict(cohort=k,mode=m,n=len(a),ticks=a.ticks.sum(),ok=a.complete.sum(),joint=a.joint.sum(),retained=a.retained.sum(),turns=a.planned_exits.sum(),
            fail=a.fail.sum(),mean_ms=np.average(a.mean_ms,weights=a.ticks),p99=a.p99.max(),max_ms=a.max_ms.max(),above200=a.over200.sum(),after21=a.over_hot.sum()))
        for _,r in x[x.over200>0].iterrows():
            f=raw(next(q for q in jobs(k) if (q['mode'],q['route'],q['seed'],q['pattern'])==(r['mode'],r.route,r.seed,r.pattern)))
            t=load(f)['trace'];ms=t[:,61]
            for ix in np.flatnonzero(ms>200):over.append(dict(key(r),row=ix+1,ms=ms[ix],mat=str(f.relative_to(H))))
        cols='whole_RMS_cm whole_peak_cm arc_RMS_cm out_cm out_peak duration_s new6 e2_cm e10m_cm e30m_cm e20_cm peak6_cm dist_m speed6 back6 arc3 out3 out5 new6band adjust slew6'.split()
        if k in MAIN:cols+='e620 peak620 stable v620 e10m30 last6'.split()
        if k in CONT:
            cols+='last_arc_RMS_cm last_out_cm last_second last_pair left_cm right_cm all_soft1 all_soft2 last_out_peak last_second_peak last_out_v last_yawlag_m last_mid_span'.split()
            v=tab(k+'_visits')
            for (e,t,m,j),a in v.groupby(['event','target','mode','visit']):
                visits.append(dict(cohort=k,event=e,target=t,mode=m,visit=j,n=len(a),**a[['long_cm','e6','first','out','pair','next_arc','out2']].mean().to_dict()))
        if k in ['test','follow','dev']:
            mem=tab(k+'_memory')
            for (old,m),a in mem.groupby(['old','mode']):
                memo.append(dict(cohort=k,old=old,mode=m,n=len(a),before=a.before_dy_cm.mean(),after=a.after_dy_cm.mean()))
        if k in MAIN and k!='stress':
            ex=tab(k+'_exam_groups');ex['cohort']=k;exams.append(ex)
        for group,g in x.groupby('group'):
            for mode,a in g.groupby('mode'):
                z=dict(cohort=k,group=group,mode=mode,n=len(a),complete=a.complete.sum(),retained=a.retained.sum(),joint=a.joint.sum(),turns=a.planned_exits.sum(),within6=a.new6band.sum(),**a[cols].mean().to_dict())
                if k in MAIN:z.update(stay620=a.stable.sum(),confirmed_s=a.confirmed_s.median(),confirmed_interactions=a.ready_interactions.median(),confirmed=a.confirmed_s.count())
                out.append(z)
            modes=set(g['mode'])
            for m0,m1 in COMPARE:
                if not {m0,m1}<=modes:continue
                a,b,d=pair(g,cols,m0,m1)
                base=dict(cohort=k,group=group,before=m0,after=m1)
                if k in CONT:
                    i=d.last_out_cm<0;j=d.last_second<0
                    jointwin.append(dict(base,n=len(d),first=i.sum(),second=j.sum(),both=(i&j).sum(),neither=(~i&~j).sum(),pair=(d.last_pair<0).sum(),all=(d.whole_RMS_cm<0).sum()))
                for u,r in d.iterrows():rawpairs.append(dict(base,pattern=u[0],route=u[1],seed=u[2],**r.to_dict()))
                rd=d.groupby(level='route').mean();sd=d.groupby(level='seed').mean()
                for df,keyname,rows in [(rd,'route',byroute),(sd,'seed',byseed)]:
                    for j,r in df.iterrows():rows.append(dict(base,**{keyname:j},n=sum(d.index.get_level_values(keyname)==j),**r.to_dict()))
                for metric in cols:
                    v=d[metric]
                    summary.append(dict(base,metric=metric,n=len(d),valid=v.count(),old=a[metric].mean(),new=b[metric].mean(),change=v.mean(),median=v.median(),
                       decreased=(v< -1e-9).sum(),increased=(v>1e-9).sum(),routes=len(rd),route_down=(rd[metric]< -1e-9).sum(),best=rd[metric].min(),worst=rd[metric].max(),seeds=len(sd),seed_down=(sd[metric]< -1e-9).sum()))
    for name,data in [('timing',timing),('overruns',over),('groups',out),('pairs',summary),('changes',rawpairs),('by_route',byroute),('by_seed',byseed),('both_turns',jointwin),('retention',memo),('visits',visits),('exams',pd.concat(exams))]:
        save(name,data)
    print(pd.DataFrame(timing)[['n','ok','ticks','joint','retained','turns','fail','above200','after21']].sum().to_dict())
def mirrorcheck(k1,k2):
    by={(q['pattern'],q['route'],q['seed'],q['mode']):q for q in jobs(k1)};out=[]
    for q in jobs(k2):
        a=load(raw(by[q['pattern'],q['route'],q['seed'],q['mode']]));b=load(raw(q))
        eq(b['reference'],a['reference']*[1,1,-1,-1,-1]);eq(a['gates'],b['gates']);eq(a['rawNav'][0],b['rawNav'][0])
        n=min(len(a['trace']),len(b['trace']));eq(a['noise'][:n],b['noise'][:n]);assert a['veh']==b['veh']
        out.append(dict(key(q),shared_ticks=n,original=k1))
    save(k2+'_links',out)
if __name__=='__main__':
    build();mirrorcheck('long','mirror');mirrorcheck('confirm','reversed')
