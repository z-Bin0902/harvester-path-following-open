from data9 import *
GROUPS=['dev','short','mirror','long','stress']
KEYS=[('sync','direct'),('sync','history'),('sync','pure'),('history','direct'),('pure','direct')]
COLS='new6 peak6_cm new6band e10m_cm e30m_cm rms10m30 rms620 peak620 stable rms1420 speed620 eqdist20 slew48 rms48 whole_RMS_cm whole_peak_cm duration_s arc_RMS_cm arc_peak_cm out_cm back6 mean_ms'.split()
LONG='last_out_cm last_second last_pair last_out_peak last_second_peak all_soft1 all_soft2'.split()
def aggregate(names=GROUPS):
    rows=[];pairs=[];byroute=[];byseed=[];diff=[];joint=[];time=[];cold=[];retention=[];links=[]
    for k in names:
        x=tab(k+'_cases');cols=COLS+(LONG if k in ('dev','long','mirror') else [])
        if k=='dev':x['group']=x.side+x.target
        elif k=='stress':x['group']=x.pattern
        else:x['group']=x.target
        for m,y in x.groupby('mode'):
            time.append(dict(cohort=k,mode=m,n=len(y),ok=y.complete.sum(),turns=y.planned_exits.sum(),retained=y.retained.sum(),joint=y.joint.sum(),
                     ticks=y.ticks.sum(),ms=np.average(y.mean_ms,weights=y.ticks),p99_max=y.p99.max(),max_ms=y.max_ms.max(),
                     over=y.over200.sum(),hot=y.over_hot.sum(),fail=y.fail.sum()))
            cold.append(dict(cohort=k,mode=m,n=len(y),ok=y.first_joint_s.count(),sec=y.first_joint_s.median(),
                   steps=y.first_joint_steps.median(),model=y.first_joint_model.median(),value=y.first_joint_value.median()))
        bags=list(x.groupby('group'))+[('all',x)]
        for g,a in bags:
            for m,y in a.groupby('mode'):
                rows.append(dict(cohort=k,group=g,mode=m,n=len(y),complete=y.complete.sum(),joint=y.joint.sum(),retained=y.retained.sum(),turns=y.planned_exits.sum(),within6=y.new6band.sum(),stay620=y.stable.sum(),
                       median_s=y.ready.median(),ready=y.ready.count(),**y[cols].mean().to_dict()))
            for m,b in KEYS:
                if not set([m,b]).issubset(a['mode']):continue
                def one(o):return a[a['mode']==o].set_index(['scene','seed','route'])[cols].sort_index()
                old=one(m);new=one(b);assert old.index.equals(new.index) and old.index.is_unique
                d=new-old;tag=dict(cohort=k,group=g,base=m,method=b)
                if k in ['mirror','long','dev']:
                    i=d.last_out_cm<0;j=d.last_second<0
                    joint.append(dict(tag,n=len(d),first=i.sum(),second=j.sum(),both=(i&j).sum(),neither=(~i&~j).sum(),combined=(d.last_pair<0).sum(),whole=(d.whole_RMS_cm<0).sum()))
                if g!='all':
                    for z,r in d.iterrows():diff.append(dict(tag,scene=z[0],seed=z[1],route=z[2],**r.to_dict()))
                ra=d.groupby(level='route').mean();se=d.groupby(level='seed').mean()
                for dim,table,items in [('route',ra,byroute),('seed',se,byseed)]:
                    for key0,r in table.iterrows():items.append(dict(tag,**{dim:key0},n=sum(d.index.get_level_values(dim)==key0),**r.to_dict()))
                for l in cols:
                    v=d[l];pairs.append(dict(tag,metric=l,n=len(v),valid=v.count(),old=old[l].mean(),new=new[l].mean(),
                      delta=v.mean(),median=v.median(),reduced=sum(v< -1e-9),increased=sum(v>1e-9),route_down=sum(ra[l]< -1e-9),
                      routes=len(ra),seed_down=sum(se[l]< -1e-9),seeds=len(se),min_route=ra[l].min(),max_route=ra[l].max()))
        if k in ['long','mirror']:
            v=tab(k+'_visits')
            for (m,y,e,z),u in v.groupby(['mode','ground','event','visit']):
                retention.append(dict(cohort=k,mode=m,target=y,event=e,visit=z,n=len(u),**u[['long_cm','e6','first','second']].mean().to_dict()))
    if 'mirror' in names and 'long' in names:
        for q,r in zip(jobs('mirror'),jobs('long')):
            assert key(q)|{'cohort':'long'}==key(r)
            a=load(path(q));b=load(path(r));n=min(len(a['trace']),len(b['trace']))
            eq(a['reference']*[1,1,-1,-1,-1],b['reference']);eq(a['gates'],b['gates']);eq(a['noise'][:n],b['noise'][:n]);eq(a['rawNav'][0],b['rawNav'][0])
            assert a['veh']==b['veh']
            links.append(dict(key(q),ticks=n))
    for f,z in [('groups',rows),('timing',time),('cold',cold),('changes',diff),('pairs',pairs),('route',byroute),('seed',byseed),('both',joint),('memory',retention),('links',links)]:
        if z:save(f,z)
    print(pd.DataFrame(time)[['n','ok','ticks','turns','retained','joint','over','hot','fail']].sum().to_dict())
if __name__=='__main__':aggregate(sys.argv[1:] or GROUPS)
