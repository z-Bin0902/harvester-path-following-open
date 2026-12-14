"""Route/seed paired contrasts. All means are by trip unless a table gives counts of actions or pairs."""
from data7 import *
from results7 import GROUPS
ID=['route','pattern','seed']
def paired(y,which,cols,pairs):
    out=[]
    for m0,m1 in pairs:
        sub=y[y['mode'].isin([m0,m1])]
        for kind,x in sub.groupby(which):
            a=x[x['mode']==m0].set_index(ID)
            b=x[x['mode']==m1].set_index(ID)
            assert set(a.index)==set(b.index)
            if not len(a):continue
            for name in cols:
                d=b[name]-a[name];rd=d.groupby(level='route').mean();sd=d.groupby(level='seed').mean()
                out.append(dict(group=kind,before=m0,after=m1,metric=name,trips=len(a),scored=d.count(),old=a[name].mean(),new=b[name].mean(),delta=d.mean(),
                  median=d.median(),reduced=sum(d< -1e-9),equal=sum(abs(d)<=1e-9),increased=sum(d>1e-9),routes=len(rd),route_down=sum(rd< -1e-9),route_min=rd.min(),route_max=rd.max(),seeds=len(sd),seed_down=sum(sd< -1e-9)))
    return out
def totals():
    timing=[];over=[];cases=[];mem=[];speed=[];long=[];dev=[];effects=[];detail=[]
    for c in GROUPS:
        x=tab(c+'_cases');lng=c in ['longrun','repeat'];examset=c in ['test','extra']
        for m,a in x.groupby('mode'):
            timing.append(dict(cohort=c,mode=m,n=len(a),ticks=a.ticks.sum(),complete=a.complete.sum(),retained=a.retained.sum(),joint=a.joint.sum(),turns=a.planned_exits.sum(),fail=a.fail.sum(),
             mean_ms=np.average(a.mean_ms,weights=a.ticks),p99max_ms=a.p99.max(),worst_ms=a.max_ms.max(),over200=a.over200.sum()))
        for r in x[x.over200>0].to_dict('records'):
            f=H/f"runs/{c}/r{r['route']}_{r['pattern']}/{r['seed']}/{r['mode']}/trajectory.mat";d=load(f);ms=d['trace'][:,61]
            for j in np.flatnonzero(ms>200):over.append(dict(key(r),tick=j+1,ms=ms[j],mat=str(f.relative_to(H))))
        cols=['new6','new6band','e2_cm','e10m_cm','e30m_cm','peak6_cm','e20_cm','dist_m','speed6','excited','sat6','slew6','pref6','back6','whole_RMS_cm','whole_peak_cm','arc_RMS_cm','out_cm','duration_s','arc3','out3','arc5','out5','sat','slew']
        if lng:
            cols+=['last_out_cm','last_out_peak','last_right_out','last_arc_RMS_cm','last_yawlag_m','last_gate_out','last_out_v']
            v=tab(c+'_visits')
            for (e,t,m,j),b in v.groupby(['event','target','mode','visit']):
                long.append(dict(cohort=c,event=e,target=t,mode=m,visit=j,n=len(b),**b[['long_cm','e6','first','out','pair','next_arc','out2']].mean().to_dict()))
        for (m,p),a in x.groupby(['mode','pattern']):
            cases.append(dict(cohort=c,mode=m,pattern=p,n=len(a),complete=a.complete.sum(),joint=a.joint.sum(),retained=a.retained.sum(),turns=a.planned_exits.sum(),within6=a.new6band.sum(),**a[cols].mean().to_dict()))
        if lng:
            for m,a in x.groupby('mode'):
                cases.append(dict(cohort=c,mode=m,pattern='both',n=len(a),complete=a.complete.sum(),joint=a.joint.sum(),retained=a.retained.sum(),turns=a.planned_exits.sum(),within6=a.new6band.sum(),**a[cols].mean().to_dict()))
        if not lng:
            y=tab(c+'_proof');y['pass20']=y.s20<=5
            for (e,t,m),a in y.groupby(['event','target','mode']):
                speed.append(dict(cohort=c,mode=m,target=t,event=e,n=len(a),confirmed=a.confirmed.sum(),sec=a.confirm_s.median(),steps=a.confirm_steps.median(),min_steps=a.confirm_steps.min(),max_steps=a.confirm_steps.max(),n20=a.pass20.sum(),**a[['s0','s2','s4','s6','s10','s20']].mean().to_dict()))
            for (p,m),a in tab(c+'_memory').groupby(['old','mode']):
                mem.append(dict(cohort=c,mode=m,old=p,n=len(a),**a[['before_dy_cm','after_dy_cm','change_dy_cm']].mean().to_dict()))
        if not (examset or lng):continue
        x['group']='both' if lng else x.pattern
        cmp=[('joint','rate')]+([('joint','rateSlip'),('rate','rateSlip')] if c in ['extra','repeat'] else [])
        if c=='test':cmp+=[('baseNom','rate'),('joint','rateUnion')]
        for y in paired(x,'group',cols,cmp):effects.append(dict(cohort=c,**y))
        for m0,m1 in cmp:
            a=x[x['mode']==m0].set_index(ID);b=x[x['mode']==m1].set_index(ID)
            for u,r in (b[cols]-a[cols]).iterrows():detail.append(dict(zip(ID,u),cohort=c,before=m0,after=m1,**r.to_dict()))
    save('timing',timing);save('overruns',over);save('groups',cases);save('confirmation',speed);save('retention',mem);save('visits',long);save('pairs',effects)
    a=save('changes',detail)
    for col in ['route','seed']:
        k=['cohort','pattern','before','after',col];v=a.groupby(k)
        b=v.mean(numeric_only=True).drop(columns=['seed' if col=='route' else 'route']);b['n']=v.size()
        save('changes_'+col,b.reset_index())
    print('PASS totals',pd.DataFrame(timing)[['n','ticks','complete','retained','joint','turns','fail','over200']].sum().to_dict())
if __name__=='__main__':totals()
