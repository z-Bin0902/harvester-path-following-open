"""Equal-trip summaries. Paired signs are shown both by route and by seed."""
from results import *
STUDY=GROUPS+['transfer','timing','speedtest','continued']
def gather(group,name):return pd.concat([tab(g+'_'+name) for g in group],ignore_index=True)
def aggregate():
    cases=gather(STUDY,'cases');f=cases.groupby(['cohort','pattern','mode'])
    fields=['whole_RMS_cm','arc_RMS_cm','out_cm','arc1','out1','arc3','out3','arc5','out5','duration_s','avg_v','avg_du','new6','back6','new_v','new_target','low_pref','new_pref','low_speed_steps']
    a=f[fields].mean()
    for j in ['complete','joint','retained','planned_exits','fail','over200','ticks','slew','outside']:a[j]=f[j].sum()
    for j in ['whole_peak_cm','out_peak','p99','max_ms']:a[j]=f[j].max()
    a['n']=f.size();save('groups',a.reset_index())
    long=cases[cases.cohort.isin(['longrun','transfer','continued'])];f=long.groupby(['cohort','mode'])
    b=f[fields[:2]+['duration_s','avg_du']+[c for c in long if c.startswith('last_')]].mean()
    b['n']=f.size()
    for j in ['complete','joint','retained','planned_exits','fail','over200','ticks','outside','slew']:b[j]=f[j].sum()
    for j in ['whole_peak_cm','last_out_peak','p99','max_ms']:b['worst_'+j]=f[j].max()
    save('long_groups',b.reset_index())
    visits=tab('longrun_visits')
    save('visits',visits.groupby(['mode','event','target','visit']).agg(n=('route','size'),memory_cm=('long_cm','mean'),arc=('first','mean'),out=('out','mean'),other=('out2','mean'),pair=('pair','mean'),new6=('e6','mean')).reset_index())
    groups=['test','speedtest']
    h=gather(groups+['timing'],'events');f=h.groupby(['cohort','pattern','event','mode'])
    x=f[['e2_cm','e6_cm','e10_cm','e20_cm','initial_cm']].mean();x['n']=f.size()
    x['window_n']=f.e6_cm.count();x['peak6']=f.peak6_cm.max();x['in6']=f.band6.sum();x['in20']=f.verified20.sum();x['median_s']=f.verify_s.median();x['median_n']=f.verify_steps.median()
    save('switch_groups',x.reset_index())
    for g in groups:
        p=tab(g+'_proof');r=p.groupby(['pattern','event','mode'])
        w=r.agg(n=('route','size'),passed=('confirmed','sum'),s=('confirm_s','median'),interactions=('confirm_steps','median'),avg10=('avg10','mean'),at20=('s20','mean'),pass20=('s20',lambda z:sum(z<=5)))
        save(g+'_confirm',w.reset_index())
    pairs=[]
    sets=[('longrun','longrun',NEW,A),('longrun','longrun',NEW,FREE),('transfer','transfer',NEW,A),('continued','transfer','joint',A),('continued','transfer','joint',NEW),
        ('test','test',NEW,A),('test','test',NEW,FREE),('test','test',SHORT,NEW),('test','test',NEW,LONG),('test','test',GATE,A),('test','test',SPEED,A),
        ('recheck','recheck',NEW,A),('timing','test','joint',NEW),('speedtest','speedtest','joint',NEW),('speedtest','speedtest','joint',A),('speedtest','speedtest','joint','constant')]
    for group,baseline,m,n in sets:
        i=['pattern','route','seed']
        u=cases[(cases.cohort==group)&(cases['mode']==m)].set_index(i)
        v=cases[(cases.cohort==baseline)&(cases['mode']==n)].set_index(i)
        for var in ['whole_RMS_cm','whole_peak_cm','arc_RMS_cm','duration_s','last_out_cm','last_out_peak','last_right_out','new6','arc3','arc5','out3','out5']:
            y=pd.concat([u[var],v[var]],axis=1,keys=['method_value','baseline_value']).dropna()
            if not len(y):continue
            y['change']=y.method_value-y.baseline_value;y['reduced']=y.change<-1e-8
            pairs.append(y.assign(cohort=group,method=m,baseline=n,metric=var).reset_index())
    a=save('pairs',pd.concat(pairs,ignore_index=True))
    a.loc[a.pattern.str.len()>3,'pattern']='both_orders'
    base=['cohort','pattern','method','baseline','metric']
    for col in ['route','seed',None]:
        y=a.groupby(base+([col] if col else [])).agg(n=('change','size'),method_avg=('method_value','mean'),base_avg=('baseline_value','mean'),diff=('change','mean'),lower=('reduced','sum'),best=('change','min'),worst=('change','max'))
        save('pairs_'+(col or 'groups'),y.reset_index())
    print(len(cases),'trips',cases.ticks.sum(),'ticks',cases.complete.sum(),'completed')
if __name__=='__main__':aggregate()
