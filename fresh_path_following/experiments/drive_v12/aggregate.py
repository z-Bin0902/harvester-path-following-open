from common12 import *
def aggregate():
    x=table('cases')
    c=table('exam')
    keep=x.pivot(index=ID,columns='mode',values='complete')
    eligible=keep.index[keep[main].min(1)==1]
    common=x.set_index(ID).loc[eligible].reset_index()
    write('common',common)
    rows=[];metrics=[]
    for m in allm:
        a=x[x['mode']==m];j=common[common['mode']==m]
        rows.append(dict(mode=m,controller=labels[m],done=a.complete.sum(),starts=len(a),common=len(j),cm=j.whole_cm.mean(),
             peak=j.whole_peak_cm.mean(),common_s=j.full_s.mean(),full_cm=a.whole_cm.mean(),full_s=a.full_s.mean(),
             planned=a.planned.sum(),retained=a.retained.sum(),passed=a.passed.sum(),windows=a.windows.sum(),
             valid=a.at_20s.sum(),stable=a.stable.sum(),ms=a.ms.mean(),p99=a.ms99.mean(),over=a.over200.sum(),late=a.after21.sum(),
             qp_failed=a.failed_qp.sum(),ticks=a.ticks.sum(),first_band=a.first_band_s.median(),vmin=a.vmin.min(),vmax=a.vmax.max(),vmean=a.vmean.mean(),vstd=a.vstd.mean()))
        for co,d in a.groupby('cohort'):
            r=dict(mode=m,controller=labels[m],cohort=co,done=d.complete.sum(),n=len(d),valid=d.at_20s.sum(),stable=d.stable.sum(),
                        planned=d.planned.sum(),retained=d.retained.sum(),passed=d.passed.sum(),over=d.over200.sum())
            for col in ['whole_cm','turn','straight','out','whole_peak_cm','full_s','early_cm','steady_cm','steady_peak_cm','distance_cm','t3_out_cm','t3_out_slew','t19_out_cm','t20_out_cm','t19_out_slew','t20_out_slew','mean_adjust','peak_adjust','target','vmin','vmax','vmean','vstd','start_s']:
                r[col]=d[col].mean()
            metrics.append(r)
    a=write('performance',rows);write('cohorts',metrics)
    print(a[['mode','done','common','cm','peak','full_cm','full_s','retained','stable','ms','over','late','qp_failed']].round(4).to_string(index=False))
    pairs=[];effects=[]
    fields=['whole_cm','whole_peak_cm','turn','out','full_s','t3_out_cm','t19_out_cm','t20_out_cm','early_cm','steady_cm','distance_cm','t3_out_slew','vmean','t3_out_v']
    for active,ref in [('linked',m) for m in allm if m!='linked']+[('rl','rlhold'),('split','separate'),('meanrisk','separate'),('meanrisk','split')]:
        post=x[x['mode']==active].set_index(ID)
        pre=x[x['mode']==ref].set_index(ID).loc[post.index]
        M=(post.complete==1)&(pre.complete==1)
        p=post[fields]-pre[fields];p.loc[~M,:]=np.nan
        p['both_bends']=((p.t19_out_cm<0)&(p.t20_out_cm<0)).where(p.t19_out_cm.notna())
        p['time_pct']=100*p.full_s/pre.full_s
        p['active']=active;p['reference']=ref;p['common']=M.astype(int)
        p['stable_gain']=post.stable-pre.stable;p['retained_gain']=post.retained-pre.retained
        for a in [p.reset_index()]:pairs.append(a)
        for subset in [ID[0],'scene','seed',None]:
            by=p.groupby(subset) if subset else [('all',p)]
            for label,t in by:
                z=dict(active=active,reference=ref,by=subset or 'all',level=label,starts=len(t),common=t.common.sum(),
                       retain_gain=t.retained_gain.sum(),stable_gain=t.stable_gain.sum(),both=t.both_bends.sum(),long_n=t.both_bends.count())
                for key in fields+['time_pct']:
                    z[key]=t[key].mean();z[key+'_wins']=(t[key]<-1e-10).sum();z[key+'_n']=t[key].count()
                effects.append(z)
    write('paired',pd.concat(pairs,ignore_index=True));write('effects',effects)
    exam=[]
    for (m,co),g in c.groupby(['mode','cohort']):
        exam.append(dict(mode=m,cohort=co,n=len(g),valid=g.valid.sum(),confirmed=g.confirmed.sum(),median_s=g.sec.median() if g.confirmed.any() else np.nan,
            median_steps=g.steps.median() if g.confirmed.any() else np.nan,stable=g.stable.sum(),at0=g.at0.mean(),at6=g.at6.mean(),at20=g.at20.mean(),avg=g.mean620.mean()))
    write('prediction_summary',exam)
    for k in ('dev','risk','repeat'):
        d=table(k+'_cases')
        for col in ['t19_out_cm','t20_out_cm']:
            if col not in d:d[col]=np.nan
        g=d.groupby(['cohort','mode']).agg({'complete':'sum','stable':'sum','whole_cm':'mean','full_s':'mean','steady_cm':'mean','t3_out_cm':'mean','early_cm':'mean','t19_out_cm':'mean','t20_out_cm':'mean'}).reset_index()
        write(k+'_performance',g)
if __name__=='__main__':aggregate()
