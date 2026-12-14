"""Equal-run summaries plus common-completion and same-seed differences."""
from evaluate import *
def table(name):return pd.read_csv(S/(name+'.csv'))
def median(x):return x.median() if x.notna().any() else np.nan
def summary(g):
    t=g[g.complete==1];plan=6*len(g)
    return dict(n=len(g),complete=int(len(t)),windows=g.observed_windows.sum(),planned=plan,joint=g.joint.sum(),retained=g.retained.sum(),all6=g.all_turns.sum(),
       first_turn=g.first_turn.sum(),ever=g.any_turn.sum(),relapsed=g.recurrence.sum(),
       rms_cm=t.whole_RMS_cm.mean(),arc_cm=t.arc_RMS_cm.mean(),max_cm=g.whole_peak_cm.max(),
       first_peak_cm=t.peak1_cm.mean(),mean_turn_peak_cm=t.turn_peak_cm.mean(),exit_cm=t.exit_RMS_cm.mean(),
       late_cm=t.late_cm.mean(),late_joint=g.late_joint.sum(),duration_s=t.duration_s.mean(),
       mean_v=t.mean_v.mean(),mean_abs_du=t.mean_abs_du.mean(),target_below_1_99=g.slow_ticks.sum(),
       first_s=median(g.first_joint_s),first_steps_min=g.first_joint_steps.min(),first_steps_max=g.first_joint_steps.max(),
       first_steps_median=median(g.first_joint_steps),first_model=median(g.first_joint_model),first_value=median(g.first_joint_value),
       ticks=g.ticks.sum(),max_p99_ms=g.p99_ms.max(),max_ms=g.max_ms.max(),over200=g.ticks_over_200ms.sum(),solver_fail=g.solver_fail.sum())
def analyze():
    c=table('cases');ts=table('turns');e=table('events');data=c[c.batch!='snapshots'].copy()
    groups=save('groups',[dict(cohort=k,mode=m,**summary(g)) for (k,m),g in data.groupby(['cohort','mode'])])
    save('routes',[dict(cohort=k,mode=m,route=r,**summary(g)) for (k,m,r),g in data.groupby(['cohort','mode','route'])])
    save('seeds',[dict(cohort=k,mode=m,seed=s,**summary(g)) for (k,m,s),g in data.groupby(['cohort','mode','seed'])])
    pairs=[('hull',m) for m in ['online','half','mhe','fixed','common','fork','grid','hull_10','hull_60','novalue','delay','select']]
    pairs+=[('joint',m) for m in ['online','half','mhe','fixed','hull','progress','slow','match','hull_anti','jointNV','joint_10','joint_60','select']]
    pairs+=[('loop','plan'),('wide','loop'),('lq','loop'),('free','wide'),('fork','shared'),('hull_anti','hull'),('hull_anti','online_anti'),('hull_anti','half_anti')]
    fields=['whole_RMS_cm','whole_peak_cm','arc_RMS_cm','peak1_cm','late_cm','joint','retained','duration_s','mean_abs_du','arc5_cm']
    a=[]
    for left,right in pairs:
        def which(m):return data[data['mode']==m][KEY+['complete']+fields]
        h=which(left).merge(which(right),on=KEY,validate='one_to_one',suffixes=('_left','_right'))
        h['left']=left;h['right']=right;h['common']=h.complete_left*h.complete_right
        for name in fields:h['delta_'+name]=np.where(h.common,h[name+'_left']-h[name+'_right'],np.nan)
        a.append(h)
    allpairs=save('pairs',pd.concat(a,ignore_index=True))
    q=[]
    for (k,l,r),g in allpairs.groupby(['cohort','left','right']):
        h=g[g.common==1];d=h.delta_whole_RMS_cm
        q.append(dict(cohort=k,left=l,right=r,n=len(g),common=len(h),finish_left=g.complete_left.sum(),finish_right=g.complete_right.sum(),
            rms_left=h.whole_RMS_cm_left.mean(),rms_right=h.whole_RMS_cm_right.mean(),delta_cm=d.mean(),improved=(d<0).sum(),
            routes_better=(h.groupby('route').delta_whole_RMS_cm.mean()<0).sum(),routes_compared=h.route.nunique(),
            seeds_better=(h.groupby('seed').delta_whole_RMS_cm.mean()<0).sum(),seeds_compared=h.seed.nunique(),
            peak_better=(h.delta_whole_peak_cm<0).sum(),duration_diff=h.delta_duration_s.mean(),
            late_cm_left=h.late_cm_left.mean(),late_cm_right=h.late_cm_right.mean(),late_better=(h.delta_late_cm<0).sum(),
            joint_diff=(g.joint_left-g.joint_right).sum()))
    save('comparisons',q)
    hard=ts[(ts.route.isin([226381,267193]))&(ts.turn==5)]
    save('hard_fifth',hard)
    save('fifth_groups',hard.groupby('mode').agg(n=('turn','size'),observed=('turn_completed','sum'),arc_cm=('arc_RMS_cm','mean'),peak_cm=('turn_peak_cm','mean'),exit_cm=('exit_RMS_cm','mean'),joint=('joint','sum'),retained=('retained','sum'),limit_ticks=('limit_ticks','sum'),slow=('slow_ticks','sum')).reset_index())
    save('event_groups',e[e.batch!='snapshots'].groupby(['cohort','mode','event']).agg(n=('seed','size'),windows=('window_complete','sum'),retained=('retained','sum'),first6_cm=('RMS_cm','mean'),peak_cm=('peak_cm','max'),station_m=('station_m','mean')).reset_index())
    snap=ts[(ts.batch=='snapshots')&(ts.turn==2)].copy()
    if len(snap):
        snap['budget_s']=snap['mode'].str[4:].astype(int);snap['samples']=snap.budget_s*5
        snap['responses']=snap['samples']//10;snap['value_updates']=snap.responses-3
        assert len(snap)==60
        save('snap_turn2',snap)
        save('snap_groups',snap.groupby(['budget_s','samples','responses','value_updates']).agg(n=('route','size'),observed=('turn_completed','sum'),arc_cm=('arc_RMS_cm','mean'),max_cm=('turn_peak_cm','max'),turn_cm=('turn_RMS_cm','mean'),exit_cm=('exit_RMS_cm','mean'),joint=('joint','sum'),retained=('retained','sum')).reset_index())
    print(groups[groups['mode'].isin(['online','half','hull','joint','progress','match','joint_10','joint_60','common'])][['cohort','mode','complete','joint','retained','rms_cm','arc_cm','max_cm','duration_s','max_p99_ms']].round(3).to_string(index=False))
if __name__=='__main__':analyze()
