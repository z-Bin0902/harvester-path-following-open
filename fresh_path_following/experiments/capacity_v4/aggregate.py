"""Paired estimates, robustness by route and seed, and operational cost."""
from common import *
KEY=['cohort','route','seed']
def describe(x):
    w=x[x.complete==1]
    return dict(n=len(x),complete=int(x.complete.sum()),rms_cm=w.whole_RMS_cm.mean(),arc_cm=w.arc_RMS_cm.mean(),late_cm=w.late_cm.mean(),
                peak_cm=x.whole_peak_cm.max(),exit_cm=w.exit_RMS_cm.mean(),duration_s=w.duration_s.mean(),avg_v=w.avg_speed.mean(),
                planned=6*len(x),observed=x.observed_windows.sum(),retained=x.retained.sum(),joint=x.joint.sum(),all6=x.all_turns.sum(),
                first_turn=x.first_turn.sum(),ever=x.any_turn.sum(),first_s=x.first_joint_s.dropna().median(),
                first_min=x.first_joint_steps.min(),first_max=x.first_joint_steps.max(),first_steps=x.first_joint_steps.dropna().median(),
                first_models=x.first_joint_model.dropna().median(),first_values=x.first_joint_value.dropna().median(),
                load_rms=x.load_rms.mean(),load_band=x.load_band.sum(),unload_rms=x.unload_rms.mean(),unload_band=x.unload_band.sum(),
                saturation_ticks=x.sat.sum(),max_i_ticks=x.integral_max.sum(),mean_abs_du=w.mean_abs_du.mean(),p99_ms=x.p99_ms.max(),
                max_ms=x.max_ms.max(),ticks=x.ticks.sum(),over200=x.over200.sum(),fail=x.solve_fail.sum(),
                ds_body=x.ds_body_cm.mean(),ds_project=x.ds_project_cm.mean(),de_body=x.de_body_cm.mean(),de_project=x.de_project_cm.mean())
def aggregate():
    c=tab('cases');t=tab('turns');e=tab('events')
    assert not c.duplicated(KEY+['mode']).any()
    for keys,name in [(['cohort','mode'],'groups'),(['cohort','mode','route'],'routes'),(['cohort','mode','seed'],'seeds')]:
        a=save(name,[dict(**dict(zip(keys,k)),**describe(g)) for k,g in c.groupby(keys)])
        if name=='groups':print(a[a.cohort=='test'].iloc[:,:18].round(3).to_string(index=False))
    save('event_groups',e.groupby(['cohort','mode','event']).agg(n=('seed','size'),observed=('window_complete','sum'),rms=('rms_cm','mean'),
        max_cm=('peak_cm','max'),retained=('retained','sum'),mean_station=('station_m','mean')).reset_index())
    q=t[(t.cohort=='dev')&(((t.route==318263)&(t.turn==6))|((t.route.isin([226381,267193,402107]))&(t.turn==5)))]
    save('difficult_turns',q.groupby(['mode','route','turn']).agg(n=('seed','size'),arc_cm=('arc_RMS_cm','mean'),peak_cm=('turn_peak_cm','max'),
        retained=('retained','sum'),joint=('joint','sum'),limit=('limit_ticks','sum'),both=('both_ticks','sum'),max_i=('integral_max_ticks','sum'),
        min_v=('min_v','min'),peak_mid=('peak_mid','max')).reset_index())
    measures=['whole_RMS_cm','whole_peak_cm','late_cm','arc_RMS_cm','duration_s','load_rms','unload_rms','mean_abs_du']
    pairs=[];diffs=[];shared=[]
    for cohort,x in c.groupby('cohort'):
        arms=sorted(set(x['mode']))
        combos=[('gservo',right) for right in arms if right!='gservo']+[('gmirror','joint'),('servo','joint'),('gcoord','coord'),('gcap','cap'),('gservo_v60','gservo_60'),('gservo_r60','gservo_60')]
        for left,right in combos:
            if left not in arms or right not in arms:continue
            def part(m):return x[x['mode']==m][KEY+['complete','joint','retained']+measures]
            p=part(left).merge(part(right),on=KEY,suffixes=('_left','_right'),validate='one_to_one')
            p['left']=left;p['right']=right;p['common']=p.complete_left*p.complete_right
            for metric in measures:p['delta_'+metric]=np.where(p.common==1,p[metric+'_left']-p[metric+'_right'],np.nan)
            pairs.append(p)
            common=p[p.common==1];byroute=common.groupby('route').delta_whole_RMS_cm.mean()
            byseed=common.groupby('seed').delta_whole_RMS_cm.mean();d=common.delta_whole_RMS_cm
            loo=[byroute.drop(r).mean() for r in byroute.index] if len(byroute)>1 else [np.nan]
            diffs.append(dict(cohort=cohort,left=left,right=right,n=len(p),common=len(common),
               rms_left=common.whole_RMS_cm_left.mean(),rms_right=common.whole_RMS_cm_right.mean(),delta_cm=d.mean(),
               median_delta=d.median(),wins=(d<0).sum(),routes_better=(byroute<0).sum(),routes_compared=len(byroute),
               seeds_better=(byseed<0).sum(),seeds_compared=len(byseed),min_loo=min(loo),max_loo=max(loo),
               peak_wins=(common.delta_whole_peak_cm<0).sum(),joint_delta=(p.joint_left-p.joint_right).sum(),
               retained_delta=(p.retained_left-p.retained_right).sum(),time_delta_s=common.delta_duration_s.mean(),
               time_pct=100*common.delta_duration_s.mean()/common.duration_s_right.mean(),late_delta=common.delta_late_cm.mean(),
               late_wins=(common.delta_late_cm<0).sum()))
        if cohort=='test':
            for name,methods in [('baselines',['fixed','mhe','online','half','joint','gservo','gservo_10','gservo_60']),
                               ('mechanism',['joint','gmirror','servo','gservo']),
                               ('learning',['gservo','gservo_60','gservo_10','gservo_nv','gservo_r60','gservo_v60'])]:
                subset=x[x['mode'].isin(methods)]
                ids=subset.groupby(KEY).complete.sum().reset_index()
                allok=subset.merge(ids.loc[ids.complete==len(methods),KEY],on=KEY)
                for m,w in allok.groupby('mode'):shared.append(dict(set=name,mode=m,**describe(w)))
    save('pairs',pd.concat(pairs,ignore_index=True));save('comparisons',diffs)
    if shared:save('common_completion',shared)
if __name__=='__main__':aggregate()
