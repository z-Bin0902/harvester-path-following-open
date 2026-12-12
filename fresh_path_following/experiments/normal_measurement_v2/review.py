"""Descriptive follow-up. Endpoints/arms are fixed by protocol.md. No tuning."""
from score import *
def get(k):return pd.read_csv(S/(k+'.csv'))
def details():
    pairs=get('paired_cases');turns=get('turns');ev=get('withdrawals');sh=get('shocks');cases=get('cases')
    pair_results=[];subgroups=[];conditions=[];eff=[];fifth=[];examples=[];breaks=[]
    for co in COHORTS:
        for comp,y in pairs[pairs.cohort==co].groupby('other',sort=False):
            for dim in ['all','route','seed']:
                for val,a in ([('all',y)] if dim=='all' else y.groupby(dim)):
                    b=a[a.both_complete==1];delta=b.online_minus_other_whole_RMS_cm
                    pair_results.append(dict(cohort=co,other=comp,by=dim,group=val,planned=len(a),both_complete=len(b),
                      online_lower=int((delta< -1e-9).sum()),tied=int((abs(delta)<=1e-9).sum()),online_higher=int((delta>1e-9).sum()),
                      mean_delta_cm=delta.mean(),median_delta_cm=delta.median(),mean_arc_delta_cm=b.online_minus_other_arc_RMS_cm.mean(),
                      retained_delta_all=a.online_minus_other_retained.sum(),joint_delta_all=a.online_minus_other_joint.sum()))
        for name,y in sh[sh.cohort==co].groupby(['mode','event'],sort=False):
            h=dict(cohort=co,mode=name[0],event=name[1],planned=len(y),complete=y.window_complete.sum(),recovered=y.retained.sum(),full_band=y.full_band.sum())
            for m in ['entry_s','entry_steps','confirm_s','confirm_steps','model_to_entry','value_to_entry','model_to_confirm','value_to_confirm']:h['median_'+m]=y[m].median() if h['recovered'] else np.nan
            for m in ['actual_RMS_cm','cancel_RMS_cm','delta_RMS_cm']:h['mean_'+m]=y[m].mean()
            h.update(cancel_recovered=y.cancel_retained.sum(min_count=1),peak_cm=y.actual_peak_cm.max(),
                     max_XY_change_cm=y.max_XY_change_cm.max(),max_ey_change_cm=y.max_ey_change_cm.max())
            conditions.append(h)
        q=ev[ev.cohort==co]
        for kind,f in [('harm',q.harm==1),('help',q.help==1),('small',q.small==1),('all',q.harm>=0)]:
            sub=q[f]
            subgroups.append(dict(cohort=co,outcome=kind,n=len(sub),flags=sub.marked.sum(),meas_abs_median_cm=abs(sub.measured_cm).median(),
              gap1_abs_median_m_s=abs(sub.gap1_m_s).median(),cmd_change_abs_median_m_s=abs(sub.issued_diff_m_s).median(),
              actual_drop_from_previous=(sub.alpha_now<sub.alpha_prev-1e-10).sum(),same_cmd=(abs(sub.issued_diff_m_s)<=1e-9).sum(),
              first_second_delta_cm=sub.first_second_delta_cm.mean(),later_delta_cm=sub.later_delta_cm.mean(),now_mean_RMS_cm=sub.now_RMS_cm.mean(),
              hold_mean_RMS_cm=sub.hold_RMS_cm.mean(),now_mean_peak_cm=sub.now_peak_cm.mean(),hold_mean_peak_cm=sub.hold_peak_cm.mean(),mean_delta_cm=sub.delta_cm.mean()))
        ss=q.groupby(['route','seed','turn'])[['harm','help']].sum().query('harm>0 and help>0')
        r,s,h=ss.index[0];pick=q[(q.route==r)&(q.seed==s)&(q.turn==h)]
        for field in ['help','harm']:examples.append(pick[pick[field]==1].iloc[0].to_dict())
    for j in jobs():
        d=loadmat(folder(j)/'trajectory.mat',simplify_cells=True);z=lookup(d);g=d['gates'];t=z['t'];s=z['station'];cmd=z['command'];e=100*z['ey']
        for i,(l,b,c,r) in enumerate(g,1):
            arc=(s>=b)&(s<c);sat=arc&(abs(cmd)>=1.05-1e-10);same=arc&(abs(z['uBase']-z['uRL'])<=1e-9)
            if not np.any(arc):continue
            peakid=np.argmax(abs(e)*arc);hs=np.flatnonzero(sat)
            ef=dict(j,turn=i,arc_points=int(arc.sum()),complete_arc=int(max(s)>=c),arc_RMS_cm=rms(e[arc]),peak_cm=peak(e[arc]),
              peak_signed_cm=e[peakid],peak_s=t[peakid],peak_v_m_s=z['v'][peakid],sat_points=int(sat.sum()),same_points=int(same.sum()),
              both_at_limit=int(sum(sat&same)),sat_start_s=t[hs[0]] if len(hs) else np.nan,sat_last_s=t[hs[-1]] if len(hs) else np.nan,
              min_mu_L=min(d['fieldLog'][arc,0]),min_mu_R=min(d['fieldLog'][arc,1]),v_min_m_s=min(z['v'][arc]),
              v_max_m_s=max(z['v'][arc]),max_abs_k_per_m=peak(z['kMeas'][arc]))
            eff.append(ef)
            if j['cohort']=='new' and i==5:fifth.append(ef)
        if j['mode']=='online':
            for event,ts in zip(['load','unload'],d['result']['change_s']):
                p=int(round(5*float(ts)));u=first(np.convolve((abs(e[p:])<=5+1e-11).astype(int),np.ones(6),'valid')==6,len(t))+5
                steps=u if p+u<len(t) else np.nan
                breaks.append(dict(j,event=event,first_confirm_s=steps/5,first_confirm_steps=steps,
                    model_updates=z['modelUpdates'][p+u]-z['modelUpdates'][p] if p+u<len(t) else np.nan,
                    value_updates=z['valueUpdates'][p+u]-z['valueUpdates'][p] if p+u<len(t) else np.nan,
                    in_final_second=int(np.isfinite(bandwindow(e[p:p+31])))))
    export('pair_groups',pair_results);export('shock_groups',conditions);export('withdrawal_outcomes',subgroups);export('examples',examples)
    export('arc_dynamics',eff);ff=export('fifth_turn',fifth);export('first_dwell_after_shock',breaks)
    assert len(ff)==96
    v=ff[ff.route.isin([226381,267193])]
    assert len(v)==48 and (v.arc_RMS_cm>11.5).all()
    test=v[v['mode']=='online']
    print(test[['route','seed','arc_points','sat_points','same_points','both_at_limit','min_mu_R','v_min_m_s','v_max_m_s','peak_signed_cm','sat_last_s','peak_s']].round(4).to_string(index=False))
    print(test[['arc_points','sat_points','same_points','both_at_limit']].sum())
    print(pd.DataFrame(breaks).groupby(['cohort','event'])[['first_confirm_s','first_confirm_steps','model_updates','value_updates']].median())
    idx=get('cases').query('route==267193 and seed==95383 and mode=="guard3"').iloc[0]
    assert idx.guard_starts==1
    j=next(j for j in jobs() if j['route']==267193 and j['seed']==95383 and j['mode']=='online')
    x=loadmat(folder(j)/'trajectory.mat',simplify_cells=True)
    y=loadmat(folder(dict(j,mode='guard3'))/'trajectory.mat',simplify_cells=True)
    t0=first(lookup(y)['guardStart']>0,len(y['trace']));eq(t0/5,212.6)
    b=x['retreatForks'];b=b[abs(b[:,0]-t0/5)<1e-7]
    eq(b[:,[5,7,8,9,10,11,12]],y['trace'][t0:t0+17][:,[2,14,4,5,1,15,16]])
    print('Verified the single override and exact 17-row match to the hold branch in 267193/95383.')
if __name__=='__main__':details()
