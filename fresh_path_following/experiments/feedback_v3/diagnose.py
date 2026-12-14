"""Additional descriptive checks on the remaining failures and learning signals."""
from aggregate import *
def main():
    a=[];features=[];cs=table('cases')
    for c,(routes,seeds) in GROUPS.items():
        for r in routes:
            for s in seeds:
                for mode in ['hull','joint','progress']:
                    j=dict(cohort=c,route=r,scene=f'r{r}_shock',seed=s,mode=mode)
                    d,res=load(HERE/folder(j));z=lookup(d)
                    t=d['trace'];times=z['t'];v=z['v'];cmd=z['command'];pos=z['station']
                    ref=d['additional'][:,1] if 'additional' in d else np.full(len(t),2)
                    if c=='holdout' and mode=='hull':
                        for b in [10,20,30,40,60]:
                            n=b*5
                            features.append(dict(route=r,seed=s,snap_s=b,samples=n,first_turn_s=times[np.flatnonzero(pos>=d['gates'][0,0])[0]],load_s=res['change_s'][0],std_command_m_s=cmd[:n].std(),curving_samples=int((abs(z['kMeas'][:n])>.001).sum()),speed_std=v[:n].std()))
                    for i,(start,entry,end,stop) in enumerate(d['gates'],1):
                        ix=np.flatnonzero((pos>=entry)&(pos<end))
                        if len(ix)==0:continue
                        sat=ix[np.abs(cmd[ix])>=1.05-1e-9]
                        both=sat[(np.abs(z['uBase'][sat])>1.05-1e-9)&(np.abs(z['uRL'][sat])>1.05-1e-9)]
                        slow=ix[ref[ix]<2]
                        def first(q):return times[q[0]] if len(q) else np.nan
                        a.append(dict(**j,turn=i,points=len(ix),arc_cm=rms(100*z['ey'][ix]),arc_min_cm=100*z['ey'][ix].min(),arc_max_cm=100*z['ey'][ix].max(),sat=len(sat),both=len(both),slow=len(slow),first_sat_s=first(sat),first_slow_s=first(slow),lead_s=first(sat)-first(slow),min_v=v[ix].min(),max_v=v[ix].max(),peak_rate=np.max(abs(z['yaw'][ix]))))
    y=save('arc_diagnostics',a);u=save('excitation',features)
    print(u.groupby('snap_s')[['std_command_m_s','curving_samples']].mean().round(3))
    keep=y.query('cohort=="holdout" and mode=="joint" and ((turn==6 and route==318263) or (turn==5 and route==402107))')
    print(keep.groupby('route')[['points','sat','both','slow']].sum())
    a=table('snap_turn2').pivot(index=['route','seed'],columns='budget_s',values='arc_RMS_cm')
    print('median',a.median().round(2).to_dict())
    # Exact common completion for the requested baselines.
    methods=['fixed','mhe','half','online','joint_10','joint_60','joint','hull','jointNV']
    comps=[]
    for name,x in cs[cs['mode'].isin(methods)].groupby('cohort'):
        ids=x.groupby(['route','seed']).complete.sum().reset_index()
        ids=ids[ids.complete==len(methods)][['route','seed']]
        m=x.merge(ids,on=['route','seed'])
        for mode,s in m.groupby('mode'):
            comps.append(dict(cohort=name,mode=mode,n=len(s),rms=s.whole_RMS_cm.mean(),max_cm=s.whole_peak_cm.max(),joint=s.joint.sum(),retained=s.retained.sum(),duration_s=s.duration_s.mean()))
    g=save('common_completion',comps);print(g[g.cohort=='holdout'].round(3).to_string(index=False))
if __name__=='__main__':main()
