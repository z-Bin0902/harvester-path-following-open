"""Independent offline truth scoring. No policy/plant code is imported."""
import sys
from study import HERE, Path, jobs, folder, MODES, COHORTS, sha, json, verify
import numpy as np, pandas as pd
from scipy.io import loadmat
if not __debug__: raise RuntimeError('Run without -O to enable verification')
S=HERE/'summary'
def export(name,data):
    df=pd.DataFrame(data)
    df.to_csv(S/(name+'.csv'),index=False,encoding='utf-8-sig',float_format='%.12g')
    return df
def rms(e):return np.sqrt(np.mean(e**2)) if len(e) else np.nan
def peak(e):return np.max(abs(e)) if len(e) else np.nan
def nums(e,prefix):
    return {prefix+'_RMS_cm':rms(e),prefix+'_peak_cm':peak(e)}
def first(mask,invalid):
    a=np.flatnonzero(mask)
    return int(a[0]) if len(a) else invalid
def eq(x,y,tol=1e-11):
    np.testing.assert_allclose(x,y,atol=tol,rtol=0,equal_nan=False)
def bandwindow(e):
    # e in cm. Retention is tested over 6 samples (5 intervals) at the end of 31.
    if len(e)!=31 or np.any(abs(e[-6:])>5+1e-11):return np.nan
    return int(np.max(np.flatnonzero(abs(e)>5+1e-11),initial=-1)+1)
def signal(au,i,pk,prop):
    gaps=au[i,-26:-23]-au[i,-13:-10]
    gap=(min(pk,au[i,13]+.15)-prop)*gaps[0]
    return (int(abs(gap)>1e-9 and gaps[0]*np.mean(gaps)<0),gaps[0],np.mean(gaps),gap)
def lookup(d):return dict(zip(d['names'],d['trace'].T))
def metrics(k,d,r):
    z=lookup(d); t=z['t'];s=z['station'];e=100*z['ey'];n=len(t)
    full={p:np.zeros(n,dtype=bool) for p in ('arc','turn','exit')}; turns=[]
    at0=first(np.convolve((abs(e)<=5+1e-11).astype(int),np.ones(6),'valid')==6,n)+5
    def stamp(i,prefix,start=0):
        return {prefix+'_'+key:(float(q[i]-q[start]) if i<n else np.nan)
                for key,q in zip(('s','steps','model','value'),(t,z['transitions'],z['modelUpdates'],z['valueUpdates']))}
    for h,(a,b,c,f) in enumerate(d['gates'],1):
        turn=(s>=a)&(s<f);arc=(s>=b)&(s<c);j=first(s>=f-1e-10,n);ex=e[j:j+31];entry=bandwindow(ex)
        full['turn']|=turn;full['arc']|=arc;full['exit'][j:j+31]=True
        retained=int(np.isfinite(entry));good=int(retained and rms(e[arc])<=11.5)
        turns.append(dict(k,turn=h,turn_entry_m=a,arc_entry_m=b,arc_exit_m=c,turn_exit_m=f,arc_points=sum(arc),
              **nums(e[turn],'turn'),**nums(e[arc],'arc'),**nums(ex,'exit'),turn_completed=int(j<n),
              exit_s=t[j] if j<n else np.nan,window_complete=int(len(ex)==31),retained=retained,
              return_s=entry/5,return_steps=entry,joint=good,**stamp(j+30,'verified')))
    passed=[q for q in turns if q['joint']]
    i=round(passed[0]['verified_steps']) if passed else n
    res=dict(k,complete=int(r['complete']),stop=r['stop'],ticks=n,duration_s=t[-1],planned_exits=len(turns),
      observed_turns=sum(q['turn_completed'] for q in turns),observed_windows=sum(q['window_complete'] for q in turns),
      retained=sum(q['retained'] for q in turns),joint=len(passed),first_turn=turns[0]['joint'],
      any_turn=int(i<n),all_turns=int(len(passed)==6),first_success_turn=passed[0]['turn'] if passed else np.nan,
      **stamp(at0,'first_band'),**stamp(i,'first_joint'),**nums(e,'whole'),initial_ey_cm=e[0],
      model_updates=z['modelUpdates'][-1],value_updates=z['valueUpdates'][-1],mean_alpha=z['alpha'].mean(),
      lost_fix=int(sum(1-z['fix'])),guard_starts=int(sum(z.get('guardStart',[]))))
    for p,mask in full.items():res.update(nums(e[mask],p))
    return res,turns
def shocks(k,d,r):
    z=lookup(d);s=z['station'];e=100*z['ey'];t=z['t'];n=len(s);g=d['gates']
    steps=[];curves=[];stages=[]
    change=[round(5*float(ts)) for ts in r['change_s']]
    for phase,l,h in zip(['before','loaded','after'],[0,*change],[*change,n]):
        stages.append(dict(k,phase=phase,points=len(e[l:h]),**nums(e[l:h],'phase')))
    for h,i in enumerate(change):
        event=['load','unload'][h];ex=e[i:i+31];p=bandwindow(ex);s0=s[i] if i<n else np.nan
        arc=np.flatnonzero((s0>=g[:,1])&(s0<g[:,2]));arcno=int(arc[0]+1) if len(arc) else 0
        frac=(s0-g[arcno-1,1])/(g[arcno-1,2]-g[arcno-1,1]) if arcno else np.nan
        q=dict(k,event=event,start_s=i/5,station_m=s0,arc=arcno,arc_fraction=frac,window_complete=int(len(ex)==31),
            initial_cm=ex[0] if len(ex) else np.nan,**nums(ex,'actual'),retained=int(np.isfinite(p)),entry_s=p/5,entry_steps=p,
            full_band=int(p==0),confirm_s=p/5+1,confirm_steps=p+5)
        for var,key in [('modelUpdates','model'),('valueUpdates','value')]:
            for m,offs in [('at_change',0),('to_entry',p),('to_confirm',p+5),('in_6s',30)]:
                q[key+'_'+m]=z[var][i+offs]-(z[var][i] if m!='at_change' else 0) if i+offs<n else np.nan
        if k['mode']=='online':
            a=d['forks'];a=a[abs(a[:,0]-i/5)<1e-7];sl=slice(i,i+31)
            assert len(a)==len(ex)==31
            eq(a[:,1],t[sl]);eq(a[0,[3,4,5,7,8,9]],np.array([z[b][i] for b in ['station','ey','command','x','y','alpha']]))
            eq(a[:,6],z['loadKg'][i-1])
            pos_diff=100*np.hypot(a[:,7]-z['x'][sl],a[:,8]-z['y'][sl])
            ey0=100*a[:,4];q.update(**nums(ey0,'cancel'),cancel_retained=int(np.isfinite(bandwindow(ey0))),
                delta_RMS_cm=rms(ex)-rms(ey0),max_ey_change_cm=peak(ex-ey0),max_XY_change_cm=max(pos_diff))
            for j in range(31):
                curves.append(dict(k,event=event,start_s=i/5,dt_s=j/5,actual_cm=ex[j],cancel_cm=ey0[j],actual_x_m=z['x'][i+j],actual_y_m=z['y'][i+j],
                    cancel_x_m=a[j,7],cancel_y_m=a[j,8],actual_alpha=z['alpha'][i+j],cancel_alpha=a[j,9]))
        steps.append(q)
    return steps,curves,stages
def withdrawals(k,d):
    z=lookup(d);s=z['station'];e=100*z['ey'];alpha=z['alpha'];t=z['t'];au=d['audit'];g=d['gates']
    a=d['retreatForks'].reshape(-1,13);rows=[];curves=[];last=-100;starts=[]
    for i in range(5,len(t)):
        if i-last<=16:continue
        pk=max(alpha[i-5:i])
        if pk<.5 or pk-alpha[i]<.25-1e-9:continue
        idx=np.flatnonzero(np.all((s[i-5:i+1,None]>=g[:,1])&(s[i-5:i+1,None]<g[:,2]),axis=0))
        if len(idx):starts.append((i,pk,int(idx[0]+1)));last=i
    eq(np.unique(a[:,0]),[i/5 for i,_,_ in starts])
    for i,pk,turn in starts:
        b=a[abs(a[:,0]-i/5)<1e-7];sl=slice(i,i+17)
        assert len(b)==17
        eq(b[:,1],t[sl]);eq(b[:,2],turn);eq(b[:,3],pk)
        eq(e[sl],100*b[:,4]);eq(alpha[sl],b[:,6]);eq(b[0,[5,8,9,10,12]],np.array([z[h][i] for h in ['ey','x','y','station','actual']]))
        eq(b[:5,7],np.minimum(pk,alpha[i-1]+.15*np.arange(1,6)))
        flag,g1,avg,gap=signal(au,i,pk,alpha[i]);eq(g1,z['uBase'][i]-z['uRL'][i]);eq(gap,z['command'][i]-b[0,11])
        now=100*b[:,4];hold=100*b[:,5];delta=rms(now)-rms(hold)
        info=dict(k,turn=turn,start_s=i/5)
        rows.append(dict(info,alpha_peak=pk,alpha_prev=alpha[i-1],alpha_now=alpha[i],alpha_hold=b[0,7],
            measured_cm=100*z['measEy'][i],heading_rad=z['measHeading'][i],yaw_rad_s=z['yawMeas'][i],speed_m_s=z['vMeas'][i],
            gap1_m_s=g1,gap3mean_m_s=avg,issued_diff_m_s=gap,marked=flag,**nums(now,'now'),**nums(hold,'hold'),
            delta_cm=delta,harm=int(delta>1),help=int(delta< -1),small=int(abs(delta)<=1),
            first_second_delta_cm=rms(now[:6])-rms(hold[:6]),later_delta_cm=rms(now[6:])-rms(hold[6:])))
        for j in range(17):
            curves.append(dict(info,dt_s=j/5,now_cm=now[j],hold_cm=hold[j],now_alpha=b[j,6],hold_alpha=b[j,7],
              now_x_m=z['x'][i+j],now_y_m=z['y'][i+j],hold_x_m=b[j,8],hold_y_m=b[j,9],now_s_m=s[i+j],hold_s_m=b[j,10],
              now_cmd_m_s=z['command'][i+j],hold_cmd_m_s=b[j,11],now_actual_m_s=z['actual'][i+j],hold_actual_m_s=b[j,12]))
    return rows,curves

def audit(k,d,r,base):
    z=lookup(d);au=d['audit'];A=dict(zip(d['auditNames'],au.T));P=d['paramsLog'];n=len(z['t']);m=k['mode']
    assert (r['ticks']==n and r['plannedTurns']==6 and not r['bad_nav'] and not r['probe'] and all(r[h]==v for h,v in k.items()))
    steps=np.arange(n);load,unload=np.rint(5*np.array(r['change_s'])).astype(int);B=dict(freeze10=50,freezeLoad=load,freezeUnload=unload).get(m,n)
    assert d['veh']==base['veh']
    for f in ['gates','reference']:eq(d[f],base[f],0)
    eq(d['rawNav'][0],base['rawNav'][0],0)
    L=min(n,len(base['trace']));eq(d['noise'][:L],base['noise'][:L],0);eq(z['t'],steps/5)
    meas=np.stack([z[x] for x in 'xMeas yMeas psiMeas vMeas latMeas yawMeas leftMeas rightMeas'.split()],1)
    err=meas-(d['rawNav']+d['noise']*[.004,.004,.0014,.008,.008,.002,.004,.004])
    eq(err,0);eq(z['fix'],1);eq(z['plantValid'],1);eq(z['loadKg'],200+1900*((steps>=load)&(steps<unload)));eq(z['loadKg'],d['fieldLog'][:,6])
    assert np.isfinite(P).all() and np.isfinite(d['fieldLog']).all() and np.isfinite(z['ey']).all()
    eq(z['x'],d['rawNav'][:,0]);eq(z['y'],d['rawNav'][:,1]);eq(z['actual'],np.diff(d['rawNav'][:,6:8],axis=1)[:,0]/2)
    eq(z['transitions'],steps);eq(z['modelUpdates'],np.minimum(steps,B)//10);eq(z['valueUpdates'],np.maximum(0,np.minimum(steps,B)//10-3))
    eq(z['learning'],steps<=B);eq(P[0,:34],0)
    if B<n:
        for name in ['trace','audit','paramsLog','rawNav','fieldLog']:
            x,y=d[name][:B+1],base[name][:B+1]
            if name=='trace':
                ix=~np.isin(d['names'],['totalMs','mheMs','controlMs']);x=x[:,ix];y=y[:,ix]
            np.testing.assert_array_equal(x,y)
        eq(P[B:,:34]-P[B,:34],0,0)
        assert (P[B:,34:36]!=P[B,34:36]).any() and (P[B:,36:]!=P[B,36:]).any()
    alpha=z['alpha'];old=A['alphaPrev'];cmd=z['command'];prev=z['uPrev']
    eq(prev,np.r_[0,cmd[:-1]]);eq(old,np.r_[0,alpha[:-1]]);eq(z['commandRate'],cmd-prev)
    assert peak(cmd)<=1.05+1e-12 and peak(cmd-prev)<=.105+1e-12 and peak(alpha-old)<=.15+1e-12 and max(alpha)<=1 and min(alpha)>=0
    eq(alpha[:21],0);eq(z['echoError'],0);eq(cmd,(z['rightCmd']-z['leftCmd'])/2);eq(A['probeDelivered'],0);eq(A['probeIndex'],0)
    mix=(1-alpha)*z['uBase']+alpha*z['uRL'];eq(mix,cmd);eq(mix,A['mixed'])
    scored=A['scored']>.5;w=A['physicalWeight'][:,None];assert np.all((w>=0)&(w<=1))
    cost,cm,cr,cf=[np.stack([A[p+str(i)] for i in range(9)],1)[scored] for p in ('J_','JM_','JR_','firstCmd_')]
    eq(cost,w[scored]*cm+(1-w[scored])*cr)
    pick=np.rint(8*A['alphaTarget'][scored]).astype(int);eq(A['alphaTarget'][scored],pick/8)
    mn=cost.min(axis=1)
    nearest=np.argmin(np.where(cost<=mn[:,None]+1e-12*(1+abs(mn[:,None])),abs(np.arange(9)/8-old[scored,None]),np.inf),axis=1)
    eq(nearest,pick);plain=z['override']==0
    eq(cmd[scored&plain],cf[np.arange(len(pick)),pick][plain[scored]])
    prop=old+np.clip(A['alphaTarget']-old,-.15,.15);eq(z['proposal'],prop)
    wanted=prop.copy();active=np.zeros(n);eligible=np.zeros(n);fire=np.zeros(n)
    if m in ['mpc','half','rl']:
        active[steps>(-1 if m=='mpc' else 20)]=1
        target={'mpc':0,'half':.5,'rl':1}[m];wanted[active>0]=(old+np.clip(target-old,-.15,.15))[active>0]
    guards=[]
    if m=='guard3':
        last=-100
        for i in range(5,n):
            if i-last<=16:continue
            curve=z['kMeas'][i-5:i+1];pk=max(alpha[i-5:i])
            if pk<.5 or pk-prop[i]<.25-1e-9 or min(abs(curve))<.10 or np.ptp(curve)>.001:continue
            eligible[i]=1;last=i;flag,g1,g3,gap=signal(au,i,pk,prop[i]);fire[i]=flag
            if flag:
                active[i:i+5]=1
                wanted[i:i+5]=old[i:i+5]+np.clip(pk-old[i:i+5],-.15,.15)
            guards.append(dict(k,t_s=i/5,alpha_peak=pk,alpha_prev=old[i],proposal=prop[i],actual=alpha[i],gap1_m_s=g1,gap3mean_m_s=g3,command_gap_m_s=gap,triggered=flag))
        a=first(fire>0,n)
        eq(cmd[:a],lookup(base)['command'][:a])
    eq(active,z['override']);eq(eligible,z['guardEligible']);eq(fire,z['guardStart']);eq(wanted,alpha)
    ms=z['controlMs'];assert np.isfinite(ms).all()
    facts=dict(k,ticks=n,complete=int(r['complete']),freeze_prefix_rows=B+1 if B<n else 0,scored=int(scored.sum()),override_ticks=int(active.sum()),
       measured_error_max=peak(err),command_error_max=peak(cmd-mix),echo_error_max=peak(z['echoError']),command_max_m_s=peak(cmd),command_step_max_m_s=peak(cmd-prev),
       alpha_step_max=peak(alpha-old),fix_lost=int(sum(z['fix']!=1)),fallbacks=int(z['fallback'].sum()),mhe_invalid=int(sum(z['mheValid']!=1)),
       rl_invalid=int(sum(z['rlValid']!=1)),p95_ms=np.percentile(ms,95),max_ms=max(ms),over200ms=int(sum(ms>200)),
       eligible=int(sum(eligible)),triggered=int(sum(fire)))
    return facts,guards,ms

def group_cases(df):
    out=[]
    for (c,m),v in df.groupby(['cohort','mode'],sort=False):
        good=v[v.complete==1]
        h=dict(cohort=c,mode=m,runs=len(v),complete=len(good),planned=len(v)*6)
        for field in ['observed_windows','retained','joint','first_turn','any_turn','all_turns','guard_starts']:h[field]=v[field].sum()
        for p in ['whole','arc','turn','exit']:
            h[p+'_mean_RMS_cm']=v[p+'_RMS_cm'].mean()
            h[p+'_complete_RMS_cm']=good[p+'_RMS_cm'].mean()
            h[p+'_max_peak_cm']=v[p+'_peak_cm'].max()
        for p in ['first_band','first_joint']:
            for key in ['s','steps','model','value']:h[p+'_'+key+'_median']=v[p+'_'+key].median()
        out.append(h)
    return export('groups',out)

def pair_cases(df):
    out=[]
    for (c,route,seed),a in df.groupby(['cohort','route','seed'],sort=False):
        v=a.set_index('mode');x=v.loc['online']
        for m,y in v.iterrows():
            if m=='online':continue
            h=dict(cohort=c,route=route,seed=seed,other=m,both_complete=int(x.complete*y.complete))
            for f in ['whole_RMS_cm','arc_RMS_cm','whole_peak_cm','retained','joint','first_joint_s']:
                h['online_'+f]=x[f];h['other_'+f]=y[f];h['online_minus_other_'+f]=x[f]-y[f]
            out.append(h)
    return export('paired_cases',out)
def fork_groups(df):
    out=[]
    for c,v in df.groupby('cohort',sort=False):
        for dim in ['all','route','seed','turn']:
            for key,sub in ([('all',v)] if dim=='all' else v.groupby(dim)):
                q=sub[sub.marked==1]
                out.append(dict(cohort=c,by=dim,group=key,events=len(sub),harm=sub.harm.sum(),help=sub.help.sum(),small=sub.small.sum(),
                  delta_cm=sub.delta_cm.mean(),marked=len(q),marked_harm=q.harm.sum(),marked_help=q.help.sum(),marked_small=q.small.sum(),
                  marked_delta_cm=q.delta_cm.mean(),rule_minus_now_cm=-q.delta_cm.sum()/len(sub)))
    return export('withdrawal_groups',out)

def run(project):
    verify(project)
    S.mkdir(exist_ok=True)
    records=[];turns=[];shock=[];sc=[];stages=[];events=[];traces=[];acts=[];timing=[];guards=[];issues=[];env=[];index=[];old=[];oldidx=[]
    v2=project/'experiments/counterfactual_v2'
    arch=pd.read_csv(v2/'summary/evidence_index.csv');oldcases=pd.read_csv(v2/'summary/cases.csv')
    for j in jobs()[:24]:
        for m in MODES:
            k=dict(j,mode=m);path=folder(k)
            mat=path/'trajectory.mat';meta=path/'outcome.json'
            d=loadmat(mat,simplify_cells=True);r=json.loads(meta.read_text())
            index.append(dict(k,stop=r['stop'],ticks=r['ticks'],trace=str(mat.relative_to(HERE)),sha256=sha(mat),outcome=str(meta.relative_to(HERE)),outcome_sha256=sha(meta)))
            if m=='online':
                base=d
                e,cur=withdrawals(k,d);events.extend(e);traces.extend(cur)
                fields=d['fieldLog'];env.append(dict(k,**d['veh'],muL_min=min(fields[:,0]),muR_min=min(fields[:,1]),rolling_max=max(fields[:,3]),
                    slopeX_abs_max=peak(fields[:,4]),slopeY_abs_max=peak(fields[:,5])))
            f,go,ms=audit(k,d,r,base);acts.append(f);guards.extend(go);timing.extend(ms.tolist())
            for i in np.flatnonzero(ms>200):issues.append(dict(k,type='over_200_ms',t_s=i/5,ms=ms[i]))
            if not r['complete']:issues.append(dict(k,type=r['stop'],t_s=(len(ms)-1)/5))
            line,parts=metrics(k,d,r);records.append(line);turns.extend(parts)
            xs,ys,ph=shocks(k,d,r);shock.extend(xs);sc.extend(ys);stages.extend(ph)
        if j['cohort']=='paired':
            def archived(tab):
                sub=tab[(tab.family=='E4')&(tab['mode']=='forecast')&(tab.seed==j['seed'])&(tab.scene==j['scene'])]
                assert len(sub)==1
                return sub.iloc[0]
            source=archived(arch);expected=archived(oldcases);p=v2/source.trace;q=v2/source.outcome
            assert sha(p)==source.sha256 and sha(q)==source.outcome_sha256
            od=loadmat(p,simplify_cells=True);eq(od['gates'],base['gates']);eq(od['reference'],base['reference']);eq(od['trace'][0,:8],base['trace'][0,:8])
            row,_=metrics(dict(j,mode='degraded'),od,json.loads(q.read_text()))
            for col in ['whole_RMS_cm','arc_RMS_cm','turn_RMS_cm','exit_RMS_cm','retained','first_turn' ]:
                eq(row[col],expected['first_success' if col=='first_turn' else col])
            old.append(row);oldidx.append(dict(j,mode='forecast',trace='../counterfactual_v2/'+source.trace,sha256=source.sha256,
                            outcome='../counterfactual_v2/'+source.outcome,outcome_sha256=source.outcome_sha256))
    assert len(records)==192 and len(turns)==1152 and len(shock)==384 and len(events)*17==len(traces) and len(sc)==24*2*31
    assert all(q['arc']==(1 if q['event']=='load' else 2) for q in shock if q['cohort']=='new')
    df=export('cases',records);export('turns',turns);sh=export('shocks',shock);export('shock_curves',sc);export('stages',stages)
    groups=group_cases(df);pair_cases(df);export('guard_actions',guards);ev=export('withdrawals',events);fork_groups(ev);export('withdrawal_curves',traces)
    facts=export('checks',acts);export('incidents',issues);export('vehicles',env);export('evidence_index',index);export('historical_index',oldidx)
    hist=export('historical_cases',old)
    cols=['route','seed','whole_RMS_cm','arc_RMS_cm','whole_peak_cm','retained','lost_fix']
    paired=df[(df.cohort=='paired')&(df['mode']=='online')][cols].merge(hist[cols],on=['route','seed'],suffixes=('_normal','_degraded'),validate='1:1')
    export('measurement_pairs',paired)
    v=dict(scheduled=len(records),completed=int(df.complete.sum()),planned_exits=len(turns),freeze_pairs=int(sum(facts.freeze_prefix_rows>0)),
         steps_verified_before_freezing=int(sum(facts.freeze_prefix_rows)),verified_original=len(old),new_events=len(ev),new_shock_pairs=len(sc)//31,
         p95_ms=float(np.percentile(timing,95)),max_ms=float(max(timing)),over200ms=int(sum(facts.over200ms)),status='PASS_DATA_CHECKS')
    for field in ['ticks','scored','fallbacks','fix_lost','mhe_invalid','rl_invalid','eligible','triggered']:v[field]=int(facts[field].sum())
    for field in ['measured_error_max','command_error_max','echo_error_max','command_max_m_s','command_step_max_m_s','alpha_step_max']:v[field]=float(facts[field].max())
    (S/'audit.json').write_text(json.dumps(v,ensure_ascii=False,indent=2)+'\n')
    print(groups[['cohort','mode','complete','retained','joint','first_turn','all_turns','whole_mean_RMS_cm','arc_mean_RMS_cm','whole_max_peak_cm','first_joint_s_median']].round(3).to_string(index=False))
    print(json.dumps(v))
if __name__=='__main__':run(Path(sys.argv[1]).expanduser().resolve())
