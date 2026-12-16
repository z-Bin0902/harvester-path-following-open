from score import *
def df(part='cases'):
    x=pd.concat([load(b+'_'+part) for b in studies],ignore_index=True)
    x['route']=x.path.str.split('_').str[0];x['mirror']=x.path.str.split('_').str[1];return x
def groups(x,g):
    return x.groupby(g).agg(n=('id','size'),complete=('complete','sum'),cm=('cm','mean'),peak=('peak_cm','max'),time_s=('full_s','mean'),mean_v=('v_mean','mean'),
        vmin=('v_min','min'),vmax=('v_max','max'),kept=('retained','sum'),planned=('planned','sum'),loaded=('observed','sum'),stable=('inside','sum'),early_ok=('first_6','sum'),
        first4_peak=('first4_peak','max'),first4_cm=('first4_cm','mean'),reached4s=('first4_ok','sum'),out3=('out3','mean'),out4=('out4','mean'),turn1=('turn1','mean'),
        event6=('early_cm','mean'),event20=('steady_cm','mean'),interactions=('steps','sum'),gaps=('gaps','sum'),active_gaps=('active_gaps','sum')).reset_index()
def paired(u,v):
    cols=['kind','path','seed','ref','phase','lag','z','soft']
    d=u.merge(v,on=cols,suffixes=('','_other'),validate='one_to_one')
    assert len(d)==min(len(u),len(v)),(len(d),len(u),len(v))
    d['delta_cm']=d.cm-d.cm_other
    d['lower']=d.delta_cm<0;d['both']=d.delta_cm.notna()
    return d
def report():
    x=df();group=['batch','kind','mode']
    print(len(x),x.steps.sum(),x.gaps.sum(),x.active_gaps.sum())
    g=save('totals',groups(x,group))
    save('soil',groups(x,group+['soft']))
    save('stops',x.groupby([*group,'stop']).size().reset_index(name='n'))
    rows=[];pairdata=[]
    for (b,k),s in x.groupby(['batch','kind']):
        jobs=[('online',b,m) for m in sorted(set(s['mode'])-{'online','evidence'})]
        if b in ('hold','review','review_tight','fresh','alternate'):
            if b=='hold':jobs.append(('online','wide','online'))
            else:jobs.append(('evidence',b,'online'))
        if b=='alternate':jobs.append(('online','fresh','online'))
        for m,c,r in jobs:
            d=paired(s[s['mode']==m],x[(x.batch==c)&(x.kind==k)&(x['mode']==r)])
            pairdata.append(d[['batch','id','kind','mode','batch_other','id_other','mode_other','seed','path','soft','ref','cm','cm_other','delta_cm','full_s','full_s_other','retained','retained_other','inside','inside_other','raw','raw_other']])
            for tag in ['all','seed','route','soft','mirror']:
                for value,a in ([('*',d)] if tag=='all' else d.groupby(tag)):
                    z=a[a.both]
                    rows.append(dict(batch=b,kind=k,method=m,other_batch=c,other=r,group=tag,level=value,n=len(a),
                                     done=a.complete.sum(),other_done=a.complete_other.sum(),both=len(z),lower=z.lower.sum(),cm=z.cm.mean(),
                                     ref_cm=z.cm_other.mean(),delta_cm=z.delta_cm.mean(),time_s=z.full_s.mean(),ref_s=z.full_s_other.mean(),
                                     time_change_pct=100*(z.full_s.mean()/z.full_s_other.mean()-1),kept=a.retained.sum(),ref_kept=a.retained_other.sum(),
                                     inside=a.inside.sum(),ref_inside=a.inside_other.sum()))
    save('paired',pd.concat(pairdata));save('comparisons',rows)
    f=df('forks');print('test branches',len(f)*6)
    f['lower']=f.fit_deg<f.fixed_deg
    f['v_lower']=f.fit_speed<f.fixed_speed
    f['rate_lower']=f.fit_rate<f.fixed_rate
    save('future',f.groupby(group+['ticks','time']).agg(n=('id','size'),lower=('lower','sum'),rate_lower=('rate_lower','sum'),v_lower=('v_lower','sum'),
              prior_deg=('fixed_deg','mean'),fit_deg=('fit_deg','mean'),prior_rate=('fixed_rate','mean'),fit_rate=('fit_rate','mean'),
              prior_speed=('fixed_speed','mean'),fit_speed=('fit_speed','mean'),different_converter_deg=('delta_deg','mean'),
              max_converter_deg=('max_delta_deg','max')).reset_index())
    # Matched progress and condition denominators. The first turn is deliberately delayed in one arm.
    u=f.query("batch=='straight'");v=f.query("batch=='wide'")
    m=u.merge(v,on=['seed','kind','phase','ref','lag','z','mirror','soft','route','ticks'],suffixes=('_late','_near'),validate='1:1')
    assert len(m)==len(u)
    save('lead_in',m.groupby(['kind','ticks'])[['fit_deg_near','fixed_deg_near','fit_deg_late','fixed_deg_late','energy_near','energy_late']].mean().reset_index())
    print('OK')
if __name__=='__main__':report()
