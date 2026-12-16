from score import *
from supplement import extra
def results():
    cases=pd.concat([load(b+'_cases') for b in studies+extra],ignore_index=True)
    turns=pd.concat([load(b+'_turns') for b in studies+extra],ignore_index=True)
    keys=['batch','kind','mode']
    totals=[]
    for a,d in cases.groupby(keys):
        row=dict(zip(keys,a))
        row.update(n=len(d),complete=d.complete.sum(),retained=d.retained.sum(),exits=len(d)*4,inside=d.inside.sum(),observed=d.observed.sum(),
                   peak_max=d.peak_cm.max(),first6=d.first_6.sum(),mean_peak=d.peak_cm.mean())
        for var in ['cm','full_s','early_cm','steady_cm','out1','out2','out3','out4','turn1','turn2','turn3','turn4','v_mean','first4_cm',
                    'burst_fraction','hysteresis','admission','first4_peak']:
            row[var]=d[var].mean()
        for c in ['first_hidden','first_admitted','first_weight']+[f'{k}{s}_{field}' for k in ('start','load') for s in (1,5) for field in ('t','steps','turns')]:
            row[c+'_n']=d[c].count()
            row[c]=d[c].dropna().median() if d[c].count() else np.nan
        totals.append(row)
    save('totals',totals)
    save('bends',turns.groupby(keys+['turn']).agg(n=('id','size'),arrived=('reached','sum'),retained=('kept','sum'),out_cm=('out_cm','mean'),turn_cm=('turn_cm','mean'),arc_cm=('arc_cm','mean'),peak_cm=('peak_cm','max')).reset_index())
    pairs=[]
    for b,d in cases.groupby('batch'):
        main='checked' if b in extra else 'state'
        if b in ('test_wide','test_tight'):
            y=cases[(cases.batch==b[5:])&(cases['mode']=='state')].copy()
            y['batch']=b;d=pd.concat([d,y],ignore_index=True)
        for mode in d['mode'].unique():
            if main==mode:continue
            cols=['batch','id','kind','path','seed','z','lag','phase','soft','alt','ref','miss']
            c=['cm','complete','full_s','peak_cm','steady_cm','out3','out4','retained','raw']
            g=d.loc[d['mode']==main,cols+c].merge(d.loc[d['mode']==mode,cols+c],on=cols,how='inner',suffixes=('','_other'),validate='1:1')
            assert len(g)==(d['mode']==mode).sum()
            g['main']=main;g['other']=mode
            g['delta_cm']=g.cm-g.cm_other;g['delta_s']=g.full_s-g.full_s_other
            pairs.append(g)
    paired=save('paired',pd.concat(pairs,ignore_index=True))
    summary=[]
    for (b,j,m,other),x in paired.groupby(['batch','kind','main','other']):
        for k in ['all','path','seed','soft','lag']:
            for label,y in ([('all',x)] if k=='all' else x.groupby(k)):
                v=y.dropna(subset=['delta_cm'])
                r=dict(batch=b,kind=j,main=m,other=other,split=k,label=label,n=len(y),pairs=len(v),done=y.complete.sum(),done_other=y.complete_other.sum(),
                       wins=(v.delta_cm< -1e-7).sum(),ties=(v.delta_cm.abs()<=1e-7).sum(),cm=v.cm.mean(),other_cm=v.cm_other.mean(),
                       delta=v.delta_cm.mean(),median_delta=v.delta_cm.median(),seconds=v.full_s.mean(),other_seconds=v.full_s_other.mean(),
                       slower_pct=100*(v.full_s.mean()/v.full_s_other.mean()-1),retained=y.retained.sum(),retained_other=y.retained_other.sum())
                for z in ['steady_cm','out3','out4']:
                    a=y.dropna(subset=[z,z+'_other'])
                    r[z]=a[z].mean();r[z+'_other']=a[z+'_other'].mean();r[z+'_pairs']=len(a)
                summary.append(r)
    save('comparisons',summary)
    f=pd.concat([load(b+'_forks') for b in studies],ignore_index=True)
    comparison=[]
    for key,g in f.groupby(['batch','kind','point','horizon']):
        rec=dict(zip(['batch','kind','point','horizon'],key),n=len(g),forks=6*len(g),weight=g.weight.mean(),trust=g.trust.mean(),
                 spread=g.spread_deg.mean(),coverage=g.coverage.mean(),turn_interactions=g.active.median())
        for v in ['deg','cm','speed']:
            for m in ('fixed','fit','gated','joint'):
                rec[m+'_'+v]=g[m+'_'+v].mean()
                rec['beats_'+m+'_'+v]=(g['joint_'+v]<g[m+'_'+v]-1e-8).sum()
        comparison.append(rec)
    save('future',comparison)
    print('N',len(cases),len(turns),len(f),len(f)*2,'6-action sets (state x horizons), rollouts',int(f.ticks.size*2))
if __name__=='__main__':results()
