"""Same deployment conditions. Keep missing windows, prefix censoring and paired denominators visible."""
from common import *
contenders=['fixed','mhe','rlhold','rl','freeze','joint']
def groups(c):
    g=c.groupby(['cohort','mode']).agg(n=('mode','size'),done=('complete','sum'),planned=('planned','sum'),
        kept=('retained','sum'),passed=('passed','sum'),whole_cm=('whole_cm','mean'),peak_cm=('whole_peak_cm','mean'),
        seconds=('full_s','mean'),band_sec=('first_band_s','median'),first_ok=('first_turn_s','count'),first_sec=('first_turn_s','median'),
        first_steps=('first_turn_steps','median'),n6=('at_6s','sum'),early_cm=('early_cm','mean'),n20=('at_20s','sum'),
        stable=('stable','sum'),steady_cm=('steady_cm','mean'),steady_peak_cm=('steady_peak_cm','mean'),late_cm=('late_cm','mean'),
        dist_n=('distance_cm','count'),dist_cm=('distance_cm','mean'),t3_n=('t3_out_cm','count'),t3out=('t3_out_cm','mean'),
        t3peak=('t3_out_peak_cm','mean'),t3v=('t3_out_v','mean'),t3slew=('t3_out_slew','mean'),
        late_n=('t20_out_cm','count'),t19=('t19_out_cm','mean'),t20=('t20_out_cm','mean'),
        peak19=('t19_out_peak_cm','mean'),peak20=('t20_out_peak_cm','mean'),avg_v=('vmean','mean'),std_v=('vstd','mean'),
        v05=('v05','mean'),v95=('v95','mean'),vmin=('vmin','min'),vmax=('vmax','max'),slow_pct=('slow_pct','mean'),
        ticks=('ticks','sum'),mean_ms=('ms','mean'),p99=('ms99','mean'),over200=('over200','sum'),late_over=('after21','sum'),
        max_ms=('maxms','max'),fallback_qp=('failed_qp','sum')).reset_index()
    return g
def compare(c):
    pairs=[];ag=[]
    metrics=['whole_cm','full_s','whole_peak_cm','early_cm','steady_cm','steady_peak_cm','late_cm','distance_cm',
        't3_out_cm','t3_out_v','t3_out_slew','t19_out_cm','t20_out_cm','t19_out_peak_cm','t20_out_peak_cm','t1_out_cm','t2_out_cm']
    for a,b in [('joint',m) for m in base+solo+joint[1:]]+[('rl',m) for m in base+solo[1:]]:
        t=c[c['mode']==a].merge(c[c['mode']==b],on=ID,suffixes=('_a','_b'),validate='1:1')
        for co,f in t.groupby('cohort'):
            entry=dict(cohort=co,measured=a,reference=b)
            for i,r in f.iterrows():
                row={**entry,**{k:r[k] for k in ID},'done_a':r.complete_a,'done_b':r.complete_b}
                for x in metrics:row[x+'_diff']=r[x+'_a']-r[x+'_b']
                pairs.append(row)
            for x in metrics:
                k=f.dropna(subset=[x+'_a',x+'_b']).copy()
                if not len(k):continue
                k['delta']=k[x+'_a']-k[x+'_b']
                rx=k.groupby('route').delta.mean();sx=k.groupby('seed').delta.mean()
                both=(k['t19_out_cm_a']<k['t19_out_cm_b'])&(k['t20_out_cm_a']<k['t20_out_cm_b'])
                ag.append(dict(entry,metric=x,planned=len(f),n=len(k),avg_a=k[x+'_a'].mean(),avg_b=k[x+'_b'].mean(),
                    delta=k.delta.mean(),median=k.delta.median(),lower=sum(k.delta<0),routes=len(rx),r_lower=sum(rx<0),
                    seeds=len(sx),s_lower=sum(sx<0),both_lower=both.sum() if x=='t20_out_cm' else np.nan,
                    delta_pct=100*(k[x+'_a'].mean()/k[x+'_b'].mean()-1) if k[x+'_b'].mean()>0 else np.nan))
    save('paired_details',pairs);save('paired',ag)
def main():
    c=tab('cases');assert not c.duplicated(K).any()
    g=groups(c);save('groups',g);save('stops',c[c.complete==0]);compare(c)
    a=c[c.cohort!='wheel'].copy();a['cohort']='track'
    save('totals',groups(pd.concat([a,c[c.cohort=='wheel']])))
    parts=[]
    for kind,modes in [('track',contenders),('wheel',base+['rlhold','rl'])]:
        pop=c[(c.cohort=='wheel')==(kind=='wheel')];sub=pop[pop['mode'].isin(modes)].copy()
        sub=sub[sub.groupby(ID).complete.transform('sum')==len(modes)];assert len(sub)
        sub['family']=kind;parts.append(sub)
    both=save('shared_cases',pd.concat(parts))
    save('shared',both.groupby(['family','mode']).agg(n=('mode','size'),whole_cm=('whole_cm','mean'),
        peak_cm=('whole_peak_cm','mean'),duration_s=('full_s','mean'),passed=('passed','sum'),planned=('planned','sum')).reset_index())
    x=tab('exam')
    save('exam_groups',x.groupby(['cohort','mode']).agg(n=('seed','size'),scored=('valid','sum'),confirmed=('confirmed','sum'),
        median_s=('sec','median'),median_steps=('steps','median'),stable=('stable','sum'),at0=('at0','mean'),at6=('at6','mean'),
        at20=('at20','mean'),mean620=('mean620','mean')).reset_index())
if __name__=='__main__':main()
