"""Paired comparisons keep route and seed matched and stopped trials visible."""
from data5 import *
from holdout import ARMS
def summarize(t,by):
    rows=[]
    for key0,g in t.groupby(by,sort=False):
        a=dict(zip(by,key0));h=g[g.complete==1];n=len(g)
        a.update(n=n,complete=len(h),planned=6*n,retained=g.retained.sum(),joint=g.joint.sum(),peak=g.whole_peak_cm.max(),passed=g.all_turns.sum(),
                 first=g.first_turn.sum(),new_joint=g.new_pass.sum(),back_joint=g.back_pass.sum(),new6=g.new6.sum(),back6=g.back6.sum(),
                 max_ms=g.max_ms.max(),p99_ms=g.p99_ms.max(),over200=g.over200.sum(),ticks=g.ticks.sum(),fail=g.fail.sum())
        for f in ('whole_RMS_cm','arc_RMS_cm','initial_cm','new_cm','back_cm','duration_s','mean_abs_du','avg_v','sat',*[f'arc{x}' for x in range(1,7)],'peak3','peak5'):
            a[f]=h[f].mean()
        for f in ('first_joint_s','first_joint_steps','first_joint_model','first_joint_value'):a[f]=g[f].median() if g[f].notna().any() else np.nan
        rows.append(a)
    return rows
def main():
    allc=tab('cases');t=allc[allc.cohort.eq('test')];e=tab('events').query('cohort=="test"')
    save('groups',summarize(allc,['pattern','cohort','mode']))
    for what in ('route','seed'):save(what+'s',summarize(t,['pattern','mode',what]))
    save('event_groups',e.groupby(['pattern','mode','event']).agg(n=('route','size'),verified=('verified20','sum'),median_s=('verify_s','median'),median_steps=('verify_steps','median'),band6=('band6','sum'),
        rms2=('e2_cm','mean'),rms6=('e6_cm','mean'),rms10=('e10_cm','mean'),rms20=('e20_cm','mean'),observed=('e20_cm','count')).reset_index())
    pairs=[];summary=[]
    for pattern,modes in ARMS.items():
        h=t[t.pattern==pattern].set_index(['route','seed'])
        block=lambda m:h[h['mode']==m].sort_index()
        for a,b in [('anchor',m) for m in modes if m!='anchor']+[('adaptive','v4')]:
            left,right=block(a),block(b);assert left.index.equals(right.index)
            ok=(left.complete==1)&(right.complete==1);n=sum(ok)
            for f in ['whole_RMS_cm','whole_peak_cm','duration_s','new_cm','back_cm','arc3','arc4','arc5','arc6','peak3','peak5']:
                x=left.loc[ok,f];y=right.loc[ok,f];v=x-y
                q=dict(pattern=pattern,left=a,right=b,metric=f)
                for r,s in v.index:
                    pairs.append(dict(q,route=r,seed=s,left_value=x.loc[r,s],right_value=y.loc[r,s],diff=v.loc[r,s]))
                rr=v.groupby(level='route').mean();ss=v.groupby(level='seed').mean()
                loo=[v.drop(i,level=0).mean() for i in rr.index]
                summary.append(dict(q,n=n,lmean=x.mean(),rmean=y.mean(),change=v.mean(),pct=(x.mean()/y.mean()-1)*100,median=v.median(),
                    better=sum(v< -1e-9),tie=sum(abs(v)<=1e-9),worse=sum(v>1e-9),routes=len(rr),route_wins=sum(rr< -1e-9),seeds=len(ss),seed_wins=sum(ss< -1e-9),
                    leave_min=min(loo,default=np.nan),leave_max=max(loo,default=np.nan)))
    save('pairs',pairs);save('comparisons',summary)
    subsets=[]
    for pat,modes in ARMS.items():
        a=t[t.pattern==pat]
        idx=a.groupby(['route','seed']).complete.min()
        q=a.set_index(['route','seed']).loc[idx[idx==1].index].reset_index()
        for m,p in q.groupby('mode'):subsets.append(dict(pattern=pat,mode=m,n=len(p),rms=p.whole_RMS_cm.mean(),arc=p.arc_RMS_cm.mean()))
    save('common',subsets)
    print('PASS paired comparisons',len(pairs),len(summary))
if __name__=='__main__':main()
