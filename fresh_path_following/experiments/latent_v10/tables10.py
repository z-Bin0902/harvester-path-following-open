"""Paired estimands, with each trip carrying one vote. Never pool previously seen routes."""
from data10 import *
from challenge import gradient
DEV=['dev','refine','span']
PRIMARY=['short','load','long','mirror','opposite','stress','review','sharp','confirm']
PLUS=['plus'+k for k in PRIMARY if k!='confirm']
LATE=['hardtest','safeconfirm','safesharp','safelong','safemirror']
FINAL=['retest','redohardtest','redolong','redomirror']
ALL=DEV+PRIMARY+PLUS+LATE+FINAL
MEAN='new6 peak6_cm rms620 peak620 rms1420 rms10m30 speed620 outside620 e10m_cm e30m_cm speed6 dist_m back6 whole_RMS_cm whole_peak_cm arc_RMS_cm turn_RMS_cm arc1 out1 out3 last_out_cm last_second last_pair last_out_peak last_second_peak all_soft1 all_soft2 avg_du avg_v duration_s model_updates value_updates mean_ms p99'.split()
MED='first_joint_s first_joint_steps first_joint_model first_joint_value first_band_s ready ready_steps'.split()
SUM='complete planned_exits retained joint stable fail ticks over200 over_hot'.split()
DELTAS='new6 rms620 peak620 rms1420 rms10m30 last_out_cm last_second last_pair last_out_peak last_second_peak all_soft1 all_soft2 whole_RMS_cm arc_RMS_cm duration_s'.split()
def aggregate(x,ids):
    return x.groupby(ids,dropna=False).agg(n=('seed','size'),observed=('rms620','count'),**{k:(k,'sum') for k in SUM},
       **{k:(k,'mean') for k in MEAN},**{k:(k,'median') for k in MED},worst=('peak620','max'),worst_ms=('max_ms','max'),max_hot=('hot_ms','max')).reset_index()
def source(k):return k.removeprefix('plus')
def label(r):
    k=source(r.cohort)
    if k.startswith('redo'):return 'return_'+k[4:]+'_'+r.pattern
    if k.startswith('safe'):return 'return_'+k[4:]+'_'+r.pattern
    if k=='review':return 'seen_'+('load' if r.archive=='stress' else r.archive)
    if k in ('long','mirror','load','opposite'):return k
    return k+'_'+r.pattern
def cases():
    actual=pd.concat([tab(k+'_cases') for k in ALL],ignore_index=True)
    actual['group']=actual.apply(label,axis=1)
    refs=[]
    for k in ['long','mirror','stress']:
        a=pd.read_csv(Q/'summary'/(k+'_cases.csv'));a=a[a['mode'].isin(['sync','direct'])].copy()
        if k=='stress':a=a[a.pattern=='AHA'].copy()
        a['group']='seen_'+('load' if k=='stress' else k);a['cohort']='V9_'+k
        refs.append(a)
    x=pd.concat([actual[~actual.cohort.isin(DEV)],*refs],ignore_index=True)
    for k,p in [('hardtest','AHA'),('hardtest','ABA'),('confirm','AHA'),('confirm','ABA'),('sharp','AHA'),('long','ABABABABABA'),('mirror','ABABABABABA')]:
        label0='return_'+k+'_'+p
        if label0 in x.group.values:
            part=x[(x.cohort.isin([k,'plus'+k]))&(x.pattern==p)&x['mode'].isin(['direct','trust','deep','reserve'])].copy()
            part['group']=label0
            x=pd.concat([x,part],ignore_index=True)
    assert not x.duplicated(['group','scene','seed','mode']).any()
    return actual,x
def compare(x):
    out=[]
    for group,g in x.groupby('group'):
        for m in (['reserve','recover'] if group.startswith('return_') else ['deep','trust','reserve','recover']):
            if m not in g['mode'].values:continue
            ix=['route','seed','pattern','scene']
            a=g[g['mode']==m].set_index(ix).sort_index()
            for ref in ['sync','direct','observer','flat10','fixed10','deep','trust','reserve']:
                if m==ref or ref not in g['mode'].values:continue
                b=g[g['mode']==ref].set_index(ix).sort_index()
                assert a.index.equals(b.index)
                d=a[DELTAS]-b[DELTAS];d['group']=group;d['mode']=m;d['base']=ref
                d['pass_now']=a.stable;d['pass_ref']=b.stable;d['complete_both']=a.complete*b.complete
                d['gain']=(a.stable>b.stable).astype(int);d['loss']=(a.stable<b.stable).astype(int)
                d['both']=np.where(d.last_out_cm.notna(),((d.last_out_cm<0)&(d.last_second<0)).astype(int),np.nan)
                for f in DELTAS:
                    d['better_'+f]=np.where(d[f].notna(),(d[f]<0).astype(int),np.nan)
                out.append(d.reset_index())
    p=save('pairs',pd.concat(out,ignore_index=True))
    for name,e in [('changes',[]),('routes',['route']),('seeds',['seed'])]:
        y=p.groupby(['group','mode','base']+e).agg(n=('pattern','size'),valid=('rms620','count'),exits=('last_pair','count'),
          **{v:(v,'mean') for v in DELTAS},**{v:(v,'sum') for v in ['both','gain','loss','pass_ref','pass_now','complete_both']+list(p.filter(like='better_').columns)}).reset_index()
        save(name,y)
def loads(x):
    pairs=[]
    a=x[x.group=='sharp_AAA'].set_index(['route','seed','mode']);b=x[x.group=='sharp_AHA'].set_index(['route','seed','mode'])
    assert a.index.equals(b.index)
    for i,u in a.iterrows():
        r,s,m=i;row=b.loc[i];k=u.cohort
        def case(q):return load(H/'runs'/q.cohort/q.scene/str(s)/m/'trajectory.mat')
        l,h=case(u),case(row);j=next(iter(np.flatnonzero(h['trace'][:,1]>=h['cuts'][0])))
        assert np.all(l['fieldLog'][:,6]==200) and h['fieldLog'][j,6]==2100
        eq(l['rawNav'][:j+1],h['rawNav'][:j+1]);eq(l['noise'][:j+1],h['noise'][:j+1]);eq(l['trace'][:j+1,42:44],h['trace'][:j+1,42:44])
        eq(l['fieldLog'][:j],h['fieldLog'][:j]);eq(l['fieldLog'][j,[0,1,2,3,4,5,7]],h['fieldLog'][j,[0,1,2,3,4,5,7]])
        pairs.append(dict(route=r,seed=s,mode=m,tick=j+1,gradient=gradient(r),light=u.stable,loaded=row.stable,**{v:row[v]-u[v] for v in ['rms620','rms1420','peak620','out3','whole_RMS_cm']}))
    y=save('sharp_levels',pairs)
    save('mass_contrast',y.groupby('mode').agg(n=('seed','size'),light=('light','sum'),loaded=('loaded','sum'),
         **{v:(v,'mean') for v in ['rms620','rms1420','peak620','out3','whole_RMS_cm']}).reset_index())
def main():
    a,x=cases()
    save('cases',x);save('groups',aggregate(x,['group','mode']));save('development',aggregate(a[a.cohort.isin(DEV)],['cohort','pattern','mode']))
    save('timing',aggregate(a,['cohort','mode']));save('failures',a[(a.complete!=1)|(a.fail>0)])
    compare(x);loads(x)
    print('Checked',len(a),'trips and',x.cohort.str.startswith('V9_').sum(),'earlier controls')
if __name__=='__main__':main()
