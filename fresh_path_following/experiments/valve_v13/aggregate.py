"""Summarize all runs, preserving stops, common completions and intervention arms."""
from score import *
batches=studies+['repeat','extra','strong','pulse','locked','lockfast','lockgrid','lockdelay','minimum','locklit']
def groups(d,keys):
    a=d.groupby(keys)
    return a.agg(n=('complete','size'),finished=('complete','sum'),completed_mean_rms_cm=('cm','mean'),mae_cm=('mae','mean'),
                 max_peak_cm=('peak','max'),max_observed_cm=('prefix_peak','max'),seconds=('full_s','mean'),kept=('retained','sum'),exits=('planned','sum'),
                 inside=('inside','sum'),observed=('at20','sum'),event6=('early_cm','mean'),event20=('steady_cm','mean'),dist=('dist_cm','mean'),
                 third=('out3','mean'),fourth=('out4','mean'),med_seconds=('first_band_s','median'),med_steps=('first_steps','median'),
                 early_yaw=('early_yaw','mean'),late_yaw=('late_yaw','mean'),vmin=('v_min','min'),vmax=('v_max','max')).reset_index()
def pairs(d,m,n):
    w=d[d['mode']==m].merge(d[d['mode']==n],on=['id','seed','scene','kind','path','lag','speed','batch'],validate='1:1',suffixes=('','_ref'))
    w['route']=w.path.str.split('_').str[1];w['mirror']=w.path.str.split('_').str[-1]
    w['delta_cm']=w.cm-w.cm_ref;w['faster']=w.full_s<w.full_s_ref;w['lower']=w.delta_cm<0
    return w
def aggregate():
    d=pd.concat([table(b+'_cases') for b in batches],ignore_index=True)
    print('total',len(d),d.steps.sum())
    k=['batch','kind','mode','speed','q']
    save('global',groups(d,k))
    save('conditions',groups(d,k+['scene','lag']))
    save('terrain',groups(d,k+['scene']))
    save('stops',d.groupby(['batch','kind','mode','stop']).size().reset_index(name='n'))
    base=d[(d.batch=='locked')&(d.seed==55163)&(d['mode']=='unscaled')]
    g=pd.concat([base,d[(d.batch=='lockgrid')&(d['mode']=='unscaled')]])
    h=pd.concat([base,d[(d.batch=='lockdelay')&(d['mode']=='unscaled')]])
    save('sensitivity',pd.concat([groups(g,['q','lag']).assign(test='pulse'),groups(h,['q','lag']).assign(test='lag')]))
    for i in [g,h]:
        assert i.groupby(['seed','scene','path']).size().nunique()==1
    blocks=[]
    for b,m in [('field','online'),('fast','online'),('field','colearn'),('literature','colearn'),('locklit','unscaled'),('minimum','grid40'),('wheellane','online'),('extra','unscaled'),('repeat','unscaled'),('strong','unscaled'),('locked','unscaled'),('lockfast','unscaled')]:
        kind='wheel' if m=='online' else 'track'
        subset=d[(d.batch==b)&(d.kind==kind)]
        for r in sorted(set(subset['mode'])-{m}):
            a=pairs(subset,m,r)
            assert len(a)==(subset['mode']==m).sum()
            for tag in ['all','route','seed','scene','mirror']:
                for val,z in ([('*',a)] if tag=='all' else a.groupby(tag)):
                    y=z.dropna(subset=['delta_cm'])
                    blocks.append(dict(batch=b,kind=kind,mode=m,versus=r,group=tag,level=val,N=len(z),both=len(y),lower=y.lower.sum(),cm=y.cm.mean(),ref=y.cm_ref.mean(),delta_cm=y.delta_cm.mean(),
                        time_s=y.full_s.mean(),ref_s=y.full_s_ref.mean(),retained=z.retained.sum(),retained_ref=z.retained_ref.sum(),inside=z.inside.sum(),inside_ref=z.inside_ref.sum()))
            if r=='unscaledhold' and b in ('locked','lockfast'):
                save(b+'_paired',a[['id','path','seed','scene','lag','speed','cm','cm_ref','delta_cm','out3','out3_ref','out4','out4_ref','steady_cm','steady_cm_ref','inside','inside_ref','full_s','full_s_ref','raw','raw_ref']])
    save('matched',blocks)
    sel=table('lock_check').query("batch=='locked' and mode=='unscaled'")
    print(sel.sum(numeric_only=True))
    # A window for response learning. Pair by position of the load change, then by elapsed time.
    rows=[]
    for _,f in d[(d.batch=='locked')&d['mode'].isin(['unscaled','unscaledhold','unscaledmodel'])].iterrows():
        a=pd.read_csv(H/f.raw)
        i=np.flatnonzero(a.kg.to_numpy()==2100)[0]
        yaw=np.diff(np.unwrap(a.mpsi))/.2-a.yaw_predict.to_numpy()[:-1]
        for offset in range(-50,150,10):
            j=slice(i+offset,i+offset+10)
            rows.append(dict(id=f.id,mode=f['mode'],scene=f.scene,start=offset*.2,end=offset*.2+2,cm=rms(a.ey.to_numpy()[j]*100),
                             yaw_deg_s=rms(yaw[j]*180/np.pi),v=a.v.to_numpy()[j].mean(),turn_ms=a.ms.to_numpy()[j].mean()))
    save('event_history',rows)
if __name__=='__main__':aggregate()
