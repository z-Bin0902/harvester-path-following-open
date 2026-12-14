"""Full simulation cost and held-out speed decisions. Aggregate first within a trip."""
from data10 import *
from tables10 import ALL
def examine():
    rows=[]
    for k in ['retest','redohardtest','redolong','redomirror','hardtest','confirm','sharp','safeconfirm','safesharp','long','mirror','pluslong','plusmirror','safelong','safemirror']:
        for q in jobs(k):
            if q['mode'] not in ('trust','direct','reserve','recover') or q['pattern'] not in ('ABA','AHA','ABABABABABA'):continue
            d=load(path(q));t=d['trace'];r=d['additional'][:,1];start=switches(q,d)[0]
            j=2 if len(q['pattern'])==3 else 18
            for turn in range(j,j+2):
                gate=d['gates'][turn];out=(t[:,1]>=gate[2])&(t[:,1]<gate[3])
                lead=(t[:,1]>=gate[2]-6.4)&(t[:,1]<gate[2]);band=(out|lead)
                if not out.any() or max(t[:,1])<gate[3]:continue
                e=100*t[out,2];cmd=t[out,45];slew=abs(cmd)>=.104999
                rows.append(dict(key(q),group=k.removeprefix('redo').removeprefix('safe').removeprefix('plus'),turn=turn+1,scene=q['scene'],
                    avg_speed=t[out,40].mean(),avg_ref=r[out].mean(),lead_ref=r[lead].mean(),lead_speed=t[lead,40].mean(),
                    full=(r[band]==2).mean(),mid=(r[band]==1.8).mean(),low=(r[band]==1.6).mean(),switches=int((np.diff(r[band])!=0).sum()),
                    saturated=int(slew.sum()),slew_share=slew.mean(),points=int(out.sum()),rms_cm=rms(e),peak_cm=peak(e),
                    e_at_peak=e[np.argmax(abs(e))],elapsed_s=np.interp(gate[3],t[:,1],t[:,0])-t[start,0],
                    passed=int(peak(e)<=5),slow_early=(r[start:start+31]<2).mean(),max_ms=t[:,61].max(),p99_ms=np.quantile(t[:,61],.99)))
    x=save('speed_cases',rows)
    save('speed_groups',x.groupby(['group','turn','pattern','mode']).agg(n=('seed','size'),passed=('passed','sum'),**{v:(v,'mean') for v in 'rms_cm peak_cm avg_speed avg_ref lead_speed lead_ref full mid low switches slow_early saturated slew_share elapsed_s p99_ms'.split()}).reset_index())
def trials():
    import tables10
    x=pd.concat([tab(k+'_cases') for k in ALL],ignore_index=True)
    e=pd.concat([tab(k+'_overruns') for k in ALL if (S/(k+'_overruns.csv')).exists()])
    assert len(e)==sum(x.over200) and sum(e.row>21)==sum(x.over_hot)
    save('overruns',e)
    r=pd.concat([tab(k+'_records') for k in ALL],ignore_index=True)
    assert len(x)==len(r)
    x['checked']=r['checked'];x['n']=1;x['windows']=x.rms620.notna().astype(int)
    x['phase']=np.select([x.cohort.isin(tables10.DEV),x.cohort.isin(['review','plusreview']),x.cohort.str.startswith(('safe','redo'))],['development','old','speed_review'],default='study')
    c='n complete ticks planned_exits observed_windows retained joint checked fail over200 over_hot windows'.split()
    y=x.groupby(['phase','cohort'])[c].sum().reset_index()
    save('totals',y)
    print('total',x[c].sum().to_dict())
if __name__=='__main__':trials();examine()
