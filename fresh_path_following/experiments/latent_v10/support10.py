"""Audit the amount of historic data available to projected steering states."""
from state10 import *
from retention import score_one
def evaluate(k):
    vals=[];visits=[];history=[]
    for q in jobs(k):
        m=q['mode'];p=q['pattern'];r=q['route']
        if m not in ['deep','trust']:continue
        d=load(path(q));t=d['trace'];ii=switches(q,d);i=ii[0]
        base=dict(key(q),source=k.removeprefix('plus'),target=p[1],scene=q['scene'])
        g=d['extended'];l=g[:,48:58];mature=np.arange(len(l))>=21
        for label,j in [('start',np.arange(i,i+20)),('four',np.arange(i+20,i+40)),('eight',np.arange(i+40,i+70)),('late',np.arange(i+70,i+101)),('first',None),('second',None)]:
            if j is None:
                if len(p)<4:continue
                gate=d['gates'][18+2*(p[0]=='B')+(label=='second')]
                j=np.flatnonzero((t[:,1]>=gate[2]-6.4)&(t[:,1]<gate[3]))
            assert mature[j].all() and np.isfinite(l[j]).all()
            a=1/(1+l[j]);w=a.cumprod(axis=1)
            vals.append(dict(base,phase=label,n=len(j),support6=w[:,5].mean(),support10=w[:,9].mean(),
                          med10=np.median(w[:,9]),local10=a[:,9].mean(),min10=w[:,9].min(),max_leverage=l[j,9].max(),
                          max_speed_error=np.abs(g[j,185]-g[j,9]).max(),slew=(abs(t[j,45])>=.104999).mean(),
                          correction=np.mean(abs(t[j,15]-g[j,32])),peak=peak(t[j,2]*100)))
        if k in ['pluslong','plusmirror','plusshort']:
            tests={c:probe(q['route'],c,H/'runs/exam') for c in 'AB'}
            if len(p)>3:
                deploy,slow,slope,*_=fit(t,q['rule'],ii);close(flat(deploy),d['paramsLog'][ii,:18],2e-8)
                for j,start in enumerate(ii):
                    test=tests[p[j+1]];long=slow[j,None,None]+test[-1][None,:,None,None]*slope[j,None]
                    visits.append(dict(base,visit=1+j//2,ground=p[j+1],long_cm=exam(test,long)[0,0],e6=rms(t[start:start+31,2]*100)))
            else:
                a,_,_=score_one(q,d,q['rule'],'own',tests);history.append(dict(a,mode=m))
    save(k+'_support',vals)
    if visits:save(k+'_visits',visits)
    if history:save(k+'_memory',history)
def summarize():
    x=pd.concat([tab(k+'_support') for k in names]);x.loc[x.phase.isin(['first','second']),'target']='B'
    y=x.groupby(['source','target','mode','phase']).agg(trips=('n','size'),ticks=('n','sum'),**{v:(v,'mean') for v in 'support6 support10 med10 local10 slew correction peak'.split()},max_leverage=('max_leverage','max'),max_speed_error=('max_speed_error','max')).reset_index()
    save('support',y)
    x=pd.concat([tab(k+'_visits').assign(group=k.removeprefix('plus')) for k in ['long','mirror','pluslong','plusmirror']])
    save('visits',x.groupby(['group','ground','visit','mode']).agg(n=('seed','size'),long_cm=('long_cm','mean'),e6=('e6','mean')).reset_index())
    x['initial']=x.pattern.str[0]
    save('visits_initial',x.groupby(['group','initial','ground','visit','mode']).agg(n=('seed','size'),long_cm=('long_cm','mean'),e6=('e6','mean')).reset_index())
    x=pd.concat([tab(k+'_memory') for k in ['short','plusshort']])
    save('memory',x.groupby(['mode','old']).agg(n=('seed','size'),before=('before_dy_cm','mean'),after=('after_dy_cm','mean'),change=('change_dy_cm','mean'),worse=('change_dy_cm',lambda z:(z>0).sum())).reset_index())
names=['load','short','long','mirror','confirm','plusload','plusshort','pluslong','plusmirror']
if __name__=='__main__':
    for k in sys.argv[1:] or names:
        evaluate(k);print(k,flush=True)
    if all((S/(k+'_support.csv')).exists() for k in names):summarize()
