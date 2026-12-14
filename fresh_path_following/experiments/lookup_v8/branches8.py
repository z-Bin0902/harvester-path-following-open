"""Open-loop 1 s forks on the real histories. Each question has the same five input steps for every predictor."""
from assay8 import forecasts,identify14,memory,lat,series
from data8 import *
from query6 import queries
def score(q):
    file=raw(q).with_name('actions.mat')
    d=load(raw(q));t=d['trace'];h=load(file)
    for name in ('route','cohort','pattern','scene','mode','seed','mirror'):assert h['job'][name]==q[name]
    a=h['ix'].astype(int)-1;i=np.repeat(a,8);b=np.tile(np.arange(8),len(a))
    g=d['gates'][h['turns'].astype(int)-1]
    stage=np.searchsorted(g[:,0],t[i,1],side='right')-1
    assert np.isin(stage,[0,1,2]).all()
    segment=np.select([t[i,1]>=g[stage,2],t[i,1]>=g[stage,1]],['out','arc'],'entry')
    plans=h['plan'];u=plans.reshape(-1,5)
    prev=t[i,11];close(h['common'],t[a-1,42:44].mean(1))
    for j,du in enumerate([-.105,-.0525,0,.0525,.105]):
        close(plans[:,j],np.clip(t[a,11,None]+np.arange(1,6)*du,-1.05,1.05))
    close(plans[:,5],d['supportLog'][a,16:21]);close(plans[:,6],d['stage1'][a,48:53]);close(plans[:,7],d['supportLog'][a,48:53])
    assert abs(u).max()<=1.05+2e-6 and abs(np.diff(np.c_[prev,u],axis=1)).max()<=.105+2e-6
    z,_,_,old,_=series(t);A,D,C=memory(d,i);coeff,cov=identify14(t,a)
    prior=queries(d,i,u)['both']
    paths,roll,w0,w,authority,h0=forecasts(t,i,z[i],u,prev,old[i],np.repeat(coeff,8,0),np.repeat(cov,8,0),A,D,C,prior)
    # No simulated outputs until all forecasts have been committed.
    R=lat(roll,roll[:,:,3]);old_v=t[i,51,None]
    fixed=lat(paths['static'],old_v);L=lat(paths['startL'],old_v);S=lat(paths['startS'],old_v)
    L2=lat(paths['stepL'],roll[:,:,3]);S2=lat(paths['stepS'],roll[:,:,3])
    prop=lat(paths['roll'],roll[:,:,3]);new=lat(paths['local'],roll[:,:,3])
    nav=d['rawNav'];res=h['out'].reshape(-1,5,8)[:,-1];psi=nav[i,2]
    truth=(res[:,1]-nav[i,1])*np.cos(psi)-(res[:,0]-nav[i,0])*np.sin(psi)
    pred=np.where(b<5,'grid',np.array(['proposal','stage1','final'])[np.maximum(0,b-5)])
    # Full short-term correction is judged relative to its own long endpoint.
    f=pd.DataFrame(dict(stage=np.array(['new_'+q['pattern'][1],'first','second'])[stage],part=segment,plan=pred))
    for label,v in [('static',fixed),('static_v',lat(paths['static'],roll[:,:,3])),('step',prop),('local',new),('coupled',R)]:
        f[label+'_sse']=((v-truth)*100)**2
    for tag,l,s in [('start',L,S),('dynamic',L2,S2)]:
        gain=(abs(truth-l)-abs(truth-s))*100;hat=(s-l)*(2*R-s-l)
        f[tag+'_bad']=gain<0;f[tag+'_hit']=(hat<=0)&(gain<0)
        f[tag+'_help']=gain>0;f[tag+'_reject']=(hat<=0)&(gain>0)
    f['n']=1
    y=f.groupby(['stage','part','plan']).sum().reset_index()
    for k,v in key(q).items():y[k]=v
    return y,dict(key(q),mat=str(file.relative_to(H)),sha256=sha(file),n=len(i),starts=len(a))
def study(k):
    rows=[];records=[]
    for j,q in enumerate(jobs(k)):
        x,r=score(q);rows.append(x);records.append(r)
        if (j+1)%24==0:print(k,j+1,flush=True)
    v=save(k+'_questions',pd.concat(rows));save(k+'_question_records',records)
    for cols,label in [(['mode','stage','plan'],''),(['mode','stage','plan','part'],'_part'),(['mode','stage','plan','route'],'_route'),(['mode','stage','plan','seed'],'_seed')]:
        keys=[n for n in v.columns if n.endswith(('_sse','_bad','_hit','_help','_reject'))]+['n']
        a=v.groupby(cols)[keys].sum().reset_index()
        for n in [c for c in a if c.endswith('_sse')]:a[n[:-4]+'_cm']=np.sqrt(a[n]/a.n)
        for tag in ['start','dynamic']:
            a[tag+'_recall']=a[tag+'_hit']/a[tag+'_bad'];a[tag+'_false']=a[tag+'_reject']/a[tag+'_help']
        save(k+'_forecast'+label,a)
    print('PASS',k,len(records),int(v.n.sum()),'fork trajectories',flush=True)
if __name__=='__main__':
    for k in (sys.argv[1:] or ['long','mirror','confirm','reversed']):study(k)
