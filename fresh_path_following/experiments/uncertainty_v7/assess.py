"""Predict the consequences of hypothetical actions using observations through this tick only."""
from data7 import *
from witness import coupled
from reduced import reduced
from risk6 import measured,predict
from query6 import queries
import predict6
predict6.H=H  # relative paths in the log only
SCORES=['weight','transport','pooled','linear','response','used']
def combine(d,ix,u,w):
    t=d['trace'];C=d['memoryLog'][ix,:36].reshape(-1,2,3,6)
    old=t[ix,11];Z=np.c_[t[ix,47],t[ix,46],(t[ix,53]-t[ix,52])/2]
    h=np.zeros(len(ix));s=h.copy();v=t[ix,51]
    for j in range(5):
        W=C[:,0]+w[:,j,None,None]*C[:,1]
        Y=Z+(W@np.c_[Z,u[:,j],old,np.ones(len(ix))][:,:,None]).squeeze(-1)
        h1=h+.1*(Z[:,0]+Y[:,0])
        s+=.1*(v*(np.sin(h)+np.sin(h1))+Z[:,1]*np.cos(h)+Y[:,1]*np.cos(h1))
        h=h1;Z=Y;old=u[:,j]
    return 100*s
def one(q):
    d=load(raw(q));f=raw(q).with_name('actions.mat');h=load(f);t=d['trace']
    assert h['job']['mode']==q['mode']
    ix=h['ix'].astype(int)-1;I=np.repeat(ix,6);U=h['plan'];u=U.reshape(-1,5)
    # No future states or labels in predictor inputs.
    _,L,D=measured(d,I,u);info=queries(d,I,u);w=info['both']
    old=predict(d,f)
    R,_,_,mass,lev=coupled(t,ix,U)
    pooled=coupled(t,ix,U,'none')[0]
    linear=coupled(t,ix,U,'smooth','linear')[0]
    p=np.clip((R-L)*D/(D**2+np.finfo(float).eps*1e4),0,1)
    gain=D**2/(D**2+1+lev)
    a=w+gain[:,None]*(p[:,None]-w)
    new=combine(d,I,u,a);base=combine(d,I,u,w)
    if q['cohort']=='repeat':
        alt,_,_,_,lev2=reduced(t,ix,U)
        p2=np.clip((alt-L)*D/(D**2+np.finfo(float).eps*1e4),0,1)
        a2=w+(D**2/(D**2+1+lev2))[:,None]*(p2[:,None]-w)
        new2=combine(d,I,u,a2)
    if q['mode']=='rateSlip':
        close(alt[5::6],100*d['decision'][ix,2],3e-6)
        close(a2[5::6],d['supportLog'][ix,:5],3e-7)
    else:close(R[5::6],100*d['decision'][ix,2],3e-6)
    if q['mode']=='rate':close(a[5::6],d['supportLog'][ix,:5],3e-7)
    # Only now compute labels, from untouched simulation branches.
    x=predict6.evaluate(d,q,f);x['history']=q['mode']
    close(L,x.none_cm+x.truth_cm,2e-7);close(D,x.all_cm-x.none_cm,2e-7);close(base-x.truth_cm,x.both_cm,2e-7)
    x['weight']=w.mean(1)-.5;x['transport']=old['transport']
    for name,y in [('response',R),('pooled',pooled),('linear',linear),('used',new)]:
        x[name]=2*D*(y-L)-D*D
        x[name+'_cm']=y-x.truth_cm
    if q['cohort']=='repeat':
        for name,y in [('slip',alt),('used2',new2)]:
            x[name]=2*D*(y-L)-D*D
            x[name+'_cm']=y-x.truth_cm
        x['margin2_cm']=abs(alt-L-.5*D)/np.sqrt(1+lev2)
    x['margin_cm']=abs(R-L-.5*D)/np.sqrt(1+lev)
    x['difference_cm']=D;x['gain']=gain;x['leverage']=lev;x['recent']=a.mean(1)
    x['elapsed']=(I-np.where(x.stage=='new',ix[0],I[x.stage=='mature'].min()))/5
    rec=dict(key(q),states=len(ix),mat=str(f.relative_to(H)),sha256=sha(f))
    return x,rec
def tally(x):
    y=x[x.branch<5];base=y.iloc[::5];i,j=np.triu_indices(5,1);b=y.benefit_cm.to_numpy().reshape(-1,5)
    split=b[:,i]*b[:,j]<0;large=split&(abs(b[:,i])>1)&(abs(b[:,j])>1)
    out=[]
    for m in SCORES:
        u=y[m].to_numpy().reshape(-1,5);adv=b[:,i]-b[:,j];gap=u[:,i]-u[:,j]
        acc=.5+.5*np.sign(adv*gap);acc[(abs(gap)<1e-10)|(abs(adv)<1e-10)]=.5
        r=base[['history','route','seed','pattern','stage','target','part','tick']].copy()
        r['score']=m;r['pairs']=split.sum(1);r['hits']=(split*acc).sum(1);r['large']=large.sum(1);r['hits1']=(large*acc).sum(1)
        r['overall_hits']=acc.sum(1);r['n']=10;out.append(r)
    return pd.concat(out)
def signs(x,cols):
    rows=[]
    for k,g in x.groupby(cols,observed=True):
        b=g.benefit_cm.to_numpy()
        for z in (0,1):
            pos=b>z;neg=b<-z
            for m in SCORES:
                s=g[m].to_numpy()
                hit=int(((s<=0)&neg).sum());miss=int(((s<=0)&pos).sum())
                rows.append(dict(zip(cols,k),score=m,min_cm=z,n=int(pos.sum()+neg.sum()),harm=int(neg.sum()),caught=hit,recall=hit/neg.sum() if neg.any() else np.nan,help=int(pos.sum()),rejected=miss,reject=miss/pos.sum() if pos.any() else np.nan,accuracy=(hit+pos.sum()-miss)/max(1,(pos.sum()+neg.sum()))))
    return rows
def main(group='longrun'):
    global SCORES
    extra=group=='repeat'; pre='repeat_' if extra else ''
    SCORES=['weight','transport','pooled','linear','response','used']+(['slip','used2'] if extra else [])
    rows=[];records=[]
    for j,q in enumerate(jobs(group)):
        x,rec=one(q);rows.append(x);records.append(rec)
        if j%8==7:print('Replayed',j+1,flush=True)
    x=pd.concat(rows,ignore_index=True);save(pre+'action_records',records)
    assert 6*x.groupby(['mat','tick']).ngroups==len(x)
    keep='history route seed pattern stage target part tick elapsed station branch action prev u_end truth_cm none_cm all_cm both_cm response_cm pooled_cm linear_cm used_cm benefit_cm difference_cm margin_cm leverage gain recent'.split()+SCORES
    if extra:keep+=['slip_cm','used2_cm','margin2_cm']
    save(pre+'actions',x[keep]);pairs=tally(x);z=x[x.branch<5].copy()
    margin=z.margin2_cm if extra else z.margin_cm
    z['confidence']=np.select([margin<.25,margin<1],['<0.25','0.25-1'],'>=1')
    z['segment']=pd.cut(z.elapsed,[-.1,2,6,20,np.inf],labels=['0-2','2-6','6-20','20+'])
    h=['history','stage','target']
    for keys,label in [([],''),(['part'],'_part'),(['route','seed','pattern'],'_by_run'),(['route'],'_route'),(['seed'],'_seed')]:
        v=pairs.groupby(h+['score']+keys).agg(states=('tick','size'),pairs=('pairs','sum'),hits=('hits','sum'),large=('large','sum'),hits1=('hits1','sum'),total=('n','sum'),overall_hits=('overall_hits','sum')).reset_index()
        v['accuracy']=v.hits/v.pairs;v['accuracy1']=v.hits1/v.large;v['overall']=v.overall_hits/v.total
        save(pre+'rank'+label,v);save(pre+'sign'+label,signs(z,h+keys))
    for col in ['confidence','segment','action']:save(pre+'sign_'+col,signs(z,h+[col]))
    save(pre+'sign_proposal',signs(x[x.branch==5],h))
    for y,k,keys in [(z,'',[]),(z,'_part',['part']),(x,'_action',['action']),(x[x.branch==5],'_proposal',[])]:
        g=y.groupby(h+keys);v=g['none_cm all_cm both_cm response_cm pooled_cm linear_cm used_cm'.split()+(['slip_cm','used2_cm'] if extra else [])].agg(rms)
        v['n']=g.size();v['gain']=g.gain.mean();v['recent']=g.recent.mean();save(pre+'forecast'+k,v.reset_index())
    print('PASS action states',len(x)//6,'branches',len(x))
if __name__=='__main__':
    for k in (sys.argv[1:] or ['longrun','repeat']):main(k)
