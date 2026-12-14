"""Counterfactual 1 s driving test. One history, six feasible alternatives."""
from data6 import *
from query6 import queries
from matrix import A
def evaluate(d,q,f):
    h=load(f);t=d['trace'];a=h['ix'].astype(int)-1;v=d['rawNav'];i=np.repeat(a,6);b=np.tile(np.arange(6),len(a))
    eq(h['job']['route'],q['route']);eq(h['job']['seed'],q['seed']);eq(h['job']['pattern'],q['pattern'])
    # Rebuild measured-state queries BEFORE touching any simulated future outcomes.
    u=t[i,11];U=h['plan'].reshape(-1,5)
    eq(h['common'],t[a-1,42:44].mean(1));close(U[5::6],d['supportLog'][a,16:21])
    for j,du in enumerate([-.105,-.0525,0,.0525,.105]):
        close(U[j::6],np.clip(u[j::6,None]+du*np.arange(1,6),-1.05,1.05))
    info=queries(d,i,U);R=d['memoryLog'][i,:36].reshape(-1,2,3,6)
    T=np.c_[t[i,47],t[i,46],(t[i,53]-t[i,52])/2];pred={}
    for m in ['none','all','near','action','cover','both']:
        Z=T.copy();head=np.zeros(len(i));delta=head.copy();old=u.copy()
        for j in range(5):
            M=R[:,0]+info[m][:,j,None,None]*R[:,1]
            Y=Z+(M@np.c_[Z,U[:,j],old,np.ones(len(i))][:,:,None]).squeeze(-1)
            h1=head+.1*(Z[:,0]+Y[:,0])
            delta+=.1*(t[i,51]*(np.sin(head)+np.sin(h1))+Z[:,1]*np.cos(head)+Y[:,1]*np.cos(h1))
            head=h1;Z=Y;old=U[:,j]
        pred[m]=(delta,Z[:,0])
    res=h['out'].reshape(-1,5,8)[:,-1];psi=v[i,2]
    truth=(res[:,1]-v[i,1])*np.cos(psi)-(res[:,0]-v[i,0])*np.sin(psi)
    g=d['gates'][h['turns'].astype(int)-1];phase=(t[i,1]>=g[1,0]).astype(int);loc=t[i,1]
    label=np.select([b==5,b==2,U[:,-1]*u<0,abs(U[:,-1])<abs(u)],['proposal','hold','reverse','release'],'increase')
    out=pd.DataFrame(dict(route=q['route'],seed=q['seed'],pattern=q['pattern'],tick=i+1,stage=np.where(phase==1,'mature','new'),target=np.where(phase==1,'B',q['pattern'][1]),
        part=np.select([loc>=g[phase,2],loc>=g[phase,1]],['out','arc'],'entry'),sec=t[i,0],station=loc,branch=b,action=label,prev=u,u_end=U[:,-1],v=t[i,51],
        truth_cm=100*truth,yaw=res[:,5],ratio=info['ratio'].mean(1)))
    for m,(lat,r) in pred.items():
        out[m+'_cm']=100*(lat-truth);out[m+'_rad_s']=r-res[:,5];out[m+'_weight']=info[m].mean(1)
    out['benefit_cm']=abs(out.none_cm)-abs(out.all_cm);out['mat']=str(f.relative_to(H))
    return out
def pair_test(x):
    # One pair per unordered grid pair. Exclude proposals (not on the grid).
    base=x[x.branch<5]
    h=base.iloc[::5];i,j=np.triu_indices(5,1)
    adv=base.benefit_cm.to_numpy().reshape(-1,5)
    match=adv[:,i]-adv[:,j]
    rows=[]
    for m in ('near','action','cover','both'):
        w=base[m+'_weight'].to_numpy().reshape(-1,5);delta=w[:,i]-w[:,j]
        score=.5*(1+np.sign(delta*match))
        # Ties at machine precision count as half.
        score[(abs(delta)<1e-10)|(abs(match)<1e-10)]=.5
        pairs=(adv[:,i]*adv[:,j]<0)
        z=h[['route','pattern','seed','tick','part','stage','target']].copy()
        z['mode']=m;z['accuracy']=score.mean(1);z['n']=len(i);z['split']=pairs.sum(1);z['hit']=(score*pairs).sum(1)
        rows.append(z)
    z=pd.concat(rows);a=z.groupby(['stage','target','part','mode','route','seed','pattern']).agg(states=('n','size'),pairs=('n','sum'),accuracy=('accuracy','mean'),split=('split','sum'),hit=('hit','sum')).reset_index()
    save('action_rank_by_run',a)
    for name,cols in [('action_rank',['stage','target','mode']),('action_rank_part',['stage','target','part','mode'])]:
        v=z.groupby(cols).agg(states=('n','size'),pairs=('n','sum'),accuracy=('accuracy','mean'),split=('split','sum'),hit=('hit','sum')).reset_index()
        v['conditional']=v.hit/v.split;save(name,v)
def group(t,cols,name):
    z=t.groupby(cols)
    y=z.agg(n=('tick','size'),trips=('mat','nunique'),avg_benefit=('benefit_cm','mean'),helped=('benefit_cm',lambda v:(v>0).sum()),span=('ratio','median'))
    for m in ('all','none','near','action','cover','both'):
        for k in ['_cm','_rad_s']:y[m+k]=z[m+k].agg(rms)
        y[m+'_weight']=z[m+'_weight'].mean()
    return save(name,y.reset_index())
def main():
    rows=[]
    for q in jobs('longrun'):
        if q['mode']!=A:continue
        rows.append(evaluate(load(raw(q)),q,H/'runs/probe'/q['scene']/str(q['seed'])/'actions.mat'))
    x=pd.concat(rows,ignore_index=True);assert len(x)==6*x.groupby(['mat','tick']).ngroups
    save('action_predictions',x);pair_test(x)
    v=group(x,['stage','target','action'],'action_groups')
    group(x,['stage','target','part','action'],'action_segments')
    group(x,['stage','target','part','route','seed','pattern','action'],'action_by_run')
    group(x[x.action=='proposal'],['stage','target','part'],'proposal')
    print(len(x),len(x)//6)
    print(v[['stage','target','action','n','all_cm','none_cm','cover_cm','both_cm','cover_weight','both_weight']].round(2).to_string(index=False))
    print(tab('action_rank').query('mode=="both"').round(3))
if __name__=='__main__':main()
