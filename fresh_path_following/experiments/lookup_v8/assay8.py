"""Frozen-memory tests. Predict first, then score using the same test starts.
No future measurements are used by the conditional forecast or gate."""
from predict8 import *
from retention import exam
def prior_weights(t,ix,z,u,prev,W):
    # V6 recent/long support, evaluated for arbitrary initial observations.
    unique,inv=np.unique(ix,return_inverse=True);x,_,_=inputs(t)
    f=np.c_[x,x*inputs(t)[2][:-1,None]]
    invG=np.linalg.inv(stats(f,f,1.)[unique-1]+EXT)
    history=x[unique[:,None]+np.arange(-10,0)[None,:]][inv]
    Z=z[:,:3];a=np.ones(len(ix));ctx=context(z);weights=[]
    for j in range(5):
        feat=np.c_[Z,u[:,j],prev,a];d=((u[:,j,None]-history[:,:,3])/.21)**2
        d+=((u[:,j,None]-prev[:,None]-history[:,:,3]+history[:,:,4])/.105)**2
        d+=((Z[:,2,None]-history[:,:,2])/.21)**2+((Z[:,0,None]-history[:,:,0])/.105)**2
        closest=np.exp(-.5*d.min(1));Q=np.c_[feat,feat*ctx[:,None]]
        lev=(mv(Q,invG[inv])*Q).sum(1)*(1-.9**ix)/.1
        weights.append((closest+lev)/(1+lev));prev=u[:,j];Z=Z+mv(feat,W)
    return np.stack(weights,1)
def forecasts(t,ix,z,u,prev,old,co,inv,A,D,C,prior,forecast_mid=None):
    """A is queried ONCE at measured start. D is identical under all readouts."""
    roll,mid,loc,h=rollout(z,u,prev,old,co,inv,mid=forecast_mid)
    v=roll[:,:,3];slip=roll[:,:5,4]-v[:,:5]
    ctx=np.tanh(slip/.25);b=A[:,None]+(ctx-ctx[:,:1])[:,:,None,None]*C[:,None]
    st=states(z,u,prev,A);full=states(z,u,prev,A+D)
    l=states(z,u,prev,b);s=states(z,u,prev,b+D[:,None])
    r=lat(roll,v)
    w0,*_=projection(lat(st,z[:,3,None]),lat(full,z[:,3,None]),r,h,prior)
    w,g,authority=projection(lat(l,v),lat(s,v),r,h,prior)
    mix=b+w[:,:,None,None]*D[:,None]
    local=mix+(loc-mix)/(1+h[:,:,None,None])
    paths={'startL':st,'startS':full,'stepL':l,'stepS':s,'coupled':roll[:,:,:3],
      'static':states(z,u,prev,A[:,None]+w0[:,:,None,None]*D[:,None]),
      'roll':states(z,u,prev,mix),'local':states(z,u,prev,local)}
    return paths,roll,w0,w,authority,h
def benchmark(q,d,steps):
    t=d['trace'];target=q['pattern'][1];pr=probe(q['route'],target,H/'runs/exam')
    cmd,nav,j,end,y,z,_=pr
    start=switches(q,d)[0];ix=start+steps
    a,D,C=memory(d,ix);coef,inv=identify14(t,ix);out=[]
    frozen=exam(pr,a+D)[:,0];bank=exam(pr,a)[:,0]
    b0=a[:,None]+(pr[-1][None,:,None,None]-d['memoryLog'][ix,54,None,None,None])*C[:,None]
    anchor=exam(pr,b0+D[:,None])[:,0]
    for k in range(0,len(ix),24):
        ids=np.repeat(np.arange(k,min(k+24,len(ix))),len(j));i=ix[ids]
        JJ=np.tile(j,len(np.unique(ids)));idx=JJ[:,None]+np.arange(5)
        u=cmd[idx];prev=cmd[JJ-1];old=np.full(len(i),2.)
        zm=np.c_[z[JJ],nav[JJ,3],nav[JJ,6:8].mean(1)]
        A=a[ids]+(context(zm)-d['memoryLog'][i,54])[:,None,None]*C[ids]
        reps=prior_weights(t,i,zm,u,prev,A+D[ids])
        paths,roll,_,_,_,lev=forecasts(t,i,zm,u,prev,old,coef[ids],inv[ids],A,D[ids],C[ids],reps)
        # The V5 lateral diagnostic uses measured reference speed for the integration only.
        vtest=nav[JJ[:,None]+np.arange(6),3];actual=np.tile(y,len(np.unique(ids)))
        def scores(errors):
            return np.sqrt((errors.reshape(-1,len(j))**2).mean(1))
        errors={k0:scores(100*(lat(v,vtest)-actual)) for k0,v in paths.items()}
        errors.update({'free_'+k0:scores(100*(lat(v,roll[:,:,3])-actual)) for k0,v in paths.items() if k0 in ['static','roll','local']})
        errors['blind_static']=scores(100*(lat(paths['static'],zm[:,3,None])-actual))
        errors['context_mae']=(abs(np.tanh((roll[:,:,4]-roll[:,:,3])/.25)-np.tanh((nav[JJ[:,None]+np.arange(6),6:8].mean(2)-vtest)/.25))).reshape(-1,len(j),6).mean((1,2))
        close(errors['startS'],anchor[np.unique(ids)],1e-7)
        for h,l in enumerate(np.unique(ids)):
            out.append(dict(key(q),target=target,steps=steps[l],sec=steps[l]/5,n=len(j),frozen=frozen[l],bank=bank[l],**{m:r[h] for m,r in errors.items()}))
    return out
def confirm(g):
    cols=['frozen','bank','startL','startS','stepL','stepS','static','roll','local','free_static','free_roll','free_local','blind_static','coupled'];out=[]
    for k,x in g.groupby(['cohort','mode','target','route','seed','pattern']):
        x=x.sort_values('steps');eq(x.steps.values,np.arange(101))
        for m in cols:
            v=x[m].values;good=(v<=5);t=np.flatnonzero(np.convolve(good[:51],np.ones(6),'valid')==6)
            step=t[0]+5 if len(t) else np.nan
            out.append(dict(zip(['cohort','mode','target','route','seed','pattern'],k),readout=m,confirmed=int(len(t)>0),
               steps=step,sec=step/5,at20=v[-1],pass20=int(good[-1]),maintained=int(good[30:].all()),n_pass=int(good[30:].sum()),area=v[30:].mean(),
               late=int(good[50:].all()),worst=v[30:].max()))
    return pd.DataFrame(out)
def study(cohort):
    table=[]
    for i,q in enumerate(jobs(cohort)):
        if set(q['pattern'])!=set('AB'):continue
        # Paired evidence for the main controller and the principal baselines.
        if q['mode'] not in ['joint','rateSlip','local','both','sync']:continue
        table.extend(benchmark(q,load(raw(q)),np.arange(101)))
        if i%28==0:print('Checkpoint',i,flush=True)
    x=save(cohort+'_bench',table);a=save(cohort+'_confirm',confirm(x))
    if cohort in ['test','follow']:
        old=tab('follow_proof' if cohort=='follow' else 'test_proof').query("event=='new'")
        ix=['route','pattern','seed','target','mode']
        test=a[a.readout=='frozen'].merge(old,on=ix,validate='1:1')
        assert len(test)==len(a)//a.readout.nunique();close(test.at20,test.s20,2e-7);close(test.sec,test.confirm_s)
    g=a.groupby(['target','mode','readout'])
    y=g.agg(n=('seed','size'),confirmed=('confirmed','sum'),sec=('sec','median'),steps=('steps','median'),pass20=('pass20','sum'),at20=('at20','mean'),stable=('maintained','sum'),stable10=('late','sum'),share=('n_pass','sum'),avg=('area','mean'),worst=('worst','mean')).reset_index()
    save(cohort+'_exam_groups',y)
    print(y.query("target=='B' and mode in ['rateSlip','local'] and readout in ['frozen','startS','static','roll','local','free_local']").round(3).to_string(index=False))
if __name__=='__main__':study(sys.argv[1] if len(sys.argv)>1 else 'test')
