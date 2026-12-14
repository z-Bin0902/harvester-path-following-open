"""Hold the training history fixed, compare 2 x 2 readouts on the same independent starts."""
from data9 import *
from precheck9 import predict,coef9,projection,extend
from assay8 import prior_weights
def one(q,d):
    m=q['mode'];target=q['pattern'][1];pr=probe(q['route'],target,H/'runs/exam')
    cmd,nav,j,end,y,z,c=pr;assert len(j)==156
    t=d['trace'];start=switches(q,d)[0];ix=start+np.arange(101)
    A,D,C=memory(d,ix);fixed=exam(pr,A+D)[:,0]
    zp=np.c_[z,nav[:,3],nav[:,6:8].mean(1)]
    data={'fixed':fixed}
    for kind,blend,exact in [('base','sync','pure'),('twostep','history','direct')]:
        coeff,inv=coef9(t,ix,kind)
        out=[];full=[]
        for k in range(0,len(ix),16):
            ids=np.arange(k,min(k+16,len(ix)));v0=np.repeat(ids,len(j));jj=np.tile(j,len(ids))
            actions=cmd[jj[:,None]+np.arange(5)];z0=zp[jj];prev=cmd[jj-1];old=np.full(len(jj),2.)
            lag=extend(z0,zp[jj-1],np.c_[prev-cmd[jj-2],np.zeros(len(prev))],kind)
            U=coeff[v0];mid=np.full_like(actions,2.);r,_,lev,slip=predict(z0,lag,actions,prev,old,U,inv[v0],kind,mid=mid)
            vel=r[:,:,3];ctx=np.tanh(slip/.25);bank=A[v0,None]+(ctx-d['memoryLog'][ix[v0],54,None])[:,:,None,None]*C[v0,None]
            prior=prior_weights(t,ix[v0],z0,actions,prev,bank[:,0]+D[v0])
            l=lat(states(z0,actions,prev,bank),vel);s=lat(states(z0,actions,prev,bank+D[v0,None]),vel)
            R=lat(r,vel);w,_,_=projection(l,s,R,lev,prior)
            # Preserve the same candidate, including the predicted longitudinal trajectory.
            mix=bank+w[:,:,None,None]*D[v0,None];pred=np.empty((len(v0),6,3));pred[:,0]=z0[:,:3]
            for h in range(5):
                x=np.c_[pred[:,h],actions[:,h],prev,np.ones(len(v0))]
                term=np.c_[x,slip[:,h],2-vel[:,h],2-vel[:,h],x[:,:5]*slip[:,h,None],lag]
                delta=mv(x,mix[:,h]);localized=mv(term,U[:,:,:3])
                pred[:,h+1]=pred[:,h]+delta+(localized-delta)/(1+lev[:,h,None])
                if kind!='base':
                    lag=np.c_[pred[:,h+1,0]-pred[:,h,0],vel[:,h+1]-vel[:,h],actions[:,h]-prev,np.zeros(len(v0))]
                prev=actions[:,h]
            def score(v):return np.sqrt(((100*(v.reshape(len(ids),len(j))-y))**2).mean(1))
            full.extend(score(R));out.extend(score(lat(pred,vel)))
        data[blend]=np.asarray(out);data[exact]=np.asarray(full)
    rows=[];xs=pd.DataFrame(dict(key(q),target=target,sec=np.arange(101)/5,n=len(j),**data))
    for col,v in data.items():
        good=v<=5;hit=np.flatnonzero(np.convolve(good[:51],np.ones(6),'valid')==6);step=hit[0]+5 if len(hit) else np.nan
        rows.append(dict(key(q),target=target,readout=col,confirmed=int(len(hit)>0),steps=step,sec=step/5,pass20=int(good[-1]),at20=v[-1],
             maintained=int(good[30:].all()),mean620=v[30:].mean(),worst=v[30:].max()))
    return xs,rows
def test(k):
    x=[];rows=[]
    for q in jobs(k):
        if k!='short' and q['mode'] not in ('sync','direct'):continue
        d=load(path(q));series,table=one(q,d);x.append(series);rows.extend(table)
    save(k+'_bench',pd.concat(x));a=save(k+'_exam',rows)
    g=a.groupby(['mode','target','readout'])
    y=g.agg(n=('seed','size'),confirmed=('confirmed','sum'),sec=('sec','median'),steps=('steps','median'),pass20=('pass20','sum'),at20=('at20','mean'),stable=('maintained','sum'),mean620=('mean620','mean'),worst=('worst','mean')).reset_index()
    save(k+'_exam_groups',y)
    print(k,y[(y['mode']==y.readout)&y['mode'].isin(['sync','direct'])].round(3).to_string(index=False),flush=True)
if __name__=='__main__':
    for k in sys.argv[1:] or ('short','mirror','long'):test(k)
