"""Causal one-step response identification. No simulator state in the fit."""
from data7 import *
from scipy.signal import lfilter
def series(t):
    b=t[:,52:54].mean(1);mid=t[:,42:44].mean(1);u=t[:,15];v=t[:,51];old=np.r_[2.,mid[:-1]]
    z=np.c_[t[:,47],t[:,46],(t[:,53]-t[:,52])/2,v,b]
    return z,mid,u,old,t[:,11]
def driver(z,old):
    return old-z[:,4],np.diff(z[:,3],prepend=z[0,3])
def signal(z,old,kind):
    effort,dv=driver(z,old)
    if kind=='slip':return z[:,4]-z[:,3]
    if kind=='drive':return effort
    if kind=='none':return effort*0
    if kind=='bias':return effort-.45*dv
    if kind=='smooth':
        effort[0]=0
        return lfilter([.45],[1,-.55],effort-.45*dv)
    if kind=='lag':return lfilter([.45],[1,-.55],effort)
    if kind=='diff':return lfilter([.45],[1,-.55],old-z[:,3])
    if kind=='pair':
        return np.c_[signal(z,old,'smooth')/.03,signal(z,old,'lag')/.04]
    raise KeyError(kind)
def feats(z,u,prev,mid,old,order):
    base=np.c_[z[:,:3],u,prev,np.ones(len(z))]
    if order=='lateral':return base
    slip=z[:,4]-z[:,3];a=mid-z[:,3];b=old-z[:,3];x=np.c_[base,slip,a,b]
    if order=='linear':return x
    g=z[:,2]-z[:,0];y=u-prev
    if order=='drive':return np.c_[x,slip*g,abs(g)*g,abs(slip)*y,abs(g)*y]
    if order=='bend':return np.c_[x,x[:,:5]*np.abs(z[:,2,None]),slip[:,None]*x[:,:5]]
    if order=='quad':return np.c_[x,abs(g)[:,None]*x[:,:5],slip[:,None]*x[:,:5],g**2,slip**2]
    raise KeyError(order)
def rollout(init,U,prev,mid,old,coef,order,cov=None):
    n,b,nsteps=U.shape;Z=np.repeat(init,b,axis=0);k=np.repeat(coef,b,axis=0);u=np.repeat(prev,b);v=np.repeat(old,b);m=np.repeat(mid,b);h=np.zeros(n*b);p=h.copy();lev=np.zeros(n*b)
    for i in range(nsteps):
        a=U[:,:,i].ravel();X=feats(Z,a,u,m,v,order)
        if cov is not None:
            x=X.reshape(n,b,-1)
            lev+=((x@cov)*x).sum(2).ravel()/nsteps
        Y=Z+(X[:,None,:]@k).squeeze(1)
        h1=h+.1*(Z[:,0]+Y[:,0])
        p+=.1*(Z[:,3]*np.sin(h)+Z[:,1]*np.cos(h)+Y[:,3]*np.sin(h1)+Y[:,1]*np.cos(h1))
        h=h1;Z=Y;u=a;v=m
    return 100*p,Z,lev
def model(t,ix,U,kind='smooth',order='linear',width=.03,ridge=.01,post=True,decay=1.,prior=0.,detail=False):
    z,mid,u,old,prev=series(t);n=ix.max()
    X=feats(z[:n],u[:n],prev[:n],mid[:n],old[:n],order);Y=np.diff(z[:n+1],axis=0)
    R=signal(z,old,kind);R=R[:,None] if R.ndim==1 else R
    hist=R[1:n+1] if post else R[:n]
    G=(X[:,:,None]*np.c_[X,Y][:,None,:]).reshape(len(X),-1)
    D=np.diag(np.r_[[1]*5,5,[1]*(X.shape[1]-6)])*ridge
    if prior:
        whole=G.cumsum(0)[ix-1].reshape(len(ix),X.shape[1],-1)
        base=np.linalg.solve(whole[:,:,:-5]+D,whole[:,:,-5:])
    co=[];wt=[];cv=[]
    for s in range(0,len(ix),128):
        i=ix[s:s+128];who=np.arange(i.max())
        K=np.exp(-.5*np.sum(((hist[None,who]-R[i,None])/width)**2,2))
        K*=who[None,:]<i[:,None]
        if decay!=1:K*=decay**np.maximum(0,i[:,None]-1-who[None,:])
        normal=(K@G[who]).reshape(len(i),X.shape[1],-1)
        rhs=normal[:,:,-5:];gram=normal[:,:,:-5]
        if prior:
            add=D*prior/ridge
            co.append(np.linalg.solve(gram+add,rhs+add@base[s:s+len(i)]))
        else:co.append(np.linalg.solve(gram+D,rhs))
        if detail:cv.append(np.linalg.inv(gram+(add if prior else D)))
        wt.append(K.sum(1))
    coef=np.concatenate(co)
    p,y,lev=rollout(z[ix],U,prev[ix],old[ix],old[ix],coef,order,np.concatenate(cv) if detail else None)
    ans=p,y,coef,np.concatenate(wt)
    return (*ans,lev) if detail else ans


def coupled(t,ix,U,kind='smooth',order='bend'):
    return model(t,ix,U,kind,order,.03,.002,True,1.,.002,True)
