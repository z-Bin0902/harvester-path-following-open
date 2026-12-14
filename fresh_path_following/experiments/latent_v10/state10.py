"""Strictly causal identification. No field, payload, future response or simulated force."""
from data10 import *
from scipy.signal import lfilter
from precheck9 import inspect as older
from predict8 import speedcheck,projection,memory,states
from query6 import queries
RHO=np.repeat([.25,.5,.75],2)
ORIGINAL=('sync','pure','history','direct','repeat')
def bank10(belts,cmd):
    error=cmd[:len(belts)-1]-.5*(belts[1:]+belts[:-1])
    return np.vstack([np.zeros(6),np.hstack([lfilter([1-r],[1,-r],error,axis=0) for r in RHO[::2]])])
def steps(m):return 16 if m=='wide' else 10 if m in ('deep','deepTwice','fixed10','lateral','stop10','flat10','trust','reserve','recover') else 8 if m=='eight' else 5
def project(G,mode):
    n=len(G);eye=np.eye(6)
    if mode in ('drive','bank','global','twice','held'):w=eye
    elif mode in ('zero','blank','flat10'):w=eye[:,:0]
    elif mode in ('simple','single','fixed10'):w=eye[:,2:4]
    else:
        reg=np.eye(20)*.002;reg[5,5]=.01
        P=np.linalg.solve(G[:,:,:20]+reg,G[:,:,[24,24]]+G[:,:,[22,22]]*[-1,1])
        W=np.zeros((n,6,2))
        for side in (0,1):
            u=np.maximum(0,P[:,14+side:20:2,side])+.002;W[:,side::2,side]=u/u.sum(1,keepdims=True)
        return W
    return np.repeat(w[None],n,axis=0)
def identify(t,ix,mode):
    z,m,u,old,b=series(t);n=max(ix)
    h=bank10(t[:n+1,52:54],t[:n,42:44]);g=signal(z[:n+1],old[:n+1],'smooth')
    x=np.c_[features(z[:n],u[:n],b[:n],m[:n],old[:n],None),h[:n]]
    xy=(x[:,:,None]*np.c_[x,np.diff(z[:n+1],axis=0)][:,None,:]).reshape(n,-1)
    gram=xy.cumsum(0)[ix-1].reshape(-1,20,25);W=project(gram,mode)
    E=np.zeros((len(ix),20,14+W.shape[2]));E[:,:14,:14]=np.eye(14);E[:,14:,14:]=W
    Q=E.swapaxes(1,2);R=np.eye(E.shape[-1])*.002;R[5,5]=.01
    prior=np.linalg.solve(Q@gram[:,:,:20]@E+R,Q@gram[:,:,20:])
    j=np.arange(n);weight=np.exp(-.5*((g[1:][None,:]-g[ix,None])/.03)**2)
    if mode=='global':weight[:]=1.
    wt=weight*(j[None,:]<ix[:,None]);total=(wt@xy).reshape(len(ix),20,25)
    inv=np.linalg.inv(Q@total[:,:,:20]@E+R)
    return E@inv@(Q@total[:,:,20:]+R@prior), E@inv@Q, h[ix], W
def roll(z,h,u,prev,old,B,V,mode,pi=None,mid=None):
    a=np.empty((len(z),1+u.shape[1],5));a[:,0]=z
    if mid is None:mid=np.zeros_like(u)
    sig=[];obs=[h];lev=[];effects=[]
    if pi is not None:target,I,rho=pi
    for j in range(u.shape[1]):
        s=z[:,4]-z[:,3];sig.append(s)
        if pi is not None:
            err=target-z[:,3]-np.maximum(0,s)*rho;I=np.clip(I+.045*err,-.24,.55)
            mid[:,j]=np.clip(old+np.clip(target+.48*err+I-old,-.09,.09),1.3,2.7)
        q=np.c_[features(z,u[:,j],prev,mid[:,j],old,None),h]
        if V is not None:lev.append((mv(q,V)*q).sum(1))
        nxt=z+mv(q,B);a[:,j+1]=nxt
        effects.append(np.c_[mv(h,B[:,14:])[:,[0,3]],nxt])
        if mode not in ['static','held','stop10']:
            c=mid[:,j]-.5*(z[:,4]+nxt[:,4]);d=u[:,j]-.5*(z[:,2]+nxt[:,2])
            h=h*RHO+(1-RHO)*np.tile(np.c_[c-d,c+d],(1,3))
        obs.append(h);z=nxt;prev=u[:,j];old=mid[:,j]
    return a,mid,np.array(lev).T,np.array(sig).T,np.hstack(effects),np.stack(obs,1)
def inspect(q,d,ix):
    m=q['mode'];t=d['trace']
    assert np.isfinite(d['truthForce']).all() and d['truthForce'].shape==(len(t),2)
    eq(d['truthForce'][0],0.)
    if m in ORIGINAL:return older(q,d,ix)
    B,inv,h,W=identify(t,ix,m);z,mid,u,old,b=series(t)
    if m in ['twice','repeatObs','coupledTwice']:
        # Second pass has a new steering plan. It is not logged separately in development.
        speedcheck(d,'sync');return 0
    s=d['stage1'];f=d['supportLog'];r=d['lookup8'];plan=s[ix,48:53]
    pi=(d['additional'][ix,1],d['longitudinal'][ix-1,1],d['resources'][ix,5])
    a,M,L,sl,log,obs=roll(z[ix],h,plan,b[ix],old[ix],B,inv,m,pi=pi)
    if 'extended' in d:
        e=d['extended'][ix];N=steps(m);plan=e[:,32:32+N]
        if m!='deepTwice':eq(e[:,32:48],s[ix,48:64])
        a,M,L,sl,log,obs=roll(z[ix],h,plan,b[ix],old[ix],B,inv,m,pi=pi)
        np.testing.assert_allclose(log,e[:,64:64+7*N],atol=3e-6,rtol=1e-8)
        np.testing.assert_allclose(L,e[:,48:48+N],atol=3e-6,rtol=1e-8);avg=.5*(a[:,1:,3]+a[:,:-1,3])
        np.testing.assert_allclose(avg,e[:,176:176+N],atol=2e-6,rtol=1e-8)
        speed=e[:,:16].copy();n=5 if m=='lateral' else N
        speed[:,:n]=np.clip(speed[:,:n]+(avg[:,:n]-speed[:,:n])/(1+L[:,:n]),.3,3.4)
        if m in ('trust','reserve','recover'):speed[:,5:10]=np.clip(e[:,5:10]+(avg[:,5:10]-e[:,5:10])*np.cumprod(1/(1+L),axis=1)[:,5:10],.3,3.4)
        close(e[:,:16] if m=='lateral' else speed,e[:,16:32],3e-6);close(speed[:,:5],d['trackSpeed'][ix,5:],2e-7)
        log=log[:,:35];sl=sl[:,:5];L=L[:,:5];M=M[:,:5];a=a[:,:6];plan=plan[:,:5]
        if m=='deepTwice':s=s.copy();s[21:,48:64]=d['extended'][21:,32:48];s[21:,32:48]=d['extended'][21:,192:208]
    close(log,d['latent'][ix],2e-6)
    A,D,C=memory(d,ix);ctx=np.tanh(sl/.25);bank=A[:,None]+(ctx-ctx[:,:1])[:,:,None,None]*C[:,None]
    v=a[:,:,3];l=lat(states(z[ix],plan,b[ix],bank),v);y=lat(states(z[ix],plan,b[ix],bank+D[:,None]),v);p=lat(a,v)
    alt=queries(d,np.arange(21,len(t)),s[21:,48:64])['both']
    w,g,auth=projection(l,y,p,L,alt[ix-21,:5])
    check=np.c_[ctx,M,v[:,:5],sl,L,l,y,p,g,auth,abs(s[ix,48:64]-s[ix,16:32]).mean(1),abs(s[ix,32:48]-s[ix,48:64]).mean(1)]
    close(check,r[ix],3e-6);close(M[:,0],mid[ix]);close(w,f[ix,:5],1e-6)
    alt[:,:5]+=r[21:,29,None]*(r[21:,28,None]-alt[:,:5]);close(f[21:,:16],alt,2e-7)
    speedcheck(d,'sync');base=d['trackSpeed'][ix,:5]
    close(np.clip(base+(.5*(v[:,1:]+v[:,:-1])-base)/(1+L),.3,3.4),d['trackSpeed'][ix,5:],2e-7)
    return len(ix)
