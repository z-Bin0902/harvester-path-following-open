"""Reconstruct the online conditional model and velocity profile strictly from prefixes."""
from data9 import *
from screen9 import coef9,extend
from predict8 import projection,speedcheck
from query6 import queries
def spec(m):
    return ('twostep' if m in ('direct','history','smooth') else 'body' if m=='body' else 'base','filter' if m=='smooth' else 'raw',.03)
def predict(z,lag,u,prev,old,B,V,kind,pi=None,mid=None):
    n=len(z);a=np.empty((n,6,5));a[:,0]=z
    if mid is None:mid=np.zeros((n,5))
    lev=np.empty((n,5));sl=np.empty((n,5))
    if pi is not None:target,I,rho=pi
    for j in range(5):
        sl[:,j]=z[:,4]-z[:,3]
        if pi is not None:
            err=target-z[:,3]-np.maximum(0,sl[:,j])*rho
            I=np.clip(I+.045*err,-.24,.55)
            mid[:,j]=np.clip(old+np.clip(target+.48*err+I-old,-.09,.09),1.3,2.7)
        q=np.c_[features(z,u[:,j],prev,mid[:,j],old,None),lag]
        lev[:,j]=(mv(q,V)*q).sum(1)
        nxt=z+mv(q,B);lag=extend(nxt,z,np.c_[u[:,j]-prev,mid[:,j]-old],kind)
        a[:,j+1]=nxt;z=nxt;prev=u[:,j];old=mid[:,j]
    return a,mid,lev,sl
def inspect(q,d,ix):
    t=d['trace'];s=d['stage1'];f=d['supportLog'];m=q['mode'];r=d['lookup8'];z,mid,u,old,b=series(t);k=spec(m)
    coef,inv=coef9(t,ix,*k)
    lag=extend(z[ix],z[ix-1],np.c_[b[ix]-b[ix-1],old[ix]-old[ix-1]],k[0])
    plan=s[ix,48:53];pi=(d['additional'][ix,1],d['longitudinal'][ix-1,1],d['resources'][ix,5])
    a,M,h,sl=predict(z[ix],lag,plan,b[ix],old[ix],coef,inv,k[0],pi=pi)
    A,D,C=memory(d,ix);ctx=np.tanh(sl/.25)
    bank=A[:,None]+(ctx-ctx[:,:1])[:,:,None,None]*C[:,None]
    v=a[:,:,3];l=lat(states(z[ix],plan,b[ix],bank),v);y=lat(states(z[ix],plan,b[ix],bank+D[:,None]),v);p=lat(a,v)
    alt=queries(d,np.arange(21,len(t)),s[21:,48:64])['both']
    w,g,auth=projection(l,y,p,h,alt[ix-21,:5])
    check=np.c_[ctx,M,v[:,:5],sl,h,l,y,p,g,auth,abs(s[ix,48:64]-s[ix,16:32]).mean(1),abs(s[ix,32:48]-s[ix,48:64]).mean(1)]
    close(check,r[ix],3e-6);close(M[:,0],mid[ix]);close(w,f[ix,:5],1e-6)
    alt[:,:5]+=r[21:,29,None]*(r[21:,28,None]-alt[:,:5]);close(f[21:,:16],alt,2e-7)
    speedcheck(d,'sync');base=d['trackSpeed'][ix,:5]
    close(np.clip(base+(.5*(v[:,1:]+v[:,:-1])-base)/(1+h),.3,3.4),d['trackSpeed'][ix,5:],2e-7)
    return len(ix)
