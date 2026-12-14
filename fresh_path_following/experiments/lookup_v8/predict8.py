"""Independent reconstruction in SI units. Query inputs are measured prefixes and proposed controls."""
from data8 import *
from witness import series,signal
from reduced import features
from query6 import queries
from scipy.signal import lfilter
def mv(x,B):return (x[:,None,:]@B)[:,0]
def context(z):return np.tanh((z[:,4]-z[:,3])/.25)
def identify14(t,ix):
    z,m,u,old,b=series(t);n=int(max(ix))
    x=features(z[:n],u[:n],b[:n],m[:n],old[:n],None)
    xy=(x[:,:,None]*np.c_[x,np.diff(z[:n+1],axis=0)][:,None,:]).reshape(n,-1)
    g=signal(z,old,'smooth')
    reg=np.diag([1]*5+[5]+[1]*8)*.002
    G=xy.cumsum(0)[ix-1].reshape(len(ix),14,-1)
    whole=np.linalg.solve(G[:,:,:14]+reg,G[:,:,14:]);part=[]
    for a in range(0,len(ix),128):
        i=ix[a:a+128];j=np.arange(i.max())
        k=np.exp(-.5*((g[j+1][None,:]-g[i,None])/.03)**2)*(j[None,:]<i[:,None])
        part.append(k@xy[j])
    h=np.vstack(part).reshape(len(ix),14,-1)
    inv=np.linalg.inv(h[:,:,:14]+reg)
    return inv@(h[:,:,14:]+reg@whole),inv
def memory(d,i):
    mem=d['memoryLog'][i,:54].reshape(-1,3,3,6).transpose(0,1,3,2)
    return mem[:,0],mem[:,1],mem[:,2]
def lat(y,v):
    a=np.c_[np.zeros(len(y)),(.1*(y[:,1:,0]+y[:,:-1,0])).cumsum(1)]
    f=v*np.sin(a)+y[:,:,1]*np.cos(a)
    return .1*(f[:,1:]+f[:,:-1]).sum(1)
def states(z,u,prev,W):
    n=len(z);a=np.empty((n,6,3));a[:,0]=z[:,:3];b=np.ones(n)
    for j in range(5):
        x=np.c_[a[:,j],u[:,j],prev,b]
        a[:,j+1]=a[:,j]+mv(x,W if W.ndim==3 else W[:,j])
        prev=u[:,j]
    return a
def rollout(z,u,prev,old,B,inv,pi=None,mid=None):
    n=len(z);a=np.empty((n,6,5));a[:,0]=z
    mid=np.broadcast_to(old[:,None],(n,5)).copy() if mid is None else mid.copy()
    loc=np.empty((n,5,6,3));lev=np.empty((n,5))
    if pi is not None:target,I,rho=pi
    for j in range(5):
        s=z[:,4]-z[:,3]
        if pi is not None:
            err=target-z[:,3]-np.maximum(0,s)*rho
            I=np.clip(I+.045*err,-.24,.55)
            mid[:,j]=np.clip(old+np.clip(target+.48*err+I-old,-.09,.09),1.3,2.7)
        q=features(z,u[:,j],prev,mid[:,j],old,None)
        lev[:,j]=(mv(q,inv)*q).sum(1)
        loc[:,j,:5]=B[:,:5,:3]+s[:,None,None]*B[:,9:,:3]
        loc[:,j,5]=B[:,5,:3]+mv(q[:,6:9],B[:,6:9,:3])
        a[:,j+1]=z+mv(q,B);z=a[:,j+1];prev=u[:,j];old=mid[:,j]
    return a,mid,loc,lev
def projection(L,S,R,lev,prior):
    diff=S-L;g=np.clip(diff*(R-L)/(diff**2+np.finfo(float).eps),0,1)
    authority=diff**2/(diff**2+.01**2*(1+lev.mean(1)))
    return prior+authority[:,None]*(g[:,None]-prior),g,authority
def inspect(q,d,ix):
    m=q['mode'];t=d['trace'];r=d['lookup8'];s=d['stage1'];final=d['supportLog']
    assert np.isnan(r[:21]).all()
    if m in ['rate','rateSlip','joint']:
        assert np.isnan(r).all();close(s[21:],final[21:],2e-7)
        return 0
    z,mid,u,old,prev=series(t);B,inv=identify14(t,ix)
    plan=s[:,16:32] if m=='query' else s[:,48:64]
    Q=plan[ix,:5];A,D,C=memory(d,ix);G=D
    pi=(d['additional'][ix,1],d['longitudinal'][ix-1,1],d['resources'][ix,5])
    roll,mm,loc,h=rollout(z[ix],Q,prev[ix],old[ix],B,inv,pi)
    slip=roll[:,:5,4]-roll[:,:5,3];ctx=np.tanh(slip/.25);delta=ctx-ctx[:,:1]
    if m=='refine':delta*=0
    bank=A[:,None]+delta[:,:,None,None]*C[:,None]
    if m=='center':
        x=inputs(t)[0];gf=stats(x,x,.9)[ix-1]
        J=np.linalg.solve(gf+FAST,gf@C)
        G=D[:,None]-delta[:,:,None,None]*J[:,None]
    else:G=G[:,None]
    v=roll[:,:,3];l=lat(states(z[ix],Q,prev[ix],bank),v);f=lat(states(z[ix],Q,prev[ix],bank+G),v);p=lat(roll,v)
    alt=queries(d,np.arange(21,len(t)),plan[21:])['both']
    w,g,auth=projection(l,f,p,h,alt[ix-21,:5])
    check=np.c_[ctx,mm,v[:,:5],slip,h,l,f,p,g,auth,abs(s[ix,48:64]-s[ix,16:32]).mean(1),abs(s[ix,32:48]-s[ix,48:64]).mean(1)]
    close(check,r[ix],1e-6)
    if m=='sync':
        p0=d['trackSpeed'][ix,:5]
        close(np.clip(p0+(.5*(v[:,1:]+v[:,:-1])-p0)/(1+h),.3,3.4),d['trackSpeed'][ix,5:],2e-7)
    if m=='query':close(final[21:,:16],s[21:,:16],2e-7)
    else:
        alt[:,:5]+=r[21:,29,None]*(r[21:,28,None]-alt[:,:5])
        close(final[21:,:16],alt,2e-7)
    assert np.isfinite(r[21:]).all()
    return len(ix)

def speedcheck(d,m):
    a=d['trackSpeed'];t=d['trace'];n=len(t)
    ix=np.arange(21,n);v=t[ix,51]
    hist=t[np.maximum(0,ix[:,None]-np.arange(26)),51]
    B=d['paramsLog'][ix,36:44];target=d['additional'][ix,1]
    bias=d['resources'][ix,1]*d['resources'][ix,5];slope=d['additional'][ix,2]
    setpoint=np.c_[np.full(len(ix),2.),target]
    I=d['longitudinal'][ix-1,1,None];mid=d['longitudinal'][ix-1,0,None];dV=np.zeros(len(ix))
    speed=[]
    for j in range(5):
        delta=np.clip((B*(hist[:,[0,1,3,6,10,15,20,25]]-2)).sum(1),-.13,.13)
        nxt=np.clip(hist[:,0]+delta,1,3);base=.5*(hist[:,0]+nxt)
        vel=np.c_[v,v+dV]+bias[:,None];I=np.clip(I+.045*(setpoint-vel),-.24,.55)
        mid=np.clip(mid+np.clip(setpoint+.48*(setpoint-vel)+I-mid,-.09,.09),1.3,2.7)
        change=dV+slope*(mid[:,1]-mid[:,0]-dV)
        speed.append(np.clip(base+.5*(dV+change),.3,3.4))
        v=2*base-v;dV=change;hist=np.c_[nxt,hist[:,:-1]]
    base=np.column_stack(speed);close(a[ix,:5],base,2e-7)
    if m!='sync':eq(a[ix,5:],a[ix,:5]);return
    r=d['lookup8'][ix];old=r[:,10:15]
    pred=base[:,:4]+(.5*(old[:,1:]+old[:,:-1])-base[:,:4])/(1+r[:,20:24])
    close(a[ix,5:9],np.clip(pred,.3,3.4),2e-7)
    assert np.isfinite(a[ix]).all() and a[ix,5:].min()>=.3 and a[ix,5:].max()<=3.4

