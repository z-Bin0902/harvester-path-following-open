"""Independent reconstruction from causal measured samples and delivered actions."""
from data5 import *
from scipy.signal import lfilter
RIDGE=np.diag([.012,.012,.012,.004,.004,.035])
EXT=np.diag(np.r_[np.diag(RIDGE),[.05]*5,.5])
FAST=np.diag([.10]*5+[5.])
CASES={'anchor','adaptive','context','short','aligned','read'}
def inputs(t):
    z=np.c_[t[:,47],t[:,46],(t[:,53]-t[:,52])/2]
    c=np.tanh((t[:,52:54].mean(1)-t[:,51])/.25)
    x=np.c_[z[:-1],t[:-1,15],t[:-1,11],np.ones(len(t)-1)]
    return x,np.diff(z,axis=0),c
def stats(x,y,g):
    a=x[:,:,None]*y[:,None,:]
    return a.cumsum(axis=0) if g==1 else lfilter([1],[1,-g],a,axis=0)
def fit(t,mode,idx):
    # t[i] sees transitions 0,...,i-1. x contains the delivered action on each transition.
    x,y,c=inputs(t);i=np.asarray(idx,dtype=int)
    legacy=mode in ('v4','freeze','r60','step')
    contextual=mode in CASES
    k=i//10*10
    if mode in ('freeze','r60','anchor','read'):k=np.minimum(k,300)
    if mode=='step':k=np.where(i<10,0,i)
    f=np.c_[x,x*c[:-1,None]] if contextual else x
    g=.989 if legacy or mode=='short' else 1.
    kk,rev=np.unique(k,return_inverse=True)
    G=stats(f,f,g)[kk-1];R=stats(f,y,g)[kk-1]
    prior=EXT if contextual else RIDGE
    w=np.linalg.solve(G+((g**kk if legacy else np.ones(len(kk)))[:,None,None]*prior),R)
    w[kk==0]=0;w=w[rev]
    slow=w[:,:6];slope=w[:,6:] if contextual else np.zeros_like(slow)
    bank=slow+c[i,None,None]*slope;delta=np.zeros_like(bank)
    if mode in ('adaptive','dual','batch','aligned','short','anchor','read'):
        j=i if mode!='batch' else k
        Gf=stats(x,x,.90)[j-1];Bf=stats(x,y,.90)[j-1]
        ref=stats(x,f,.90)[j-1]@w if mode=='aligned' else Gf@bank
        delta=np.linalg.solve(Gf+FAST,Bf-ref);delta[j==0]=0
        if mode=='read':delta[i>300]=0
    deploy=bank+delta;deploy[i<10]=0
    return deploy,slow,slope,bank,delta,c[i]
def flat(w):return w.transpose(0,2,1).reshape(len(w),18)
def audit_model(q,d):
    if q['variant'] in ('fixed','mhe'):return
    m=q['mode'] if q['rule']=='v4' else q['rule']
    t=d['trace'];idx=np.arange(len(t))
    deploy,_,slope,bank,delta,c=fit(t,m,idx)
    close(flat(deploy),d['paramsLog'][:,:18],2e-8)
    if q['rule']!='v4':
        mem=d['memoryLog']
        close(mem[:,:18],flat(bank),2e-8);close(mem[:,18:36],flat(delta),2e-8)
        if m in CASES:close(mem[:,36:54],flat(slope),2e-8)
        close(mem[:,54],c if m!='step' else c[0]);eq(mem[:,56:],t[:,[1,0]])
        count={'long':idx*0,'context':idx*0,'step':np.maximum(0,idx-9),'batch':idx//10,'read':np.minimum(300,idx)}.get(m,idx)
        eq(mem[:,55],count)
if __name__=='__main__':
    for group in sys.argv[1:]:
        for q in jobs(group):
            f=raw(q)
            if not f.with_name('outcome.json').exists():continue
            try:audit_model(q,load(f))
            except Exception:print(f);raise
        print('PASS',group)
