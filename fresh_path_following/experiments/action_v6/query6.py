"""Independently reconstruct the causal support weights at a given control tick."""
from data6 import *
from identify import EXT
def queries(d,ix,U):
    t=d['trace'];x,y,c=inputs(t);prev=t[ix,11];z=np.c_[t[ix,47],t[ix,46],(t[ix,53]-t[ix,52])/2]
    model=d['paramsLog'][ix,:18].reshape(-1,3,6)
    X=np.c_[z,prev,prev,np.ones(len(ix))]
    F=np.empty(U.shape+(6,))
    for j in range(U.shape[1]):
        X[:,3]=U[:,j];F[:,j]=X
        X[:,:3]+=(model@X[:,:,None]).squeeze(-1);X[:,4]=X[:,3]
    hl=x[ix[:,None]+np.arange(-10,0)[None,:]];pu=hl[:,None,:,3];pdu=pu-hl[:,None,:,4]
    dist=((U[:,:,None]-pu)/.21)**2
    res={'near':np.exp(-.5*dist.min(2))}
    dist+=((U[:,:,None]-F[:,:,None,4]-pdu)/.105)**2
    res['action']=np.exp(-.5*dist.min(2))
    dist+=((F[:,:,None,2]-hl[:,None,:,2])/.21)**2+((F[:,:,None,0]-hl[:,None,:,0])/.105)**2
    res['cover']=np.exp(-.5*dist.min(2))
    Xc=np.c_[x,c[:-1,None]*x];G=stats(Xc,Xc,1.)[ix-1]+EXT
    Q=np.concatenate((F,F*c[ix,None,None]),axis=2)
    v=(Q*np.linalg.solve(G,Q.transpose(0,2,1)).transpose(0,2,1)).sum(2)
    ratio=v*((1-.9**ix[:,None])/.1)
    res['both']=(res['cover']+ratio)/(1+ratio)
    res['ratio']=ratio;res['all']=np.ones_like(U);res['none']=np.zeros_like(U)
    return res
def plans(q,d):
    t=d['trace'];s=d['supportLog'];m=q['mode']
    if m in ('mhe','fixed'):assert np.isnan(s).all();return
    s=s[21:];lam=s[:,:16];pl=s[:,16:32];assert np.isfinite(s).all()
    close(pl[:,0],t[21:,13],tol=2e-8);assert lam.min()>=0 and lam.max()<=1+1e-10
    for a in [pl,s[:,32:48],s[:,48:64]]:
        assert abs(a).max()<1.05+2e-6 and abs(np.diff(np.c_[t[21:,11],a],axis=1)).max()<=.105+2e-6
    close(s[:,32],s[:,48]);close(s[:,32],t[21:,15],2e-6)
    label=m.split('_')[0].replace('Free','')
    if label in ['both','cover','none','all']:
        expected=queries(d,np.arange(21,len(t)),pl)[label] if label in ('both','cover') else int(label=='all')
        close(lam,expected,2e-7)
    elif label in ['adaptive','v4','anchor','context','step','freeze']:eq(lam,1.)
