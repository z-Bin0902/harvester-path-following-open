"""Fixed held-out actions and initial states. No test samples fed back into any trip."""
from common import *
from state10 import series,signal,bank10,features,project,roll,lat
def identify(t,ix,mode):
    # Independent implementation in batch form. Truncate both normal equations
    # for the freeze arm. Query them using the new, measured context.
    z,m,u,old,b=series(t);n=max(ix);end=np.minimum(ix,300) if mode=='freeze' else ix
    h=bank10(t[:n+1,52:54],t[:n,42:44]);g=signal(z[:n+1],old[:n+1],'smooth')
    j=np.arange(max(end));x=np.c_[features(z[j],u[j],b[j],m[j],old[j],None),h[j]]
    xy=(x[:,:,None]*np.c_[x,z[j+1]-z[j]][:,None,:]).reshape(len(j),-1)
    gram=xy.cumsum(0)[end-1].reshape(-1,20,25);W=project(gram,'flat10' if mode=='nomemory' else 'deep')
    E=np.zeros((len(ix),20,14+W.shape[2]));E[:,:14,:14]=np.eye(14);E[:,14:,14:]=W
    Q=E.swapaxes(1,2);R=np.eye(E.shape[-1])*.002;R[5,5]=.01
    prior=np.linalg.solve(Q@gram[:,:,:20]@E+R,Q@gram[:,:,20:])
    wt=np.exp(-.5*((g[j+1][None,:]-g[ix,None])/.03)**2)*(j[None,:]<end[:,None])
    total=(wt@xy).reshape(len(ix),20,25)
    inv=np.linalg.inv(Q@total[:,:,:20]@E+R)
    return E@inv@(Q@total[:,:,20:]+R@prior), E@inv@Q, h[ix]
def verify(d,ix,mode,B,V,h):
    t=d['trace'];z,m,u,old,b=series(t)
    act=d['stage1'][ix,48:58];aux=d['resources'];tr=d['additional'][ix,1]
    pi=tr,d['longitudinal'][ix-1,1],aux[ix,5]
    result,mid,lev,sig,dbg,_=roll(z[ix],h,act,b[ix],old[ix],B,V,'deep',pi)
    f=d['extended'][ix]
    np.testing.assert_allclose(lev,f[:,48:58],rtol=2e-8,atol=3e-6);np.testing.assert_allclose(dbg,f[:,64:134],rtol=2e-8,atol=3e-6)
    velocity=.5*(result[:,1:,3]+result[:,:-1,3])
    np.testing.assert_allclose(velocity,f[:,176:186],rtol=2e-8,atol=3e-6)
    w=1/(1+np.maximum(0,lev));wc=w.cumprod(1);wc[:,:5]=w[:,:5]
    close(np.clip(f[:,:10]+wc*(velocity-f[:,:10]),.3,3.4),f[:,16:26],3e-6)
    close(mid[:,0],m[ix],1e-9)
def exam(q,d,ix,env):
    qfile=H/'runs'/('examload' if env=='H' else 'exam')/f"{q['route']}.mat"
    a=mat(qfile);nav=a['nav'];cmd=a['u']
    if nav.ndim==3:nav=nav[:,:,ord(env)-65]
    close(cmd,.51*np.sin(.66*a['t'])+.14*np.sin(1.17*a['t']));assert max(abs(np.diff(cmd)))<=.105
    j=np.arange(20,len(cmd)-4);assert len(j)==156
    y=(nav[j+5,1]-nav[j,1])*np.cos(nav[j,2])-(nav[j+5,0]-nav[j,0])*np.sin(nav[j,2])
    z=np.c_[nav[:,5],nav[:,4],(nav[:,7]-nav[:,6])/2,nav[:,3],nav[:,6:8].mean(1)]
    t=d['trace'];mode=q['mode']
    if mode in joint:
        B,V,h=identify(t,ix,mode);verify(d,ix,mode,B,V,h)
        hist=bank10(nav[:,6:8],np.c_[2-cmd,2+cmd])
        row=np.repeat(np.arange(len(ix)),len(j));jj=np.tile(j,len(ix));act=cmd[jj[:,None]+np.arange(5)]
        out=roll(z[jj],hist[jj],act,cmd[jj-1],np.full(len(jj),2.),B[row],None,'deep',mid=np.full_like(act,2.))[0]
        pred=lat(out,out[:,:,3]).reshape(-1,len(j))
    else:
        # Deployed 3-state standalone model, with a causal common-speed
        # forecast initialized from the probe prefix. No future speed input.
        p=d['paramsLog'][ix];model=p[:,:18].reshape(-1,3,6).transpose(0,2,1);ar=p[:,36:44]
        hist=np.tile(nav[np.maximum(0,j[:,None]-np.arange(26)),3],(len(ix),1,1))
        s=np.tile(z[j,:3],(len(ix),1,1));angle=np.zeros((len(ix),len(j)));pred=angle.copy()
        for k in range(5):
            du=np.stack([cmd[j+k],cmd[j+k-1],np.ones(len(j))],1)
            nxt=s+s@model[:,:3]+du@model[:,3:]
            v=hist[:,:,0];dv=((hist[:,:,[0,1,3,6,10,15,20,25]]-2)*ar[:,None,:]).sum(2)
            vn=np.clip(v+np.clip(dv,-.13,.13),1,3)
            a1=angle+.1*(s[:,:,0]+nxt[:,:,0])
            pred+=.1*(v*np.sin(angle)+s[:,:,1]*np.cos(angle)+vn*np.sin(a1)+nxt[:,:,1]*np.cos(a1))
            s=nxt;angle=a1;hist=np.concatenate([vn[:,:,None],hist[:,:,:25]],axis=-1)
    return np.sqrt(np.mean((100*(pred-y))**2,axis=1))
def evaluate(q):
    d=mat(file(q),'trace','cuts','paramsLog','resources','additional','longitudinal','stage1','extended')
    t=d['trace'];m=q['mode'];env=q['pattern'][1];at=switch(q,d)[0]
    if len(t)<at+101:return [],dict(key(q),valid=0)
    ix=at+np.arange(101);valid=exam(q,d,ix,env);confirmed=hit(valid[:51]<=5)
    out=dict(key(q),valid=1,target=env,confirmed=int(np.isfinite(confirmed)),steps=confirmed,sec=confirmed/5,
        at0=valid[0],at6=valid[30],at20=valid[-1],mean620=valid[30:].mean(),stable=int(np.all(valid[30:]<=5)),queries=156)
    rows=[dict(key(q),elapsed_s=i/5,step=i,RMS_cm=v,actual_cm=100*t[ix[i],2],response=t[ix[i],27],value=t[ix[i],28],td=t[ix[i],31],
               weight=np.linalg.norm(d['paramsLog'][ix[i],18:34])) for i,v in enumerate(valid)]
    return rows,out
def check_sample(q):
    m=q['mode'];d=mat(file(q),'trace','stage1','additional','resources','extended','longitudinal')
    t=d['trace'];ix=np.unique(np.linspace(21,len(t)-1,51,dtype=int))
    verify(d,ix,m,*identify(t,ix,m));return dict(key(q),samples=len(ix))
if __name__=='__main__':
    partial='--partial' in sys.argv
    rows=[];agg=[];proof=[]
    for q in jobs(('solo','main','extra')):
        if partial and not ready(q):continue
        try:
            if q['mode'] in joint:proof.append(check_sample(q))
            if q['cohort'] in ('hard','soft'):
                r,s=evaluate(q);rows.extend(r);agg.append(s)
        except Exception:print(file(q));raise
    pref='tmp_' if partial else ''
    for k,data in zip(['learning','exam','predictions'],[rows,agg,proof]):save(pref+k,data)
    print('PASS',len(rows),len(agg),sum(z['samples'] for z in proof))
