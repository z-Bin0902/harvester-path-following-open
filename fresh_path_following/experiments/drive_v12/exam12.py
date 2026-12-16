"""Rebuild the learned model from measurements. Check both actuator sensitivities
along the chosen plan by an independent central difference in the nonlinear model."""
from common12 import *
import exam11 as ex
ex.H=H;ex.file=path;ex.joint=dual
def verify(d,ix,mode,B,V,h):
    t=d['trace'];z,m,u,old,b=ex.series(t)
    act=d['stage1'][ix,48:58];aux=d['resources'];tr=d['additional'][ix,1]
    pi=tr,d['longitudinal'][ix-1,1],aux[ix,5]
    result,mid,lev,sig,dbg,_=ex.roll(z[ix],h,act,b[ix],old[ix],B,V,'deep',pi)
    f=d['extended'][ix];a=d['drive'][ix]
    def match(x,y):np.testing.assert_allclose(x,y,rtol=2e-8,atol=3e-6)
    match(lev,f[:,48:58]);match(dbg,f[:,64:134]);match(mid,a[:,8:18]);match(lev,a[:,28:38])
    velocity=.5*(result[:,1:,3]+result[:,:-1,3])
    match(velocity,f[:,176:186]);match(velocity,a[:,38:48])
    w=1/(1+np.maximum(0,lev));wc=w.cumprod(1);wc[:,:5]=w[:,:5]
    match(np.clip(f[:,:10]+wc*(velocity-f[:,:10]),.3,3.4),f[:,16:26])
    match(f[:,16:26],a[:,68:78]);close(a[:,18],m[ix],2e-6)
    def evaluate(x):
        delta=d['supportLog'][ix,48:58]-act
        y=ex.roll(z[ix],h,act+x*delta,b[ix],old[ix],B,None,'deep',mid=mid+x*(a[:,18:28]-mid))[0]
        return np.c_[.5*(y[:,1:,3]+y[:,:-1,3]),y[:,1:,0]]
    tol=1.e-5;num=(evaluate(tol)-evaluate(-tol))/(2*tol)
    match(num,a[:,48:68])
    return np.abs(num-a[:,48:68]).max()
ex.verify=verify
def examine(q):
    k=q['mode'];d=mat(path(q),'trace','cuts','paramsLog','resources','additional','longitudinal','stage1','extended','drive','supportLog')
    t=d['trace']
    proof={}
    if k in dual:
        ix=np.unique(np.linspace(21,len(t)-1,35,dtype=int))
        err=verify(d,ix,k,*ex.identify(t,ix,k));proof=dict(key(q),samples=len(ix),max_residual=err)
    if q['cohort'] not in ('hard','soft'):return [],{},proof
    at=switch(q,d)[0];env=q['pattern'][1]
    if len(t)<at+101:return [],dict(key(q),valid=0,confirmed=0,stable=0),proof
    ix=at+np.arange(101);valid=ex.exam(q,d,ix,env);confirmed=hit(valid[:51]<=5)
    out=dict(key(q),valid=1,target=env,confirmed=int(np.isfinite(confirmed)),steps=confirmed,sec=confirmed/5,
        at0=valid[0],at6=valid[30],at20=valid[-1],mean620=valid[30:].mean(),stable=int(np.all(valid[30:]<=5)),queries=156)
    rows=[dict(key(q),elapsed_s=i/5,step=i,RMS_cm=v,actual_cm=100*t[ix[i],2],response=t[ix[i],27],value=t[ix[i],28],td=t[ix[i],31],
               weight=np.linalg.norm(d['paramsLog'][ix[i],18:34])) for i,v in enumerate(valid)]
    return rows,out,proof
if __name__=='__main__':
    partial='--partial' in sys.argv
    rows=[];agg=[];proof=[]
    for q in manifest('bench')+manifest('test'):
        if q['mode'] in base or (partial and not path(q).with_name('outcome.json').exists()):continue
        try:r,s,p=examine(q)
        except Exception:print(path(q));raise
        if p:proof.append(p)
        if s:agg.append(s);rows.extend(r)
    for k,data in zip(['learning','exam','predictions'],[rows,agg,proof]):write(('tmp_' if partial else '')+k,data)
    print('PASS',len(rows),len(agg),sum(z['samples'] for z in proof))
