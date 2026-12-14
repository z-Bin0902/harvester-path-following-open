"""Open-loop model comparisons made on the exact same V8.1 histories, all feasibility-limited."""
from data9 import *
from witness import signal
from scipy.signal import lfilter
def extend(z,last,rate,variant):
    d=z-last
    if variant=='rate':return rate
    if variant=='z':return d
    if variant=='belts':return d[:,[2,4]]
    if variant=='all':return np.c_[d,rate]
    if variant=='body':return d[:,[0,3]]
    if variant=='yaw':return d[:,[0,2,3,4]]
    if variant=='twostep':return np.c_[d[:,[0,3]],rate]
    return np.zeros((len(z),0))
def coef9(t,ix,variant,kind='raw',width=.03,reg=.002):
    z,m,u,old,b=series(t);n=max(ix);zero=np.zeros((len(t),2))
    drive=signal(z,old,'smooth')
    if kind=='filter':drive=lfilter([.2],[1,-.8],drive)
    if kind=='slip':drive=lfilter([.45],[1,-.55],z[:,4]-z[:,3])
    if kind=='window':drive=np.arange(len(z))*.001
    rate=np.diff(np.c_[b,old],axis=0,prepend=[[b[0],old[0]]])
    ex=extend(z[:n],np.vstack([z[0],z[:n-1]]),rate[:n],variant)
    x=np.c_[features(z[:n],u[:n],b[:n],m[:n],old[:n],None),ex];p=x.shape[1]
    xy=(x[:,:,None]*np.c_[x,np.diff(z[:n+1],axis=0)][:,None,:]).reshape(n,-1)
    R=np.eye(p)*reg;R[5,5]*=5
    whole=xy.cumsum(0)[ix-1].reshape(len(ix),p,-1)
    prior=np.linalg.solve(whole[:,:,:p]+R,whole[:,:,p:])
    j=np.arange(n)
    k=np.exp(-.5*((drive[1:n+1][None,:]-drive[ix,None])/width)**2)*(j[None,:]<ix[:,None])
    if kind=='broad':k=(j[None,:]<ix[:,None]).astype(float)
    if kind=='causal':k=np.exp(-.5*((drive[:n][None,:]-drive[ix,None])/width)**2)*(j[None,:]<ix[:,None])
    h=(k@xy).reshape(len(ix),p,-1);V=np.linalg.inv(h[:,:,:p]+R)
    return V@(h[:,:,p:]+R@prior),V
def rollout9(t,ix,u,mid,coef,variant):
    z,m,cmd,old,b=series(t)
    a=np.empty((len(ix),6,5));a[:,0]=z[ix];pr=z[ix-1];rate=np.c_[b[ix]-b[ix-1],old[ix]-old[ix-1]];p=b[ix];h=old[ix]
    for j in range(5):
        g=features(a[:,j],u[:,j],p,mid[:,j],h,None)
        q=np.c_[g,extend(a[:,j],pr,rate,variant)]
        a[:,j+1]=a[:,j]+mv(q,coef);pr=a[:,j];rate=np.c_[u[:,j]-p,mid[:,j]-h];p=u[:,j];h=mid[:,j]
    return a
def one(q,methods,early):
    d=load(src(q));t=d['trace'];f=load(prefix(q));end=61 if early else None
    ix=f['ix'][:end].astype(int)-1;which=f['which'][:end]
    m=f['M'][:end];u=f['U'][:end,1]
    res=f['out'][:end,1]
    truth=np.concatenate([d['rawNav'][ix,None,:],res],axis=1)
    y=(truth[:,-1,1]-truth[:,0,1])*np.cos(truth[:,0,2])-(truth[:,-1,0]-truth[:,0,0])*np.sin(truth[:,0,2])
    common=dict(setting(q),miss=int(peak(t[ix[0]+30:ix[0]+101,2]*100)>5))
    out=[]
    for method in methods:
        variant,kind,width=method
        co,inv=coef9(t,ix,*method)
        if method==('base','raw',.03):close(co,identify14(t,ix)[0],1e-7)
        r=rollout9(t,ix,u,m,co,variant)
        step=ix-ix[0]
        parts=np.select([which==2,which==3,step<20,step<30,step<40,step<60],['first','second','a','b','c','d'],'e')
        for part in np.unique(parts):
            rows=parts==part
            out.append(dict(common,model=variant+'_'+kind+'_'+str(width),phase=part,n=rows.sum(),lat=rms((lat(r,r[:,:,3])-y)[rows]*100),
              yaw=rms((r[:,1,0]-truth[:,1,5])[rows]),lat1=rms((r[:,1,1]-truth[:,1,4])[rows]),
              v=rms((r[:,1,3]-truth[:,1,3])[rows]),left=rms((r[:,1,4]-r[:,1,2]-truth[:,1,6])[rows]),right=rms((r[:,1,4]+r[:,1,2]-truth[:,1,7])[rows])))
    return out
def main():
    methods=[(v,'raw',.03) for v in ['base','rate','belts','z','body','yaw','all','twostep']]+[(v,k,w) for v in ['base','z','all'] for k,w in [('raw',.06),('filter',.03),('window',.03),('causal',.03),('slip',.03),('broad',.03)]]
    rows=[]
    for q in jobs('prefix'):rows.extend(one(q,methods,True))
    x=save('screen',rows)
    for target in 'AB':
        print(target,x[x.target==target].pivot_table(values='lat',index='model',columns=['side','phase']).round(2).to_string())
if __name__=='__main__':main()
