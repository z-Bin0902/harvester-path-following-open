"""Retrospective forecast from measured prefixes, with the plan fixed before the first prediction."""
from data9 import *
from screen9 import coef9,rollout9
def eye(g,idx,xy):
    a=g[idx:idx+175,:4];d=np.diff(a[:,1:3],axis=0)
    r=np.asarray(xy)[:,None,:]-a[None,:-1,1:3]
    w=np.clip((r*d).sum(2)/(d*d).sum(1),0,1);v=r-w[:,:,None]*d
    i=(v*v).sum(2).argmin(1);ix=(np.arange(len(i)),i)
    assert min(i)>0 and max(i)<len(d)-1
    h=a[i,3]+w[ix]*np.diff(a[:,3])[i]
    x,y=v[ix].T
    return 100*(y*np.cos(h)-x*np.sin(h))
def trace(q,old):
    d=load(src(q) if old else path(q));t=d['trace'];start=switches(q,d)[0];ix=start+np.array([25,27,29])
    # Reconstruct the local cursor exclusively from the previous measured positions.
    g=d['reference'];cursor=0;ref={}
    for i in range(max(ix)+1):
        a=max(0,cursor-17);z=g[a:cursor+96,1:3]-t[i,48:50]
        cursor=a+(z*z).sum(1).argmin()
        if i in ix:ref[i]=cursor-20
    if old:
        f=load(prefix(q));eq(f['ix'][[25,27,29]],ix+1)
    out=[]
    for kind in ['base','twostep']:
        B,_=coef9(t,ix,kind)
        for input in ['plan','actual']:
            u=d['supportLog'][ix,48:53];m=d['lookup8'][ix,5:10]
            if input=='actual':
                index=ix[:,None]+np.arange(5);u=t[index,15];m=t[index,42:44].mean(2)
            r=rollout9(t,ix,u,m,B,kind)
            for j,i in enumerate(ix):
                x=r[j];ang=t[i,50]+np.r_[0,np.cumsum(.1*(x[:-1,0]+x[1:,0]))]
                v=x[:,3]+1j*x[:,1];vel=np.exp(1j*ang)*v
                disp=.1*(vel[1:]+vel[:-1]).cumsum()
                xy=t[i,48:50]+np.c_[disp.real,disp.imag];pred=eye(g,ref[i],xy)
                real=t[i+1:i+6,2]*100
                close(eye(g,ref[i],t[i+1:i+6,4:6]),real,1e-7)
                targets=dict(real=real)
                if old and input=='plan':targets['held']=eye(g,ref[i],f['out'][i-start,1,:,:2])
                for target,y in targets.items():
                    p=abs(pred).argmax();a=abs(y).argmax();alarm=max(abs(pred))>5;hit=max(abs(y))>5
                    out.append(dict(set=q['origin'] if old else 'new',source='old' if old else 'new',route=q['route'],seed=q['seed'],mode=q['mode'],
                        model=kind,sec=(i-start)/5,commands=input,target=target,forecast=pred[p],truth=y[a],forecast_s=(i-start+p+1)/5,truth_s=(i-start+a+1)/5,
                        rms_cm=rms(y-pred),mae_cm=abs(peak(pred)-peak(y)),dt=abs(p-a)/5,sign=int(y[a]*pred[p]>0),
                        hits=int(alarm and hit),miss=int(not alarm and hit),falsealarm=int(alarm and not hit),correctquiet=int(not alarm and not hit)))
    return out
def study():
    rows=[]
    for old in (True,False):
        for q in jobs('prefix' if old else 'mirror'):
            if q['mirror'] and q['pattern'][1]=='A':rows.extend(trace(q,old))
    x=save('horizon',rows)
    y=x.groupby(['source','sec','mode','model','commands','target']).agg(n=('route','size'),cm=('rms_cm','mean'),peak_mae=('mae_cm','mean'),time_mae=('dt','mean'),sign=('sign','sum'),hit=('hits','sum'),miss=('miss','sum'),falsealarm=('falsealarm','sum'),quiet=('correctquiet','sum')).reset_index()
    assert (y.n==y.hit+y.miss+y.falsealarm+y.quiet).all()
    save('horizon_groups',y)
    print(y[(y.sec==5.8)&y['mode'].isin(['sync','direct'])].round(3).to_string(index=False))
if __name__=='__main__':study()
