from data7 import *
def one(t,mdl,pr,prob):
    e=100*t[:,2];ds=t[:,1]-t[0,1];assert np.all(np.diff(ds)>0) and ds[-1]>30
    x=np.linspace(0,30,301);ey=np.interp(x,ds,e)
    idx=np.array([0,10,20,25,30,40,50,60,80,100,125,150])
    L=mdl[:,:18].reshape(-1,3,6).transpose(0,2,1);D=mdl[:,18:36].reshape(-1,3,6).transpose(0,2,1);C=mdl[:,36:54].reshape(-1,3,6).transpose(0,2,1)
    c=np.tanh((t[:,52:54].mean(1)-t[:,51])/.25)
    err=exam(prob,(L+D)[idx])[:,0];slow=exam(prob,L[idx])[:,0]
    calibrated=exam(prob,L[idx,None]+(prob[-1][None,:,None,None]-c[idx,None,None,None])*C[idx,None])[:,0]
    k=np.searchsorted(ds,[10,20,30]);alt=exam(prob,(L+D)[k])[:,0]
    out=dict(e2=rms(e[:11]),e6=rms(e[:31]),e10=rms(e[:51]),e20=rms(e[:101]),e10m=rms(ey[:101]),e20m=rms(ey[:201]),e30m=rms(ey),peak6=peak(e[:31]),band6=int(np.isfinite(bandwindow(e[:31]))),band8=int(np.isfinite(bandwindow(e[10:41]))),t10=k[0]/5,dist=ds[30],v6=t[:31,40].mean(),preference=(2-.4*pr[:31,0]).mean(),target=pr[:31,1].mean(),exam10m=alt[0],exam20m=alt[1],exam30m=alt[2],mid6=t[:31,42:44].mean(),exc=rms(t[:31,45]))
    for i,v in enumerate(idx):
        tag=str(int(v/5));out['full'+tag]=err[i];out['bank'+tag]=slow[i];out['query'+tag]=calibrated[i]
    return out
def main():
    rows=[];logs=[]
    for q in jobs('fork'):
        d=load(raw(q));file=raw(dict(q,cohort='speedtest'),V6)
        old=load(file);z=d['Z'];s=int(d['start'])-1
        pr=probe(q['route'],q['pattern'][1],V6/'runs/speed_exam')
        ix=np.r_[0:35,37:61];eq(z[:,ix,0],old['trace'][s:s+151,ix]);eq(d['models'][:,:,0],old['memoryLog'][s:s+151,:54])
        for i,label in enumerate(d['labels']):
            t=z[:,:,i];close(t[0,:12],z[0,:12,0]);close(t[:,17],0);assert peak(t[:,45])<=.105+1e-10
            if i>=5:close(t[:,42:44].mean(1),z[:,42:44,i%2].mean(1))
            if i in (3,4):close(d['pref'][:31,0,i].mean(),d['pref'][:31,0,0].mean())
            mat=d['models'][:,:,i];x=np.vstack([old['trace'][:s],t]);dep,_,sl,bank,off,_=fit(x,'adaptive',np.arange(s,len(x)))
            close(mat,np.c_[flat(bank),flat(off),flat(sl)],2e-8)
            rows.append(dict(key(q),arm=label,**one(t,mat,d['pref'][:,:,i],pr)))
        logs.append(dict(key(q),mat=str(raw(q).relative_to(H)),sha256=sha(raw(q)),old=str(file.relative_to(V6)),old_hash=sha(file)))
    a=save('fork',rows);save('prefix',logs)
    f=a.groupby(['pattern','arm']);x=f.mean(numeric_only=True).drop(columns=['seed','route']);x['n']=f.size();x['band6']=f.band6.sum();x['band8']=f.band8.sum()
    print(save('fork_groups',x.reset_index())[['pattern','arm','e6','e10m','e30m','band6','dist','target','full5','full20','exam30m','bank20','query20']].round(2).to_string(index=False))
if __name__=='__main__':main()
