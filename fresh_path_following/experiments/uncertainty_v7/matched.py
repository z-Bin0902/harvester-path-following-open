from data7 import *
def main():
    rows=[];rec=[]
    for q in jobs('longrun'):
        f=raw(dict(q,cohort='matched')).with_name('branches.mat')
        d=load(f);prev=load(raw(q));t=prev['trace'];labels=d['labels'];k=int(d['turn'])-1
        cols=np.r_[0:35,37:61];orig=int(q['mode']=='rate')
        rec.append(dict(key(q),mat=str(f.relative_to(H)),sha256=sha(f)))
        for a,start in enumerate(d['starts'].astype(int)-1):
            Z=d['Z'][:,:,:,a];W=d['W'][:,:,:,a]
            l=min(len(t)-start,len(Z))
            eq(Z[:l,cols,orig],t[start:start+l,cols]);eq(W[:l,:,orig],prev['supportLog'][start:start+l,:16])
            for j,m in enumerate(labels):
                z=Z[:,:,j];z=z[np.isfinite(z[:,0])]
                eq(z[0,:12],t[start,:12]);close(z[:,17],0);assert peak(z[:,45])<=.105+1e-9
                if j>=4:close(z[:,42:44].mean(1),Z[:len(z),42:44,5-j].mean(1))
                event=['first_'+q['pattern'][1],'left','right'][a]
                if not a:
                    b=np.arange(len(z))<=30
                    assert sum(b)==31
                    band=int(np.isfinite(bandwindow(100*z[b,2])))
                else:
                    gate=d['gates'][k+a-1];b=(z[:,1]>=gate[2])&(z[:,1]<gate[3])
                    assert z[0,1]<gate[2] and z[-1,1]>=gate[3]
                    ex=np.flatnonzero(z[:,1]>=gate[3])[0]
                    assert len(z)-ex>=31
                    band=int(np.isfinite(bandwindow(100*z[ex:ex+31,2])))
                e=z[b,2]*100;w=W[:len(z),:,j][b,:5]
                rows.append(dict(key(q),phase=event,start=start+1,arm=m,points=len(e),rms_cm=rms(e),peak_cm=peak(e),band=band,
                  mean_weight=w.mean(),mid=z[b,42:44].mean(),velocity=z[b,40].mean(),saturated=sum(abs(z[b,15])>=1.05-1e-8),slew=sum(abs(z[b,45])>=.105-1e-8)))
    x=save('matched',rows);save('matched_records',rec)
    a=x.pivot(index=['phase','mode','route','seed','pattern'],columns='arm',values='rms_cm').reset_index()
    a['gain']=a.joint-a.rate;a['gain_rate_mid']=a.jointRateMid-a.rate;a['gain_joint_mid']=a.joint-a.rateJointMid
    save('matched_pairs',a)
    y=x.groupby(['phase','mode','arm']).agg(n=('route','size'),rms_cm=('rms_cm','mean'),peak_cm=('peak_cm','mean'),band=('band','sum'),mean_weight=('mean_weight','mean'),velocity=('velocity','mean'),mid=('mid','mean'),slew=('slew','mean'))
    save('matched_groups',y.reset_index())
    print(y.rms_cm.unstack().round(3));print(a.groupby(['phase','mode']).gain.agg(n='size',wins=lambda v:sum(v>0),gain='mean').round(2))
if __name__=='__main__':main()
