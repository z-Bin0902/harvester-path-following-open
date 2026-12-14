"""Independently reconstruct the response learner and check common-state tests."""
from common import *
def fit(t):
    z=np.c_[t[:,47],t[:,46],(t[:,53]-t[:,52])/2]
    U=t[:,15];X=np.c_[z[:-1],U[:-1],t[:-1,11],np.ones(len(U)-1)]
    G=np.diag([.012,.012,.012,.004,.004,.035]);R=np.zeros((6,3));log=[];model=np.zeros((6,3))
    for i,(x,y) in enumerate(zip(X,np.diff(z,axis=0)),1):
        G=.989*G+np.outer(x,x);R=.989*R+np.outer(x,y)
        if i%10==0:model=np.linalg.solve(G,R)
        log.append(model.T.flatten())
    return np.array(log)
def score(both=True):
    records=[];out=[];train=[]
    folders=sorted((H/'runs/experience').glob('r*/*/checked.json'))
    for ok in folders:
        folder=ok.parent;r=int(folder.parent.name[1:7]);s=int(folder.name)
        group='seen' if r in OLD else 'test'
        if not both and group!='seen':continue
        src=archive(r,s,'hull') if group=='seen' else path(H,'test',r,s,'hull')
        master=load(src);tr=master['trace'];par=master['paramsLog']
        key=dict(group=group,route=r,seed=s);z0=load(folder/'training.mat')
        eq(z0['shared'],tr[301,:12]);eq(z0['prefix'][:,cols],tr[:301,cols]);g=z0['g'];eq(g,master['gates'][1])
        eq(z0['trainField'][:,:,0],z0['trainField'][:,:,1]);eq(z0['trainField'][:,6,:],200)
        a=z0['acquired'];coef=z0['coef']
        eq(a[0,:12,0],a[0,:12,1]);close(a[:,55,0],0)
        for j in (0,1):
            t=a[:,:,j];eq(t[1:,11],t[:-1,15]);close(t[:,17],0);eq(t[:,37],200)
            close(fit(t),coef[1:,:18,j],1e-8)
            for n in (50,75,100,150):
                first=t[:n];ix=np.flatnonzero(abs(first[:,55])>.001)
                train.append(dict(key,course=['line','bend'][j],seconds=.2*n,transitions=n,response_updates=n//10,
                    turn_ticks=len(ix),first_curve=first[ix[0],0] if len(ix) else np.nan,sd_cmd=first[:,15].std(),sd_yaw=first[:,47].std()))
        assert len(list(folder.glob('*.mat')))==13
        for f in sorted(folder.glob('*.mat')):
            m=f.stem;records.append(dict(key,mode=m,mat=str(f.relative_to(H)),sha256=sha(f)))
            if m=='training':continue
            d=load(f);z=d['Z'];eq(z[0,:12],z0['shared']);eq(d['g'],g);eq(z[1:,11],z[:-1,15])
            assert np.max(abs(z[:,15]))<=1.05+1e-9 and np.max(abs(z[:,45]))<=.105+1e-9
            eq(z[:,60],0);eq(z[:,26],np.arange(301,301+len(z)));close(z[:,17],0)
            n=d['age'];eq(z[:,27],n//10)
            if m[0]=='R':
                nn=int(m[-2:])*5
                eq(d['co'],np.r_[par[n,:18],par[nn,18:34]])
                eq(z[:,28],nn//10-3)
                if n==nn and group=='seen':
                    snap=load(archive(r,s,'snap'+str(n//5)))['trace']
                    eq(z[:,cols],snap[301:301+len(z),cols])
            else:
                eq(d['co'],np.r_[coef[n,:18,int(m.startswith('bend'))],np.zeros(16)])
                eq(z[:,28],0)
            pos=z[:,1];e=100*z[:,2];turn=e[(pos>=g[0])&(pos<g[3])];arc=e[(pos>=g[1])&(pos<g[2])]
            ext=e[pos>=g[3]][:31];hit=int(np.isfinite(bandwindow(ext)))
            out.append(dict(key,mode=m,acq_s=.2*n,transitions=n,response_updates=n//10,ticks=len(z),completed=int(len(ext)==31),
                            arc_cm=rms(arc),turn_peak_cm=peak(turn),exit_cm=rms(ext),retained=hit,joint=int(hit and rms(arc)<=11.5)))
    a=save('experience',out);b=save('acquisition',train);save('experience_records',records)
    x=save('experience_groups',a.groupby(['group','mode']).agg(n=('mode','size'),complete=('completed','sum'),rms=('arc_cm','mean'),
       median=('arc_cm','median'),worst=('turn_peak_cm','max'),retained=('retained','sum'),joint=('joint','sum')).reset_index())
    print(x.round(3).to_string(index=False))
    pair=[]
    for cohort,q in a.groupby('group'):
        data=q.pivot(index=['route','seed'],columns='mode',values='arc_cm')
        done=q.pivot(index=['route','seed'],columns='mode',values='completed')
        for l,r in [(f'bend{k}',f'line{k}') for k in [10,15,20,30]]+[('R30V20','R20V20'),('R20V30','R20V20'),('R30V30','R30V20'),('R30V30','R20V20'),('bend20','line30')]:
            valid=(done[l]*done[r])==1;diff=(data[l]-data[r])[valid]
            pair.append(dict(group=cohort,left=l,right=r,n=len(done),common=len(diff),rms_left=data[l][valid].mean(),
               rms_right=data[r][valid].mean(),delta=diff.mean(),wins=(diff<0).sum(),routes_better=(diff.groupby(level=0).mean()<0).sum(),
               seeds_better=(diff.groupby(level=1).mean()<0).sum()))
    save('experience_pairs',pair)
if __name__=='__main__':score()
