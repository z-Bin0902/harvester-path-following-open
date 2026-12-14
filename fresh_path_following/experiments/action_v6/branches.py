"""Paired causal interventions from the frozen V5 prefix."""
from data6 import *
from matrix import A,SPEED,FREE,NEW,arms
def zero(s,u):
    k=np.flatnonzero((u[:-1]>0)&(u[1:]<=0))
    if not len(k):return np.nan
    j=k[0]
    return s[j]-u[j]*(s[j+1]-s[j])/(u[j+1]-u[j])
def reversal(t,g):
    b=(t[:,1]>=g[2])&(t[:,1]<g[3]);s=t[b,1]-g[2];y=t[b]
    x=zero(s,y[:,55]);u=zero(s,y[:,15]);r=zero(s,y[:,41])
    j=(s>=x)&(s<=r)
    return dict(cross_m=x,cmdlag_m=u-x,yawlag_m=r-x,u_cross=np.interp(x,s,y[:,15]),v_cross=np.interp(x,s,y[:,40]),
        ticks_lag=int(j.sum()),slew_lag=int(sum(y[j,45]<=-.105+1e-8)),mid_span=np.ptp(y[:,42:44].mean(1)),v_span=np.ptp(y[:,40]))
def fork():
    rows=[];stream=[];ss=[]
    for f in sorted((H/'runs/fork').glob('*/*/checked.json')):
        folder=f.parent;scene=folder.parent.name;s=int(folder.name);r,p=scene[1:].split('_');r=int(r)
        orig=load(M/f'runs/longrun/{scene}/{s}/adaptive/trajectory.mat')
        assert read(f)['verified'];t=orig['trace'];k=dict(route=r,seed=s,pattern=p)
        cols=np.r_[0:35,37:61]
        for pt in (1,2):
            ref=load(folder/f'point{pt}_adaptive.mat');i=int(ref['tick'])-1
            eq(ref['Z'][:,cols],t[i:i+len(ref['Z']),cols])
            eq(ref['Q'],orig['paramsLog'][i:i+len(ref['Q']),:34])
            for m in arms:
                file=folder/f'point{pt}_{m}.mat';z=load(file);g=z['g'];a=z['Z'];log=z['coverage']
                eq(ref['startX'],z['startX']);eq(ref['Z'][0,cols],a[0,cols]);eq(ref['Z'][1,:12],a[1,:12]);eq(ref['stored'],z['stored'])
                eq(ref['Q'][0],z['Q'][0]);eq(ref['Q'][1],z['Q'][1]);assert z['tick']==ref['tick']
                eq(a[1:,11],a[:-1,15]);close(a[:,17],0);assert max(abs(a[:,15]))<=1.05+1e-10 and max(abs(a[:,45]))<=.105+1e-10
                h=100*a[:,2];j=np.searchsorted(a[:,1],g[3]);w=(a[:,1]>=g[2])&(a[:,1]<g[3]);assert j+31==len(a)
                ar=(a[:,1]>=g[1])&(a[:,1]<g[2])
                rw=dict(k,point=pt,mode=m,tick=i+1,mat=str(file.relative_to(H)),turn=z['whichTurn'],e6=rms(h[:31]),arc=rms(h[ar]),out=rms(h[w]),peak=peak(h[w]),ret=int(np.isfinite(bandwindow(h[j:j+31]))),gate_arc=log[ar,:16].mean(),gate_out=log[w,:16].mean())
                if pt==2:rw.update(reversal(a,g))
                rows.append(rw)
        f0=folder/'streams.mat';d=load(f0);g=d['g'];a=d['log']
        eq(d['startX'],ref['startX']);assert np.abs(np.diff(d['diffs'],axis=0)).max()<=.105+1e-9
        for m,mid in enumerate(['original','reserve']):
            for j,l in enumerate(['original','reserve','advance1','advance2']):
                q=a[:,:,j,m];eq(q[:,7],d['diffs'][:,j]);eq(q[:,8],d['common'][:,m])
                mask=(q[:,1]>=g[2])&(q[:,1]<g[3]);assert q[-1,1]>g[3]
                h=100*q[mask,2];s0=q[mask,1]-g[2];ref0=zero(s0,q[mask,9])
                stream.append(dict(k,common=mid,difference=l,mat=str(f0.relative_to(H)),out=rms(h),peak=peak(h),signed=h.mean(),lag_m=zero(s0,q[mask,5])-ref0,exit_cm=h[-1],v=q[mask,6].mean()))
    a=save('forks',rows);b=save('streams',stream)
    assert len(a)==24*2*len(arms) and len(b)==24*8
    for df,keys,vs,name in [(a.query('point==1'),['pattern','mode'],['e6','arc','out','peak','ret'],'new_groups'),(a.query('point==2'),['mode'],['arc','out','peak','ret','u_cross','v_cross','mid_span','cmdlag_m','yawlag_m','gate_arc','gate_out'],'fork_groups'),(b,['common','difference'],['out','peak','signed','exit_cm','v','lag_m'],'stream_groups')]:
        f=df.groupby(keys);agg=f[vs].mean();agg['n']=f.size()
        if 'ret' in vs:agg.ret=f.ret.sum()
        if name=='fork_groups':agg['limited']=f.slew_lag.sum();agg['lag_ticks']=f.ticks_lag.sum()
        print(save(name,agg.reset_index()).round(3).to_string(index=False))
    for df in [a.query('point==2'),b.assign(mode=b.common+'_'+b.difference)]:
        q=df.pivot(index=['pattern','route','seed'],columns='mode',values='out')
        base=A if A in q else 'original_original'
        print((q.lt(q[base],axis=0)).sum().to_dict())
if __name__=='__main__':fork()
