"""Same-state open-loop tests. Force labels are used only below, for offline interpretation."""
from state10 import *
from screen9 import extend
def file(q):return H/'runs/probe'/q['scene']/str(q['seed'])/'branches.mat'
def past(t,ix,u,mid,B):
    z,_,_,old,b=series(t)
    a=np.empty((len(ix),11,5));a[:,0]=z[ix];pr=z[ix-1]
    rate=np.c_[b[ix]-b[ix-1],old[ix]-old[ix-1]];p=b[ix];h=old[ix]
    for j in range(10):
        g=features(a[:,j],u[:,j],p,mid[:,j],h,None)
        q=np.c_[g,extend(a[:,j],pr,rate,'twostep')]
        a[:,j+1]=a[:,j]+mv(q,B);pr=a[:,j];rate=np.c_[u[:,j]-p,mid[:,j]-h];p=u[:,j];h=mid[:,j]
    close(a[:,:6],rollout9(t,ix,u,mid,B,'twostep'),1e-8)
    return a
def analyze(q,keep=False):
    d=load(path(q));f=load(file(q));t=d['trace'];ix=f['ix'].astype(int)-1;w=f['which']
    assert switches(q,d)[0]==ix[0] and (np.diff(ix)>0).all()
    z,mid,u,old,b=series(t);U=f['U'];M=f['M'];a=d['rawNav'][ix]
    close(U[:,1,0],u[ix]);close(M[:,0],mid[ix]);close(f['out'][:,1,0],d['rawNav'][ix+1])
    close(f['force'][:,1,0],d['truthForce'][ix+1],1e-7)
    assert abs(np.diff(np.concatenate([np.broadcast_to(b[ix,None,None],(len(ix),5,1)),U],2),axis=2)).max()<.105001
    # Axis of the header at the branching instant. All models see the same measurements.
    y=100*((f['out'][:,:,:,1]-a[:,None,None,1])*np.cos(a[:,None,None,2])-
           (f['out'][:,:,:,0]-a[:,None,None,0])*np.sin(a[:,None,None,2]))
    lab=f['force']/1000
    target=q['pattern'][1];base=dict(cohort=q['cohort'],route=q['route'],seed=q['seed'],scene=q['scene'],target=target)
    summary=[];debug={};history=bank10(t[:ix[0]+1,52:54],t[:ix[0],42:44])[:-1]
    train=d['truthForce'][:ix[0]]/1000;truth=d['truthForce'][ix]/1000
    periods=np.select([w==2,w==3,ix-ix[0]<30],['first','second','entry'],'following')
    for m in ['direct','flat10','fixed10','static','deep']:
        native=m not in ('direct','flat10')
        if m=='direct':B,_=coef9(t,ix,'twostep')
        else:
            B,V,h,W=identify(t,ix,m)
            if native:
                # One conversion per track, calibrated on pre-change history only, then held fixed.
                X=history@W[0];gain=(train*X).sum(0)/(X**2).sum(0)
                current=mv(h,W)*gain
        results=[];force=[]
        for j in range(5):
            if m=='direct':r=past(t,ix,U[:,j],M,B)
            else:
                r,_,_,_,_,hh=roll(z[ix],h,U[:,j],b[ix],old[ix],B,None,m,mid=M.copy())
                if native:force.append((hh[:,1:]@W)*gain)
                if m=='deep' and not j:close(r[:,1:],d['extended'][ix,64:134].reshape(-1,10,7)[:,:,2:],3e-6)
            results.append(np.stack([100*lat(r[:,:n+1],r[:,:n+1,3]) for n in range(1,11)],1))
        pred=np.stack(results,axis=1);e=pred-y
        if native:fp=np.stack(force,axis=1)
        if keep:debug[m]=(pred,fp.copy() if native else None)
        for phase in sorted(set(periods)):
            mask=periods==phase
            for k in range(10):
                seconds=(k+1)/5;err=e[mask,:,k]
                fields=dict(base,phase=phase,ground='B' if phase in ('first','second') else target,seconds=seconds,
                    n=int(mask.sum()),model=m,plan_cm=rms(err[:,1]),initial_cm=rms(err[:,0]),hold_cm=rms(err[:,2]),
                    diff_cm=rms(err[:,1]-err[:,2]),revision_cm=rms(err[:,1]-err[:,0]),ramp_cm=rms(err[:,3]-err[:,4]),
                    abs_plan_cm=np.median(abs(err[:,1])),signed_cm=err[:,1].mean(),max_plan_cm=max(abs(err[:,1])),
                    within5=(abs(err[:,1])<=5).sum(),bad100=(abs(err[:,1])>100).sum(),
                    endgap_cm=rms(y[mask,1,k]-y[mask,0,k]),
                    delta_win=int((abs(err[:,1]-err[:,2])<abs(y[mask,1,k]-y[mask,2,k])).sum()),
                    signal_cm=rms((y[:,1,k]-y[:,2,k])[mask]),ramp_signal_cm=rms((y[:,3,k]-y[:,4,k])[mask]))
                if native:
                    de=fp[mask,:,k]-lab[mask,:,k]
                    fields.update(current_kN=rms(current[mask]-truth[mask]),plan_kN=rms(de[:,1]),
                      diff_kN=rms(de[:,1]-de[:,2]),ramp_kN=rms(de[:,3]-de[:,4]),left_gain=gain[0],right_gain=gain[1])
                summary.append(fields)
    if keep:return ix,periods,U,y,lab,debug
    return summary,dict(base,mat=str(file(q).relative_to(H)),sha256=sha(file(q)),n=len(ix))
def main():
    out=[];meta=[]
    for k in ['load','short','long','mirror']:
        for q in jobs(k):
            if q['mode']=='deep':
                x,a=analyze(q);out.extend(x);meta.append(a)
        print(k,len(meta),flush=True)
    save('probe_files',meta);x=save('response',out)
    v=x[x.phase.isin(['first','second'])|x.cohort.isin(['load','short'])].copy()
    y=v.groupby(['cohort','phase','ground','model','seconds']).agg(trips=('n','size'),starts=('n','sum'),
       **{c:(c,'mean') for c in x if c.endswith(('_cm','_kN'))}).reset_index()
    save('response_groups',y)
    g=v.groupby(['cohort','phase','ground','model','seconds'])
    t=g.agg(trips=('n','size'),starts=('n','sum'),median_trip_rms=('plan_cm','median'),median_delta_rms=('diff_cm','median'),
            within5=('within5','sum'),bad100=('bad100','sum'),delta_win=('delta_win','sum'),worst=('max_plan_cm','max')).reset_index()
    save('response_counts',t)
    print('Verified',x.shape,len(meta),sum(a['n'] for a in meta))
if __name__=='__main__':main()
