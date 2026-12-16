from common12 import *
def prefix(q,arm):
    j=dict(q,group='test',mode='linked') if arm=='linked' else q
    d=mat(path(j),'trace','gates','noise','rawNav','checks','drive','paramsLog','truthForce','additional','cuts','fieldLog','audit','memoryLog')
    return d,switch(j,d)[0],path(j)
def one(q,base):
    arm=q['mode'];d,k,p=prefix(q,arm);a,i,b=base
    assert i==k and i>301 and len(d['trace'])==i+101
    for f in ['noise','truthForce','rawNav','drive','paramsLog','checks','additional','fieldLog']:
        close(a[f][:i+1],d[f][:i+1],1.e-9)
    m=np.r_[0:35,37:61]
    close(a['trace'][:i+1,m],d['trace'][:i+1,m],1.e-9)
    close(a['rawNav'][i+1],d['rawNav'][i+1]);close(a['noise'][:i+101],d['noise'])
    t=d['trace'];close(t[:,17],0);close(t[1:,11],t[:-1,15]);close((t[:,43]-t[:,42])/2,t[:,15])
    assert peak(t[:,45])<.10500001 and peak(t[:,15])<1.05000001
    assert peak(np.diff(t[:,42:44].mean(1)))<.09000001
    close(d['drive'][21:,2],1)
    if arm=='hold_drive':close(np.diff(d['checks'][i:,:2],axis=0),0)
    else:close(np.diff(d['checks'][i:,0]),1)
    if arm=='hold_rl':
        close(np.diff(d['checks'][i:,8:],axis=0),0);close(np.diff(d['checks'][i:,2:5],axis=0),0)
    else:close(np.diff(t[i:,26]),1)
    if arm in ('hold_fast','hold_both'):close(np.diff(d['memoryLog'][i:,18:36],axis=0),0)
    if arm in ('hold_slow','hold_both'):close(np.diff(d['checks'][i:,[8,11]],axis=0),0)
    if arm=='hold_value':close(np.diff(d['paramsLog'][i:,18:34],axis=0),0)
    if arm=='hold_slope':close(np.diff(d['checks'][i:,2:4],axis=0),0)
    if arm=='hold_mean':close(d['drive'][i+1:,0],d['drive'][i+1:,1])
    row=dict(key(q),raw=str(p.relative_to(H)),sha256=sha(p),normal=str(b.relative_to(H)),same_rows=i+1,start_s=i/5)
    for obs,tag in [(a,'normal_'),(d,'fork_')]:
        y=obs['trace'][i:i+101,2]*100
        for key0,val in [('early',rms(y[:31])),('peak',peak(y[:31])),('steady',rms(y[30:])),('latepeak',peak(y[30:])),('stable',int(peak(y[30:])<=5))]:
            row[tag+key0]=val
            if tag=='fork_':row['delta_'+key0]=val-row['normal_'+key0]
    return row
def run(batch='forks'):
    partial='--partial' in sys.argv
    records=[];prior=None
    for q in sorted(manifest(batch),key=lambda q:tuple(q[k] for k in K)):
        if partial and (not path(q).with_name('outcome.json').exists() or not path(dict(q,group='test',mode='linked')).is_file()):continue
        if name(q)!=prior:prior=name(q);base=prefix(q,'linked')
        try:records.append(one(q,base))
        except Exception:print(q);raise
    s='tmp_' if partial else ''
    if batch!='forks':s+=batch+'_'
    x=write(s+'interventions',records)
    rows=[]
    for (co,m),d in x.groupby(['cohort','mode']):
        z=dict(cohort=co,mode=m,n=len(d),normal_stable=d.normal_stable.sum(),fork_stable=d.fork_stable.sum(),
               recovered=sum(d.delta_stable>0),lost=sum(d.delta_stable<0))
        for c in ['early','steady','peak']:
            z[c+'_normal']=d['normal_'+c].mean();z[c+'_fork']=d['fork_'+c].mean()
            z[c+'_lower']=sum(d['delta_'+c]<-1e-9);z[c+'_median_delta']=d['delta_'+c].median()
        rows.append(z)
    write(s+'intervention_summary',rows)
    print('verified',len(x),'prefixes')
    print(x[(x.cohort=='mirror')&(x.route==26002560)&(x.seed==4511111)][['mode','normal_peak','fork_peak','normal_latepeak','fork_latepeak']])
if __name__=='__main__':run('parts' if '--parts' in sys.argv else 'combination' if '--both' in sys.argv else 'forks')
