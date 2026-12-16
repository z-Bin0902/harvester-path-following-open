"""Compute on all planned starts. Never average a failed prefix into a complete-trip RMS."""
from common12 import *
def audit(q,d,o,ref):
    t=d['trace'];n=len(t);u=t[:,15];prev=t[:,11];m=q['mode'];w=q['cohort']=='wheel'
    assert all(o[k]==q[k] for k in K) and o['ticks']==n and o['complete']==(o['stop']=='END')
    assert np.isfinite(t[:,2:6]).all() and o['plannedTurns']==len(d['gates'])
    if o['complete']:assert t[-1,1]>=o['length']-.12000001 and np.linalg.norm(t[-1,4:6]-d['reference'][-1,1:3])<2
    i=np.arange(n);k=min(n,len(ref['trace']))
    for a in ['reference','gates']:np.testing.assert_array_equal(d[a],ref[a])
    close(d['noise'][:k],ref['noise'][:k]);close(d['rawNav'][0],ref['rawNav'][0])
    close(t[:,0],i/5);close(t[:,10],1);close(t[:,54],1);close(t[:,4:6],d['rawNav'][:,:2])
    close(t[:,[48,49,50,51,46,47]],d['rawNav'][:,:6]+d['noise'][:,:6]*[.004,.004,.0014,.008,.008,.002])
    close(prev,np.r_[0,u[:-1]]);close(t[:,17],0);close(u-prev,t[:,45])
    bound=np.deg2rad(32) if w else 1.05
    assert max(abs(u))<=bound+1e-10 and max(abs(u-prev))<=bound/10+1e-10
    if m in base:close(u,t[:,12])
    if m in solo:close(u,t[:,13])
    if m not in base:
        z=np.minimum(i,300) if m in ('freeze','rlhold') else i
        close(t[:,26],z);close(t[:,27],z//10);close(t[:,28],0 if m in ('novalue','rlmodel') else np.maximum(0,z//10-3))
        if m in ('novalue','rlmodel'):close(d['paramsLog'][:,18:34],0)
        if m in ('rlhold','freeze') and n>301:
            f=d['paramsLog'][300:];close(np.diff(f[:,np.r_[18:34,36:44]],axis=0),0)
            if not w:
                close(np.diff(d['checks'][300:,8:],axis=0),0)
                if m=='freeze':close(np.diff(d['checks'][300:,:5],axis=0),0)
    if w:
        close(t[:,52:54].mean(1),t[:,51]);close((t[:,53]-t[:,52])/2,(d['rawNav'][:,7]-d['rawNav'][:,6])/2+.004*d['noise'][:,6])
        return
    assert d['veh']==ref['veh'];close(t[:,52:54],d['rawNav'][:,6:8]+d['noise'][:,6:8]*.004)
    close((t[:,43]-t[:,42])/2,u);close(t[:,37],d['fieldLog'][:,6])
    cuts=switch(q,d)
    if q['cohort']!='mixed':
        close(d['gates'][2::2,0]+1.6,d['cuts'])
        close(t[:,37],np.where(sum(i>=ix for ix in cuts)%2,2100,200))
    else:close(t[:,37],200+1900*((i>=cuts[0])&(i<cuts[1])))
    if q['cohort']=='wave':
        time=t[:,0];close(d['fieldLog'][:,3],.032+.020*np.sin(2*np.pi*time/9+q["rollPhase"]))
        close(d['fieldLog'][:,4:6],.045*np.sin(2*np.pi*time[:,None]/13+q["gradePhase"])*np.c_[np.cos(d['rawNav'][:,2]),np.sin(d['rawNav'][:,2])])
    target=np.full(n,2.);v=t[:,51].copy()
    if m in joint:
        close(u[:21],t[:21,12]);close(u[21:],d['audit'][21:,8]);target=d['additional'][:,1];v+=d['checks'][:,7]
    mid=t[:,42:44].mean(1);lon=d['longitudinal'];last=np.r_[2.,mid[:-1]]
    close(mid,lon[:,0]);close(lon[:,2],0)
    close(lon[:,1],np.clip(np.r_[0.,lon[:-1,1]]+.045*(target-v),-.24,.55))
    M0=np.clip(last+np.clip(target+.48*(target-v)+lon[:,1]-last,-.09,.09),1.3,2.7)
    assert max(abs(mid-last))<=.09000001 and min(mid)>=1.299999 and max(mid)<=2.700001
    if m not in joint or m in ['separate','split']:close(mid,M0,1e-9)
    if m not in joint:return
    a=d['drive'][21:]
    close(a[:,0],M0[21:],1e-9);close(a[:,1],mid[21:],1e-9);close(a[:,7],u[21:])
    close(mid[:21],M0[:21]);close(a[:,8],a[:,0]);close(a[:,18],a[:,1],2e-6)
    close(a[:,5],last[21:]);close(a[:,2],d['audit'][21:,9])
    U=d['supportLog'][21:,32:].reshape(-1,2,16)
    close(U[:,:,0],np.repeat(u[21:,None],2,axis=1),2e-6)
    assert np.abs(U).max()<=1.050002 and np.abs(np.diff(U,axis=2)).max()<=.105002
    assert np.abs(np.diff(a[:,18:28],axis=1)).max()<=.090002 and a[:,18:28].min()>=1.299998 and a[:,18:28].max()<=2.700002
    if m in ['separate','integrated','agile','smooth']:close(target,2)
    else:
        z=d['choices'][21:,2:17]
        s=z.mean(1) if m=='meanrisk' else z.max(1) if m=='peakrisk' else np.sqrt((z*z).mean(1))
        close(target[21:],np.maximum(1.6,2*np.exp(-s)))
joint=dual+['integrated','agile','smooth','peakrisk']
scorer.joint=joint;scorer.H=H;scorer.file=path
def run12(group,partial):
    todo=sorted([j for g in group for j in manifest(g)],key=lambda q:tuple(q[k] for k in K))
    rs=[];ts=[];es=[];last=None
    for q in todo:
        f=path(q)
        if partial and not f.with_name('outcome.json').is_file():continue
        d=mat(f);o=read(f.with_name('outcome.json'));m=q['mode']
        if name(q)!=last:last=name(q);ref=d;prefix={}
        try:
            audit(q,d,o,ref)
            pair={'freeze':'linked','rlhold':'rl'}.get(m,m)
            if pair in ('rl','linked'):
                t=d['trace'][:301,np.r_[0:9,11:18,40:46]];pref=np.nan_to_num(t)
                if pair in prefix:close(pref,prefix[pair],1e-9)
                else:prefix[pair]=pref
            r,a,b=scorer.score(q,d,o)
            for row in [r]+a+b:row['group']=q['group']
            if r['complete']:r.update(phases(d))
            if m in joint:
                dv=d['drive'][21:,1]-d['drive'][21:,0]
                r.update(mean_adjust=np.mean(abs(dv)),peak_adjust=np.max(abs(dv)),target=d['additional'][:,1].mean())
            rs.append(r);ts.extend(a);es.extend(b)
        except Exception:print(f);raise
    return rs,ts,es
def decompose():
    a=[]
    for q in jobs(('main',)):
        if q['mode'] not in ('joint','freeze') or q['cohort']=='wheel':continue
        d=mat(file(q),'trace','gates','reference')
        a.append(dict(key(q),raw='../decision_v11/'+str(file(q).relative_to(prev)),**phases(d)))
    df=write('original72',a)
    print(df.groupby('mode').mean(numeric_only=True).round(4).T)
    assert len(a)==144
if __name__=='__main__':
    partial='--partial' in sys.argv
    for title,group in [('dev_',['dev']),('risk_',['risk']),('repeat_',['repeat']),('', ['test','bench'])]:
        if partial and not (H/'runs'/group[0]).is_dir():continue
        r,t,e=run12(group,partial)
        for tag,rows in zip(['cases','turns','events'],[r,t,e]):
            write(('tmp_' if partial else '')+title+tag,rows)
        print(title,len(r),len(t),len(e),sum(i['ticks'] for i in r))
    if '--skip-history' not in sys.argv:decompose()
