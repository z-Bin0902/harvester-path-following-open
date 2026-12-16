from run import *
from functools import lru_cache
studies=['wide','tight','straight','hold','fast','review','review_tight','fresh','alternate']
def load(name):return pd.read_csv(S/(name+'.csv'))
def save(name,obj):
    d=pd.DataFrame(obj);d.to_csv(S/(name+'.csv'),index=False,float_format='%.11g',encoding='utf-8-sig');return d
def rms(x):return np.sqrt(np.mean(np.square(x))) if len(x) else np.nan
def close(x,y,tol=1e-8):np.testing.assert_allclose(x,y,atol=tol,rtol=0)
@lru_cache(None)
def path(name):
    f=H/'paths'/name
    return np.loadtxt(f.with_suffix('.txt')),np.loadtxt(f.with_suffix('.gates'))
def score(q,d):
    r,g=path(q['path']);a=d.iloc[:-1]
    stop=int(d.stop.iloc[-1]);done=stop==1;end=d.t.iloc[-1];s=d.s.to_numpy();n=len(a)
    k=np.arange(n);t=d.t.to_numpy();mode=q['mode'];e=d.ey.to_numpy()*100
    assert not d.isna().any().any() and np.isfinite(d.values).all() and stop in (1,2,3,4)
    assert not done or s[-1]>=r[-1,0]-.120001
    close(t,np.arange(n+1)*.2);close(a.stop,0)
    h=np.interp(s,r[:,0],r[:,3]);xx=np.interp(s,r[:,0],r[:,1]);yy=np.interp(s,r[:,0],r[:,2])
    close(d.ey.to_numpy(),(d.y-yy)*np.cos(h)-(d.x-xx)*np.sin(h),2.e-7)
    assert a.held_v.between(.55,2.65).all() and abs(a.held_omega).max()<=.4150001
    assert abs(np.diff(np.r_[q['ref'],a.held_v])).max()<=.125001 and abs(np.diff(np.r_[0,a.held_omega])).max()<=.048001
    updateLimit={'fixed':0,'stop4':20,'stop12':60,'stop60':300}.get(mode,n)
    close(a.model_n,np.minimum(k,updateLimit))
    close(a.td_n,0 if mode=='response' else np.maximum(0,np.minimum(k,updateLimit)-11))
    close(a.using_fit,np.ones(n) if mode=='early' else np.zeros(n) if mode=='fixed' else (k>=20).astype(int))
    if updateLimit<n and mode!='fixed':
        for key in ['arm','gain','value_e','value_h']:close(a[key].to_numpy()[updateLimit:],a[key].iloc[updateLimit])
    gaps=((k%41==11)|(k%41==12)|(k%53==28)) if q['miss'] else k<0
    stamps=np.maximum.accumulate(np.where(gaps,-1,k))
    close(a.sent,(~gaps).astype(int));close(a.stamp,stamps)
    for name in ('v','omega'):close(a['held_'+name],a['request_'+name].to_numpy()[stamps])
    for name in ('register_a','register_b','side'):close(a[name],a[name].to_numpy()[stamps])
    if q['kind']!=2:close(a.side,0)
    else:assert a.side.isin([-1,0,1]).all()
    delay=round(q['lag']*1000)
    # Each 200 ms slot is a register hold. Its effective interval is translated by the hidden lag.
    j=(200*k+199-delay)//200
    ok=n-int(stop==4)
    close(d.applied_stamp.to_numpy()[1:ok+1],np.where(j<0,-1,stamps[j])[:ok])
    for sign,col in [(1,'lockL_ms'),(-1,'lockR_ms')]:
        w=(a.side.to_numpy()==sign)*1.;i=k+delay//200
        b=np.bincount(i,weights=w*(200-delay%200),minlength=n)[:n]+np.bincount(i+1,weights=w*(delay%200),minlength=n)[:n]
        close(d[col].to_numpy()[1:ok+1],b[:ok])
    case=dict(q,raw=str(raw(q).relative_to(H)),sha256=digest(raw(q)),stop=stop,complete=int(done),steps=n,elapsed=end,full_s=end if done else np.nan,
              cm=rms(e) if done else np.nan,peak_cm=max(abs(e)),v_mean=d.v.mean(),v_min=d.v.min(),v_max=d.v.max(),end_s=s[-1],progress=s[-1]/r[-1,0],
              updates=a.model_n.iloc[-1],samples=a.td_n.iloc[-1],first4_cm=rms(e[:21]),first4_peak=max(abs(e[:21])),first4_ok=int(n>=20),
              gaps=gaps.sum(),active_gaps=(gaps&(a.side.to_numpy()!=0)).sum(),changed_gap=((a.request_omega!=a.held_omega)&gaps).sum(),
              steer_peak=max(abs(a.held_omega)),sat_n=(abs(a.held_omega)>.41499).sum(),hand_limit_n=(abs(a.register_b)>719.99).sum() if q['kind']==0 else np.nan,
              change_t=np.nan,inside=0,observed=0,first_6=0,steady_cm=np.nan,early_cm=np.nan,retained=0,planned=4)
    if (d.kg==2100).any():
        i=np.where(d.kg.to_numpy()==2100)[0][0]
        assert s[i]>=q['event']-1e-8 and s[:i].max()<=q['event']+1.e-8
        case['change_t']=t[i]
        if n>=i+30:
            w=e[i:i+31];case['early_cm']=rms(w)
            case['first_6']=int((np.convolve((abs(w)<=5)*1.,np.ones(6),'valid')==6).any())
        if n>=i+100:
            w=e[i+30:i+101];case.update(observed=1,inside=int(max(abs(w))<=5),steady_cm=rms(w))
    bends=[]
    for turn,(start,entry,leave,endgate) in enumerate(g,1):
        hit=np.flatnonzero(s>=endgate-1e-9);reached=bool(len(hit));win=e[hit[0]:hit[0]+31] if reached else []
        kept=int(len(win)==31 and max(abs(win[-6:]))<=5)
        whole=e[(s>=start)&(s<endgate)];out=e[(s>=leave)&(s<endgate)];arc=e[(s>=entry)&(s<leave)]
        case['retained']+=kept
        case[f'out{turn}']=rms(out) if reached else np.nan
        case[f'turn{turn}']=rms(whole) if reached else np.nan
        bends.append(dict(q,turn=turn,reached=int(reached),out_cm=rms(out) if reached else np.nan,arc_cm=rms(arc) if reached else np.nan,
                          peak_cm=max(abs(whole)) if reached and len(whole) else np.nan,kept=kept,turn_cm=case[f'turn{turn}']))
    forks=[]
    if q['probe']:
        file=raw(q).with_suffix('.fork.csv');x=pd.read_csv(file)
        assert set(x.ticks)==set(j for j in [0,20,40,80,160,300] if j<n)
        assert (x.groupby('ticks').size()==6).all()
        assert not x.duplicated(['ticks','turn','change_v']).any()
        case['branch_sha256']=digest(file)
        for j,vv in x.groupby('ticks'):
            row=dict(q,ticks=j,time=j*.2,energy=vv.energy.mean(),raw=str(file.relative_to(H)))
            for mod in ['fixed','fit']:
                row[mod+'_deg']=np.mean(abs(vv[mod+'_deg']-vv.heading_deg))
                row[mod+'_speed']=vv[mod+'_speed'].mean();row[mod+'_rate']=vv[mod+'_rate'].mean()
            if 'alternative_deg' in vv:
                delta=abs(vv.alternative_deg-vv.heading_deg)
                row.update(delta_deg=delta.mean(),max_delta_deg=delta.max())
            if j==0:close(row['fixed_deg'],row['fit_deg'])
            forks.append(row)
    return case,bends,forks
def audit(b):
    rows=[];turns=[];forks=[];key=None
    for q in read(b):
        d=pd.read_csv(raw(q));m=q['mode']
        if key!=q['id']:key=q['id'];base=d;assert m=='online'
        if b in ('review','review_tight') and m=='online':
            source=raw(dict(q,batch='wide' if b=='review' else 'tight'))
            close(pd.read_csv(source).to_numpy(),d.drop(columns='weight').to_numpy())
        if m!='early':
            limit={'stop4':20,'stop12':60,'stop60':300}.get(m,20)
            cols=['x','y','psi','v','mx','my','mpsi','mv']
            close(d[cols].iloc[:limit+1],base[cols].iloc[:limit+1])
            close(d[['held_v','held_omega']].iloc[:limit],base[['held_v','held_omega']].iloc[:limit])
        try:c,t,f=score(q,d)
        except Exception:print(q);raise
        rows.append(c);turns+=t;forks+=f
    save(b+'_cases',rows);save(b+'_turns',turns);save(b+'_forks',forks)
    print('OK',b,len(rows),len(turns),len(forks)*6,flush=True)
if __name__=='__main__':
    for batch in sys.argv[1:] or studies:audit(batch)
