from run import *
S=H/'summary'
studies=['field','fast','literature','wheellane','delay','granularity']
def save(k,x):
    a=pd.DataFrame(x);a.to_csv(S/(k+'.csv'),encoding='utf-8-sig',index=False,float_format='%.11g');return a
def table(k):return pd.read_csv(S/(k+'.csv'))
def rms(v):return np.sqrt(np.mean(np.square(v))) if len(v) else np.nan
def sig(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def close(a,b,tol=1e-8):
    if not np.allclose(a,b,rtol=0,atol=tol):raise ValueError(float(np.max(abs(a-b))))
def score(q,d,ref,gg):
    t=d.time.to_numpy();m=q.get('proxy',q['mode']);wheel=q['kind']=='wheel'
    z=d.iloc[:-1];e=d.ey.to_numpy()*100;s=d.s.to_numpy();stop=int(d.stop.iloc[-1]);done=stop==1
    assert not d.isna().any().any() and np.isfinite(d.values).all() and stop in (1,2,3,4)
    close(t,np.arange(len(d))*.2);close(z.stop,0)
    assert not done or s[-1]>=ref[-1,0]-.1200001
    if wheel:
        close(d.current,0);close(d.ms,0);close(d.side,0)
        close(z.hand_target_deg/720,z.signed_action)
        assert abs(z.hand_target_deg).max()<=720.000001 and abs(np.diff(np.r_[0,z.hand_target_deg])).max()<=60.000001
    else:
        close(d.hand_target_deg,0);close(z.signed_action,z.ms*z.side/200)
        close(z.ms%q['q'],0);assert z.side.isin([-1,0,1]).all() and ((z.side==0)==(z.ms==0)).all()
        assert z.ms.between(0,200).all() and z.current.between(0,1).all() and abs(np.diff(np.r_[.36,z.current])).max()<=.07500001
    j=np.arange(len(z))
    if m in ('pursuit','twist','valvepd','fixed'):j=j*0
    if m in ('freeze','cofreeze'):j=np.minimum(300,j)
    close(z.updates,j);close(z.drive_updates,0 if wheel else j)
    close(z.critic_samples,0 if m in ('comodel','response') else np.maximum(0,j-11))
    if m in ('freeze','cofreeze') and len(z)>301:close(np.diff(z[['lever','critic_e','critic_h']].to_numpy()[300:],axis=0),0)
    if m in ('response','comodel','fixed'):close(z.critic_e,0);close(z.critic_h,0)
    heading=np.interp(s,ref[:,0],ref[:,3])
    ey=-(d.x-np.interp(s,ref[:,0],ref[:,1]))*np.sin(heading)+(d.y-np.interp(s,ref[:,0],ref[:,2]))*np.cos(heading)
    close(d.ey,ey,2e-7)
    observed=np.diff(d.mpsi);observed=np.arctan2(np.sin(observed),np.cos(observed))/.2
    close(observed[:-1],z.measured_yaw.iloc[1:],1.e-7)
    residual=(observed-z.yaw_predict.to_numpy())*180/np.pi
    v=d.v.to_numpy();dv=v[1:]-v[:-1]
    results=dict(q,raw=str(file(q).relative_to(H)),sha256=sig(file(q)),stop=stop,complete=int(done),steps=len(z),seconds=t[-1],full_s=t[-1] if done else np.nan,
           progress=min(1,s[-1]/ref[-1,0]),cm=rms(e) if done else np.nan,mae=np.mean(abs(e)) if done else np.nan,
           peak=np.max(abs(e)) if done else np.nan,prefix_peak=np.max(abs(e)),heading_deg=rms(d.heading*180/np.pi) if done else np.nan,
           v_mean=v.mean(),v_min=v.min(),v_max=v.max(),speed_rms=rms(v-q['speed']),yaw_rate_error_deg_s=rms(residual),
           active=float(np.mean(abs(z.signed_action)>0)),rate90=np.quantile(abs(np.diff(z.signed_action)),.9),
           trim=np.mean(abs(z.current_correction)),lock_s=d.locked_ms_last_interval.sum()*.001,
           cmd_peak=abs(z.signed_action).max(),learn=int(z.updates.iloc[-1]),value_samples=int(z.critic_samples.iloc[-1]),
           inside=0,at20=0,early_cm=np.nan,steady_cm=np.nan,dist_cm=np.nan,change_s=np.nan,early_yaw=np.nan,late_yaw=np.nan,
           first_band_s=np.nan,first_steps=np.nan,below_speed=np.mean(v<.7*q['speed']),planned=len(gg),retained=0)
    hit=np.flatnonzero(np.convolve((abs(e)<=5).astype(int),np.ones(6),'valid')==6)
    if len(hit):results.update(first_band_s=t[hit[0]+5],first_steps=hit[0]+5)
    if np.any(d.kg==2100):
        i=np.where(d.kg==2100)[0][0];assert s[i]>=q['event']-1e-8 and max(s[:i])<q['event']+1e-8
        results['change_s']=t[i]
        if len(d)>i+30:results.update(early_cm=rms(e[i:i+31]),early_yaw=rms(residual[i:i+30]))
        if len(d)>i+100:
            results.update(inside=int(np.max(abs(e[i+30:i+101]))<=5),at20=1,steady_cm=rms(e[i+30:i+101]),late_yaw=rms(residual[i+30:i+100]))
        if s[-1]>=s[i]+30 and min(np.diff(s[i:]))>=-1.e-9:
            results['dist_cm']=rms(np.interp(s[i]+np.arange(100,301)*.1,s[i:],e[i:]))
    bends=[]
    for k,(a,b,c,end) in enumerate(gg,1):
        out=(s>=c)&(s<end);arc=(s>=b)&(s<c);ex=np.flatnonzero(s>=end-1.e-9)
        reached=bool(len(ex));interval=e[ex[0]:ex[0]+31] if reached else []
        retained=int(len(interval)==31 and max(abs(interval[-6:]))<=5)
        results['retained']+=retained
        res=dict(q,turn=k,direction='left' if np.interp(b+1,ref[:,0],ref[:,4])>0 else 'right',
                reached=int(reached),out_cm=rms(e[out]) if reached else np.nan,arc_cm=rms(e[arc]) if reached else np.nan,kept=retained,
                peak=max(abs(e[out])) if reached else np.nan)
        results[f'out{k}']=res['out_cm'];bends.append(res)
    return results,bends
def audit(batch):
    rs=[];ts=[];pair={};key=-1;refs={}
    for q in read(batch):
        p=file(q);d=pd.read_csv(p)
        if key!=q['id']:key=q['id'];pair={};initial=d.iloc[0,:12].to_numpy()
        close(d.iloc[0,:12].to_numpy(),initial)
        name=q['path']
        if name not in refs:
            f=H/'paths'/(name+'.txt');g=f.with_suffix('.gates')
            refs[name]=(np.loadtxt(f),np.loadtxt(g,ndmin=2) if g.stat().st_size else [])
        tag={'freeze':'online','cofreeze':'colearn','p_hold':'proportional','unscaledhold':'unscaled','discretehold':'discrete'}.get(q['mode'],q['mode'])
        if tag in ('online','colearn','unscaled','discrete','proportional'):
            a=d.iloc[:301,:].to_numpy()
            if tag in pair:close(pair[tag],a)
            else:pair[tag]=a
        try:r,turns=score(q,d,*refs[name])
        except Exception:print(q);raise
        rs.append(r);ts.extend(turns)
    save(batch+'_cases',rs)
    if ts:save(batch+'_turns',ts)
    print(batch,len(rs),len(ts),sum(p['steps'] for p in rs),flush=True)
if __name__=='__main__':
    for batch in sys.argv[1:] or studies:audit(batch)
