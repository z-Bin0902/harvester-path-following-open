"""External driving examination and same-history identification comparisons."""
from identify import *
from scoring import switches
from holdout import ROUTES,SEEDS,ARMS
TAU=np.r_[0:51,100]
def probe(r,env,folder='exam'):
    f=H/'runs'/folder/f'{r}.mat';d=load(f);assert d['route']==r
    u=d['u'];close(u,.51*np.sin(.66*d['t'])+.14*np.sin(1.17*d['t']))
    assert max(abs(np.diff(u)))<.105
    nav=d['nav'][:,:,ord(env)-65]
    a=np.arange(20,len(u)-4);b=a+5;h=nav[a,2]
    y=(nav[b,1]-nav[a,1])*np.cos(h)-(nav[b,0]-nav[a,0])*np.sin(h)
    z=np.c_[nav[:,5],nav[:,4],(nav[:,7]-nav[:,6])/2]
    c=np.tanh((nav[a,6:8].mean(1)-nav[a,3])/.25)
    return u,nav,a,b,y,z,c
def exam(probes,w):
    # q is either one matrix per checkpoint or one per checkpoint and starting state.
    u,nav,a,b,y,z,ctx=probes;n=len(w);q=w if w.ndim==4 else w[:,None,:,:]
    v=nav[:,3];s=np.broadcast_to(z[a],(n,len(a),3)).copy();h=np.zeros_like(s[:,:,0]);disp=h.copy()
    for k in range(5):
        x=np.empty((n,len(a),6));x[:,:,:3]=s;x[:,:,3]=u[a+k];x[:,:,4]=u[a+k-1];x[:,:,5]=1
        nxt=s+(x[:,:,None,:]@q).squeeze(2);h1=h+.1*(s[:,:,0]+nxt[:,:,0])
        disp+=.1*(v[a+k]*np.sin(h)+s[:,:,1]*np.cos(h)+v[a+k+1]*np.sin(h1)+nxt[:,:,1]*np.cos(h1))
        h=h1;s=nxt
    return np.sqrt(np.mean(np.concatenate(((100*(disp-y))[:,:,None],s-z[b]),axis=2)**2,axis=1))
def score_one(q,d,mode,source,probes):
    p=q['pattern'];t=d['trace'];start=switches(q,d)
    assert len(t)>start[1]+100
    at=(start[:,None]+TAU).ravel();deploy,long,sens,_,_,_=fit(t,mode,at)
    if source=='own':close(flat(deploy),d['paramsLog'][at,:18],2e-8)
    shape=(2,len(TAU),6,3);deploy=deploy.reshape(shape);long=long.reshape(shape);sens=sens.reshape(shape)
    k=dict(route=q['route'],seed=q['seed'],pattern=p,mode=mode,history=source)
    old=probes[p[0]];tmp=long[:,0,None]+old[-1][None,:,None,None]*sens[:,0,None]
    before,after=exam(old,tmp)
    mem=dict(k,old=p[0])
    for h,v in enumerate(('dy_cm','yaw_rad_s','lat_m_s','belt_m_s')):
        mem['before_'+v]=before[h];mem['after_'+v]=after[h];mem['change_'+v]=after[h]-before[h]
    rows=[];ev=[]
    for e,u in enumerate(('new','back')):
        err=exam(probes[p[e+1]],deploy[e])
        h=dict(k,event=u,target=p[e+1])
        for j,a in enumerate(TAU):
            rows.append(dict(h,steps=a,sec=a/5,dy_cm=err[j,0],yaw_rad_s=err[j,1],lat_m_s=err[j,2],belt_m_s=err[j,3],pass5=int(err[j,0]<=5)))
        passed=np.flatnonzero(np.convolve((err[:51,0]<=5).astype(int),np.ones(6),'valid')==6)
        done=passed[0]+5 if len(passed) else np.nan
        ev.append(dict(h,confirm_steps=done,confirm_s=done/5,confirmed=int(len(passed)>0),avg10=err[:51,0].mean(),**{'s'+str(i):err[np.where(TAU==5*i)[0][0],0] for i in [0,1,2,4,6,10,20]}))
    return mem,rows,ev
def score(partial=False):
    memory=[];rows=[];events=[];records=[]
    for r in ROUTES:
        tests={e:probe(r,e) for e in 'ABC'};f=H/'runs/exam'/f'{r}.mat'
        records.append(dict(route=r,seed='—',mode='A · B · C',mat=str(f.relative_to(H)),sha256=sha(f)))
        for q in jobs('test'):
            if q['route']!=r or q['pattern'] not in ('ABA','BAB','ACA','AAA'):continue
            if partial and not raw(q).with_name('outcome.json').exists():continue
            d=load(raw(q));m=q['mode']
            for mode,src in [(m,'own')]+([(other,'v4') for other in ARMS[q['pattern']]] if m=='v4' else []):
                b,c,e=score_one(q,d,mode,src,tests);memory.append(b);rows.extend(c);events.extend(e)
        print('Examined',r,len(memory),flush=True)
    a=pd.DataFrame(memory);b=pd.DataFrame(rows);e=pd.DataFrame(events)
    assert a.loc[a['mode'].isin(['anchor','read','freeze']),'change_dy_cm'].abs().max()<1e-9
    if not partial:
        assert len(a)==1200 and len(b)==124800 and len(e)==2400
        save('exam_records',records);save('retention',a);save('probe_curve',b);save('probe_events',e)
        save('memory_groups',a.groupby(['history','pattern','mode']).agg(n=('route','size'),before=('before_dy_cm','mean'),after=('after_dy_cm','mean'),delta=('change_dy_cm','mean'),worse=('change_dy_cm',lambda x:sum(x>1e-9)),yaw0=('before_yaw_rad_s','mean'),yaw1=('after_yaw_rad_s','mean'),lat0=('before_lat_m_s','mean'),lat1=('after_lat_m_s','mean')).reset_index())
        save('probe_groups',b.groupby(['history','pattern','mode','event','steps','sec']).agg(n=('route','size'),dy=('dy_cm','mean'),passed=('pass5','sum'),yaw=('yaw_rad_s','mean'),lat=('lat_m_s','mean'),belt=('belt_m_s','mean')).reset_index())
        save('probe_confirm',e.groupby(['history','pattern','mode','event']).agg(n=('route','size'),confirmed=('confirmed','sum'),median_s=('confirm_s','median'),median_n=('confirm_steps','median'),avg10=('avg10','mean')).reset_index())
    else:
        print(a[a.history.eq('v4')].groupby(['pattern','mode'])[['before_dy_cm','after_dy_cm','change_dy_cm']].mean().round(2))
        print(e[e.history.eq('v4')].groupby(['pattern','event','mode'])[['confirmed','confirm_s','s0','s1','s2','s6','s10','s20']].mean().round(2))
if __name__=='__main__':score('--partial' in sys.argv)
