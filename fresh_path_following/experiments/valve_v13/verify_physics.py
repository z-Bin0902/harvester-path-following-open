"""Check the actual delayed lock timeline, numerical convergence and matched actuator probes."""
from score import *
def additional_probes():
    src=(H/'probe.cpp').read_text().replace('"hydraulic.hpp"','"locked.hpp"').replace('runs/probe.csv','runs/probe_locked.csv').replace('for(bool wh:{false,true})','for(bool wh:{false})')
    f=H/'build/testlock.cpp';f.write_text(src)
    subprocess.run([os.getenv('CXX','clang++'),'-O3','-std=c++17','-I.',str(f),'-o','build/probe_locked'],cwd=H,check=True)
    subprocess.run([str(H/'build/probe_locked')],cwd=H,check=True)
    d=pd.read_csv(H/'runs/probe_locked.csv')
    rows=[]
    for (z,age,level),v in d.groupby(['z','age','level']):
        b=v[v.input==0]
        for u,a in v.groupby('input'):
            close(a.iloc[0,6:10].to_numpy(float),b.iloc[0,6:10].to_numpy(float))
            delta=a.yaw_deg.to_numpy()-b.yaw_deg.to_numpy()
            assert a.locked_ms.iloc[1:].sum()==abs(u)
            rows.append(dict(z=z,age=age,level=level,input=u,v0=a.v.iloc[0],delta_deg=delta[-1],peak_deg_s=np.max(abs(np.diff(delta)))/.2,
                peak_end_s=(np.argmax(abs(np.diff(delta)))+1)*.2 if u else np.nan,v_loss=(b.v.to_numpy()-a.v.to_numpy()).max()))
    t=save('locked_probe',rows)
    print(t[(t.z==0)&(t.age==10)&(t.input.isin([100,200]))].round(3).to_string(index=False))
def numerical():
    # Integrate a complete control interval twice from identical dynamic states.
    # The fine clock has twice as many delayed samples, with matching command durations.
    folder=H/'build'
    cxx=os.getenv('CXX','clang++')
    for w in [True,False]:
        x=(H/'hydraulic.hpp' if w else folder/'locked.hpp').read_text()
        t=x.replace('struct Tape','struct FineTape').replace('deque<Tape>','deque<FineTape>').replace('Tape{','FineTape{').replace('Hydraulic','Fine')
        t=t.replace('?.0005:.005','?.00025:.0025').replace('400:40','800:80').replace('5*j<c.ms','2.5*j<c.ms')
        (folder/'fine.hpp').write_text(t)
        src=(H/'check_step.cpp').read_text().replace('"ACTUATOR"','"hydraulic.hpp"' if w else '"locked.hpp"')
        (folder/'recheck.cpp').write_text(src)
        subprocess.run([cxx,'-Ibuild','-I.','-std=c++17','-O3','build/recheck.cpp','-o','build/checkstep'],cwd=H,check=True)
        rows=[]
        for batch in (['field','fast'] if w else ['locked','lockfast']):
            for q in read(batch):
                if not(q['kind']==('wheel' if w else 'track') and q['mode']==('online' if w else 'unscaled')):continue
                out=subprocess.check_output([str(folder/'checkstep'),str(file(q)),str(int(w)),str(q['z']),str(q['lag']),str(q['phase']),str(q['speed'])])
                n,xy,v,psi=map(float,out.split())
                rows.append(dict(batch=batch,id=q['id'],samples=n,max_dxy_mm=xy*1000,max_dv_ms=v,max_dpsi_deg=psi*180/np.pi))
        d=save('wheel_step' if w else 'locked_step',rows);print(w,d.max(numeric_only=True),d.samples.sum())
def locks():
    details=[]
    for batch in ['locked','lockgrid','lockdelay','lockfast','minimum','locklit']:
        for q in read(batch):
            d=pd.read_csv(file(q),usecols=['side','ms','locked_ms_last_interval'])
            ms=d.ms.to_numpy()[:-1];events=np.arange(len(ms))*200+round(q['lag']*1000)
            # Interval overlap between issued on-time translated by lag and logged lock.
            rejected=(ms>0)&(ms<40)&(q['sim']=='deadfree')
            ms=np.where(rejected,0,ms)
            j=events//200;w=events%200
            lock=np.bincount(j,weights=np.minimum(200-w,ms),minlength=len(ms))[:len(ms)]
            lock+=np.bincount(j+1,weights=np.maximum(0,ms+w-200),minlength=len(ms))[:len(ms)]
            close(lock,d.locked_ms_last_interval.to_numpy()[1:])
            details.append(dict(batch=batch,id=q['id'],mode=q['mode'],steps=len(ms),turn=sum(ms>0),ignored=sum(rejected),min_pulses=sum(ms==q['q']),pulse20=sum(ms==20),
                 pulse40=sum(ms==40),median_ms=np.median(ms[ms>0]),full=sum(ms==200),delivered_s=ms.sum()*.001,locked_s=lock.sum()*.001))
    a=save('lock_check',details);print('timeline',len(a),a.steps.sum())
if __name__=='__main__':additional_probes();numerical();locks()
