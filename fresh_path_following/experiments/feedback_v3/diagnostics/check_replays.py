"""Verify the previous driver and development replays. Different timing columns are excluded."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from evaluate import *
def delta():
    old=read(HERE/'holdout_lock.json');new=read(HERE/'locked.json');fix=read(HERE/'diagnostics/lock_delta.json')
    assert sha(HERE/'holdout_lock.json')==fix['original_lock_sha256']
    name=fix['path'];assert {k for k in old if old[k]!=new[k]}=={name}
    assert set(new)==set(old) and new[name]==fix['corrected_sha256']
    z=(HERE/name).read_text().splitlines(True);z.insert(fix['after_line'],fix['removed'])
    import hashlib
    assert hashlib.sha256(''.join(z).encode()).hexdigest()==old[name]
    assert all(j['variant'] not in ('plan','loop','wide','lq','free') for j in read(HERE/'holdout.json'))
def main():
    delta()
    rows=[];cols=np.r_[0:35,37:61]
    for f in sorted((HERE/'runs/replication').glob('*/*/*/trajectory.mat')):
        scene,seed,m=f.parts[-4:-1];r=int(scene[1:7])
        c=next(c for c,(rr,ss) in GROUPS.items() if r in rr and int(seed) in ss)
        orig=HERE/'runs'/c/scene/seed/m/'trajectory.mat'
        x,y=[loadmat(t,simplify_cells=True) for t in [orig,f]]
        eq(x['trace'][:,cols],y['trace'][:,cols])
        for k in ['paramsLog','noise','rawNav','gates','reference','fieldLog']:eq(x[k],y[k])
        assert read(f.with_name('outcome.json'))['stop']==read(orig.with_name('outcome.json'))['stop']
        role='original' if c=='holdout' and m in BASES else ('test' if c=='holdout' else 'development')
        rows.append(dict(cohort=c,route=r,seed=seed,mode=m,role=role,ticks=len(x['trace']),mat=str(f.relative_to(HERE)),mat_sha256=sha(f),json_sha256=sha(f.with_name('outcome.json'))))
    a=pd.DataFrame(rows)
    print(a.groupby('role').size(),len(rows))
    assert a.groupby('role').size().to_dict()=={'original':72,'test':60,'development':144}
    save('replication',rows)
if __name__=='__main__':main()
