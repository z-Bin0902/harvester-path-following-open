from pathlib import Path
import sys, json, hashlib
F=Path(__file__).resolve().parent
sys.path.insert(0,str(F.parent))
from build import one,emit,build
from plan import task,H
R=[1791047,1883759,1948277,2073581];S=[401117,448013,489131]
def prepare():
    x=one(build(),'function result=memory_trial','function result=long_trial')
    x=one(x,'cycle_route(job.route)','cycles(job.route,numel(pattern))')
    x=one(x,'gates([3,5],1)+1.6;changes=[Inf Inf];','gates(3:2:end,1)+1.6;changes=Inf(1,numel(cuts));')
    x=one(x,'fields=[zone(pattern(1)),zone(pattern(2)),zone(pattern(3))];','fields=zeros(8,numel(pattern));for kk=1:numel(pattern),fields(:,kk)=zone(pattern(kk));end')
    x=one(x,'for h=1:2','for h=1:numel(cuts)')
    x=one(x,"'plannedTurns',6","'plannedTurns',size(gates,1)")
    emit('extended/long_trial.m',x)
    y=(H/'memory_batch.m').read_text().replace('function memory_batch','function long_batch').replace('addpath(here);',"addpath(here,fullfile(here,'extended'));").replace('r=memory_trial','r=long_trial')
    emit('extended/long_batch.m',y)
    jobs=[task('longrun',r,s,p,m) for r in R for p in ['ABABABABABA','BABABABABAB'] for m in ['v4','anchor','adaptive'] for s in S]
    emit('extended/schedule.json',json.dumps(jobs,indent=1)+'\n')
    locked={str(p.relative_to(H)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [H/'registered.json',F/'plan_long.py',F/'protocol.md',F/'schedule.json',*sorted(F.glob('*.m'))]}
    path=F/'locked.json'
    if not path.exists():assert not (H/'runs/longrun').exists()
    emit('extended/locked.json',json.dumps(locked,indent=2)+'\n')
    print('PASS repeated operation schedule',len(jobs))
if __name__=='__main__':prepare()
