"""Derive the drive loop from V4, with the same controller interface."""
from pathlib import Path
import os
H=Path(__file__).resolve().parent
P=Path(os.environ.get("P",H.parents[1]))
C=P/'experiments/capacity_v4'
def emit(name,txt):
    p=H/name
    if p.exists():assert p.read_text()==txt,name
    else:p.write_text(txt)
def one(s,a,b):
    assert s.count(a)==1,a
    return s.replace(a,b)
def build():
    x=(C/'capacity_trial.m').read_text()
    x=one(x,'function result=capacity_trial','function result=memory_trial')
    x=one(x,'road=track_route(job.route,6);',"""pattern=char(job.pattern);cycling=~strcmp(pattern,'mix');
if cycling,road=cycle_route(job.route);else,road=track_route(job.route,6);end
""")
    x=one(x,'budget=job.budget;',"""if cycling
    cuts=gates([3,5],1)+1.6;changes=[Inf Inf];
    fields=[zone(pattern(1)),zone(pattern(2)),zone(pattern(3))];
else
    cuts=[Inf Inf];
end
budget=job.budget;""")
    x=one(x,'state.policy.refNom=job.refNom;',"""state.policy.refNom=job.refNom;
        if ~strcmp(job.rule,'v4')
            state.policy.rl=memory_v5.Learner(job.seed,path,job.rule);
        end""")
    x=one(x,'for tick=1:n',"""memoryLog=nan(n,58);
for tick=1:n""")
    x=one(x,'learner=state.policy.rl;',"""learner=state.policy.rl;
        if isa(learner,'memory_v5.Learner')
            memoryLog(tick,:)=[learner.bank(:)' learner.offset(:)' reshape(learner.C(7:12,:),1,18) learner.context learner.fits trace(tick,2) trace(tick,1)];
        end""")
    x=one(x,'result=struct(','''memoryLog=memoryLog(1:tick,:);
if cycling
    for h=1:2
        jj=find(trace(:,2)>=cuts(h),1);
        if ~isempty(jj),changes(h)=jj-1;end
    end
end
result=struct(''')
    x=one(x,"'resources','job'","'memoryLog','cuts','resources','job'")
    x=one(x,'        field=track_field',"""        if cycling
            field=fields(:,1+sum(station>=cuts));
        else
        field=track_field""")
    x=one(x,"        fieldRow=field';","        end\n        fieldRow=field';")
    return x
if __name__=='__main__':emit('memory_trial.m',build())
