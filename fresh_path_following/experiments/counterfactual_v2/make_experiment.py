"""Register wheel geometries, paired shocks, and the frozen V1 derivative test harness."""
import json
import sys
from pathlib import Path

study=Path(__file__).resolve().parent
project=Path(sys.argv[1]).resolve()
v1=project/'tests/adaptive_shared'
archive=json.loads((v1/'protocol.json').read_text())['jobs']
jobs=[]
def register(stage,case,role):
    jobs.append(dict(stage=stage,mode=role,family=case['family'],scene=case['scene'],case=case['case'],seed=case['seed'],arm=case['arm']))

for j in archive:
    if j['arm']=='dynamic' and j['family'] in ('GJ','large'):
        register(1,j,'forecast')
# The first bend starts at a curvature step. Four geometric configurations,
# three cold seeds, with no nonzero initial condition or environmental forcing.
template=next(j for j in archive if j['scene']=='G_steady' and j['arm']=='dynamic')
for sign,radius,lead in [('left',5.20,24),('right',5.20,24),('left',5.80,32),('right',5.80,32)]:
    scene=f'Z_{sign}_{int(10*radius)}_{lead}'
    for seed in (43193,50753,69371):
        c=dict(template['case'],id=scene,path='turn_'+sign,geometry=dict(radius=radius,leadIn=lead,leadOut=22,arcAngle=3.141592653589793),ey_m=0,heading_deg=0,seed=seed)
        j=dict(family='zeroStraight',scene=scene,case=c,arm='dynamic',seed=seed)
        for role in ('forecast','micro'):register(2,j,role)
for j in archive:
    if j['family']=='E4' and j['scene'].endswith('_shock') and j['arm']=='dynamic':
        for role in ('forecast','micro'):register(2,j,role)
        register(3,j,'legacyReplay') # Separate attribution replay of an archived arm.
(study/'schedule.json').write_text(json.dumps(jobs,indent=1)+'\n')

# Preserve the V1 native sensors, plants, outcome logic, load forks, and logs.
# Only the controller factory and diagnostic sidecars are different.
src=(v1/'shared_trial.m').read_text()
def change(old,new):
    global src
    assert src.count(old)==1,old
    src=src.replace(old,new)
change('shared_trial(job,root,folder)','counterfactual_trial(job,folder,mode)')
change('state.policy=adaptive_shared.SharedHarvesterController(chassis,job.seed,arm,schedule);', '''if mode=="legacyReplay"
        state.policy=counterfactual_v2.LegacyForkController(chassis,job.seed,arm,schedule);
    else
        state.policy=counterfactual_v2.Controller(chassis,job.seed,mode=="micro");
    end''')
change('for tick=1:n', '''auditNames=cellstr(counterfactual_v2.Controller.auditNames());
audit=nan(n,numel(auditNames));retreatForks=zeros(0,8);retreat=[];lastRetreat=-Inf;
for tick=1:n''')
change('    [state,trace(tick,:)]=advance(state,tick,NaN);', '''    % Offline same-state fork. Arc labels are only used by the experimenter.
    % For disjoint 3.2 s observation windows, look for a drop of >=.25 from
    % a high authority (>=.5) reached in the preceding five ticks of the same arc.
    checkpoint=[];peak=NaN;gidx=0;
    if isTrack && tick>5 && isempty(retreat) && t-lastRetreat>3.2+1e-8
        past=trace(tick-5:tick-1,:);peak=max(past(:,15));
        gidx=find(all(past(:,2)>=road.gates(:,2)' & past(:,2)<road.gates(:,3)',1),1);
        if ~isempty(gidx) && peak>=.5
            checkpoint=state;checkpoint.policy=copy(state.policy);
        end
    end
    [state,trace(tick,:),audit(tick,:)]=advance(state,tick,NaN);
    if ~isempty(checkpoint) && trace(tick,2)>=road.gates(gidx,2) && trace(tick,2)<road.gates(gidx,3) && peak-trace(tick,15)>=.25-1e-9
        retreat=checkpoint;lastRetreat=t;heldPeak=peak;arcNumber=gidx;
    end
    if ~isempty(retreat)
        elapsed=t-lastRetreat;
        if elapsed<1-1e-8,retreat.policy.testAuthority=heldPeak;else,retreat.policy.testAuthority=NaN;end
        [retreat,rr]=advance(retreat,tick,NaN);
        retreatForks(end+1,:)=[lastRetreat,t,arcNumber,heldPeak,trace(tick,3),rr(3),trace(tick,15),rr(15)]; %#ok<AGROW>
        if ~retreat.active || elapsed>=3.2-1e-8,retreat=[];end
    end''')
change("trace=trace(1:tick,:);gates=", "trace=trace(1:tick,:);audit=audit(1:tick,:);gates=")
change("'complete',state.why", "'mode',mode,'complete',state.why")
change("'reference','forks','result','-v7'", "'reference','forks','result','audit','auditNames','retreatForks','-v7'")
change('function [st,z]=advance(st,j,override)','function [st,z,au]=advance(st,j,override)\n        au=nan(1,numel(auditNames));')
change('[u,d]=st.policy.step(nav,path,time);', "[u,d]=st.policy.step(nav,path,time);\n            if isfield(d,'audit'),au=d.audit;end")
(study/'counterfactual_trial.m').write_text(src)
# Independent instrumented copy for V1 same-state causal controls only.
src=(project/'src/+adaptive_shared/SharedHarvesterController.m').read_text().replace('SharedHarvesterController','LegacyForkController')
change('    properties (SetAccess=private)','    properties\n        testAuthority=NaN\n        appliedAlpha=0\n    end\n    properties (SetAccess=private)')
change('            mix=fusion_command_mix', '''            if isfinite(self.testAuthority)
                alpha=self.appliedAlpha+max(-.15,min(.15,self.testAuthority-self.appliedAlpha));
            end
            alpha=self.appliedAlpha+max(-.15,min(.15,alpha-self.appliedAlpha));
            self.appliedAlpha=alpha;
            mix=fusion_command_mix''')
(study/'+counterfactual_v2/LegacyForkController.m').write_text(src)
print('Registered', {s:sum(a['stage']==s for a in jobs) for s in (1,2,3)})
