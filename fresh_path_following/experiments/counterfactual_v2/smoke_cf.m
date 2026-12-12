function smoke_cf(project,study)
setup_cf(project,study);
grid=(0:8)/8;[u,weights]=counterfactual_v2.Controller.candidates(zeros(16,1),.1*ones(16,1),0,.5,grid);
assert(abs(u(1,5)-.05)<1e-12 && max(abs(diff(weights)),[],'all')<=.15+1e-12);
x=zeros(7,1);p=[0;1;3;.8;0;.525;0;0;2.3;zeros(4,1);1;0;.3;.4];
y=cf_rollout(x,p,zeros(6,3),zeros(2,16),2*ones(16,1),u);
assert(all(isfinite(y),'all') && all(y(9,1,:)<u(1,:),'all') && max(abs(y(10,:,:)),[],'all')<=.525+1e-12);
list=jsondecode(fileread(fullfile(study,'schedule.json')));j=list(find([list.stage]==2,1));road=shared_road(j.case);
path=struct('samples',road.samples,'spacing',road.spacing);
for chassis=["dualtrack","wheeled"]
    ctrl=counterfactual_v2.Controller(chassis,43193,true);
    for i=0:24
        nav=[2+i*.4;0;0;2;0;0;2;2];[cmd,d]=ctrl.step(nav,path,i*.2); %#ok<ASGLU>
        assert(numel(d.audit)==numel(ctrl.auditNames()));
    end
    alt=copy(ctrl);nav(1)=nav(1)+.4;
    [u1,d1]=ctrl.step(nav,path,5);[u2,d2]=alt.step(nav,path,5);
    assert(abs(u1-u2)<1e-12 && isequaln(d1.audit,d2.audit));
end
disp('PASS two chassis, plan weights, bounded actuator delay, audit dimension and deep-copy replay');
end
