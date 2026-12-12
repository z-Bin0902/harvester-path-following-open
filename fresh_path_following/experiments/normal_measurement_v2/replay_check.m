function replay_check(project,study)
% The driver with the original degraded sensor must match an archived trajectory.
v2=fullfile(project,'experiments','counterfactual_v2');
addpath(v2);setup_cf(project,v2);addpath(study,'-begin');
q=struct('cohort','paired','route',102181,'seed',46337,'scene','r102181_shock','mode','replay');
folder=tempname;mkdir(folder);normal_trial(q,folder);
a=load(fullfile(v2,'runs','E4',q.scene,'46337','forecast','trajectory.mat'));
b=load(fullfile(folder,'trajectory.mat'));
assert(isequal(a.names,b.names(1:55)));
for field=["gates","reference","audit","forks","retreatForks","trace"]
    x=a.(field);y=b.(field);y=y(:,1:size(x,2));
    if field=="trace",x(:,36:37)=0;y(:,36:37)=0;end
    assert(isequaln(x,y),'Replay mismatch: %s',field);
    fprintf('MATCH %s [%d x %d]\n',field,size(x,1),size(x,2));
end
fprintf('PASS original 102181/46337 excluding two timing columns, MATLAB %s\n',version);
end
