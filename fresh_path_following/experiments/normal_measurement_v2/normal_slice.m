function normal_slice(project,study,shard,workers)
v2=fullfile(project,'experiments','counterfactual_v2');
addpath(v2);setup_cf(project,v2);addpath(study,'-begin');
cases=jsondecode(fileread(fullfile(study,'schedule.json')));
for j=shard:workers:numel(cases)
    q=cases(j);folder=fullfile(study,'runs',q.cohort,q.scene,num2str(q.seed),q.mode);
    if isfile(fullfile(folder,'outcome.json')) && isfile(fullfile(folder,'trajectory.mat')),continue;end
    fprintf('START %d %s %d %d %s\n',j,q.cohort,q.route,q.seed,q.mode);
    r=normal_trial(q,folder);
    fprintf('END %d %s %d\n',j,r.stop,r.ticks);
end
end
