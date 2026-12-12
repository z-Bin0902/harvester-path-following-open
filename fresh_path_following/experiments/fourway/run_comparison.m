function run_comparison(project,where,shard,workers)
% Run in a new directory, leaving both archived studies intact.
v2=fullfile(project,'experiments','counterfactual_v2');
addpath(v2);setup_cf(project,v2);addpath(where,'-begin');
plan=jsondecode(fileread(fullfile(where,'schedule.json')));
for i=shard:workers:numel(plan)
    q=plan(i);folder=fullfile(where,'runs',q.cohort,q.scene,num2str(q.seed),q.mode);
    if isfile(fullfile(folder,'outcome.json')) && isfile(fullfile(folder,'trajectory.mat')),continue;end
    fprintf('START %d %s %d %d %s\n',i,q.cohort,q.route,q.seed,q.mode);
    r=comparison_trial(q,folder);
    fprintf('END %d %s %d\n',i,r.stop,r.ticks);
end
end
