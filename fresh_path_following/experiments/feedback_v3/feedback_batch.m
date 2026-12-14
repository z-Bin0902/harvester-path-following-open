function feedback_batch(project,here,manifest,shard,workers)
setup_feedback(project,here);
jobs=jsondecode(fileread(fullfile(here,manifest)));
for i=shard:workers:numel(jobs)
    q=jobs(i);folder=fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed),q.mode);
    if isfile(fullfile(folder,'outcome.json')) && isfile(fullfile(folder,'trajectory.mat')),continue;end
    fprintf('START %d %s %d %d %s\n',i,q.cohort,q.route,q.seed,q.mode);
    r=feedback_trial(q,folder);
    fprintf('END %d %s %d\n',i,r.stop,r.ticks);
end
end
