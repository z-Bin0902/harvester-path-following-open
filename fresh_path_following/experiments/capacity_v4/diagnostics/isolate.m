function isolate(project,here,worker,count)
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);addpath(here,fullfile(here,'diagnostics'));
schedule=jsondecode(fileread(fullfile(here,'holdout.json')));jobs=schedule(strcmp({schedule.mode},'gservo'));
for j=worker:count:numel(jobs)
    q=jobs(j);folder=fullfile(here,'runs','isolate',q.scene,num2str(q.seed));
    source=fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed),q.mode,'trajectory.mat');
    if isfile(fullfile(folder,'checked.json')),continue;end
    a=turn_trial(q,folder,source);
    fprintf('verified %d %d %d\n',q.route,q.seed,a.prefix)
end
end
