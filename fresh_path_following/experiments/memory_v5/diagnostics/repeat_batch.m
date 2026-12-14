function repeat_batch(project,here,worker,count)
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);
addpath(fullfile(project,'experiments','capacity_v4'));addpath(here,fullfile(here,'diagnostics'),fullfile(here,'extended'));
schedule=jsondecode(fileread(fullfile(here,'extended','schedule.json')));
target=strcmp({schedule.mode},'adaptive');
jobs=schedule(target);
for j=worker:count:numel(jobs)
    q=jobs(j);folder=fullfile(here,'runs','repeat',q.scene,num2str(q.seed));
    source=fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed),q.mode,'trajectory.mat');
    if isfile(fullfile(folder,'checked.json')),continue;end
    if ~isfile(fullfile(fileparts(source),'outcome.json')),continue;end
    a=repeat_trial(q,folder,source);
    fprintf('verified %d %s %d %d\n',q.route,q.pattern,q.seed,a.prefix)
end
end
