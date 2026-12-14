function branch_batch(project,here,worker,count)
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);
addpath(fullfile(project,'experiments','capacity_v4'));mem=fullfile(project,'experiments','memory_v5');addpath(mem,fullfile(mem,'extended'),here,fullfile(here,'diagnostics'));
schedule=jsondecode(fileread(fullfile(mem,'extended','schedule.json')));
target=strcmp({schedule.mode},'adaptive');
jobs=schedule(target);
for j=worker:count:numel(jobs)
    q=jobs(j);folder=fullfile(here,'runs','fork',q.scene,num2str(q.seed));
    source=fullfile(mem,'runs',q.cohort,q.scene,num2str(q.seed),q.mode,'trajectory.mat');
    if isfile(fullfile(folder,'checked.json')),continue;end
    if ~isfile(fullfile(fileparts(source),'outcome.json')),continue;end
    a=branch_trial(q,folder,source);
    fprintf('verified %d %s %d %d\n',q.route,q.pattern,q.seed,a.prefix)
end
end
