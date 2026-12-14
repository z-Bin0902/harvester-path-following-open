function long_batch(project,here,manifest,worker,count)
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);
addpath(fullfile(project,'experiments','capacity_v4'));addpath(here,fullfile(here,'extended'));
q=jsondecode(fileread(fullfile(here,manifest)));
for i=worker:count:numel(q)
    j=q(i);folder=fullfile(here,'runs',j.cohort,j.scene,num2str(j.seed),j.mode);
    if isfile(fullfile(folder,'outcome.json')) && isfile(fullfile(folder,'trajectory.mat')),continue;end
    fprintf('START %d %s %d %d %s\n',i,j.scene,j.route,j.seed,j.mode)
    r=long_trial(j,folder);fprintf('END %d %s %d\n',i,r.stop,r.ticks);
end
end
