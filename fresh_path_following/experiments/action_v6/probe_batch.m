function probe_batch(project,here,worker,count)
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);
mem=fullfile(project,'experiments','memory_v5');addpath(mem,fullfile(mem,'extended'),here,fullfile(here,'diagnostics'));
q=jsondecode(fileread(fullfile(here,'longrun.json')));q=q(strcmp({q.mode},'adaptive'));
for i=worker:count:numel(q)
    j=q(i);
    if isfile(fullfile(here,'runs','probe',j.scene,num2str(j.seed),'actions.mat')),continue;end
    d=load(fullfile(here,'runs',j.cohort,j.scene,num2str(j.seed),j.mode,'trajectory.mat'));
    action_test(d,here);
    fprintf('examined %d %s %d\n',i,j.scene,j.seed)
end
end
