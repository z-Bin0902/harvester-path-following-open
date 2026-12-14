function transfer_batch(project,here,worker,count)
% New vehicles and paths, methods identical to the first held-out cohort.
addpath(here,fullfile(here,'transfer'));
action_batch(project,here,'transfer.json',worker,count);
q=jsondecode(fileread(fullfile(here,'transfer.json')));
for i=worker:count:numel(q)
    j=q(i);dir=fullfile(here,'runs','confirmation',j.scene,num2str(j.seed),j.mode);
    if isfile(fullfile(dir,'actions.mat')),continue;end
    d=load(fullfile(here,'runs',j.cohort,j.scene,num2str(j.seed),j.mode,'trajectory.mat'));
    confirm_actions(d,here);fprintf('Confirmed %d %s %d %s\n',i,j.scene,j.seed,j.mode)
end
end
