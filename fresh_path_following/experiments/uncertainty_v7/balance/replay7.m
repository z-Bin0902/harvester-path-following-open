function replay7(project,here,worker,count)
root=fullfile(project,'experiments');v3=fullfile(root,'feedback_v3');addpath(v3);setup_feedback(project,v3);
mem=fullfile(root,'memory_v5');act=fullfile(root,'action_v6');
addpath(fullfile(root,'capacity_v4'),mem,fullfile(mem,'extended'),act,fullfile(act,'speed'),here,fullfile(here,'balance'));
q=jsondecode(fileread(fullfile(here,'longrun.json')));
for j=worker:count:numel(q)
    t=q(j);folder=fullfile(here,'runs','matched',t.scene,num2str(t.seed),t.mode);
    if isfile(fullfile(folder,'branches.mat')),continue;end
    source=fullfile(here,'runs','longrun',t.scene,num2str(t.seed),t.mode,'trajectory.mat');
    fprintf('Replay %d %s %d %s\n',j,t.scene,t.seed,t.mode);
    branch7(t,folder,source);
end
end
