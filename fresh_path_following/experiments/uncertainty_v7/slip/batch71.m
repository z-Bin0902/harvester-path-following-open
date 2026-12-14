function batch71(project,here,manifest,worker,count)
root=fullfile(project,'experiments');
v3=fullfile(root,'feedback_v3');addpath(v3);setup_feedback(project,v3);
mem=fullfile(root,'memory_v5');act=fullfile(root,'action_v6');
addpath(fullfile(root,'capacity_v4'),mem,fullfile(mem,'extended'),act,fullfile(act,'speed'),here,fullfile(here,'slip'));
q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
if strcmp(manifest,'repeat') && worker==1,exam71(project,here);end
for j=worker:count:numel(q)
    t=q(j);folder=fullfile(here,'runs',t.cohort,t.scene,num2str(t.seed),t.mode);
    done=isfile(fullfile(folder,'outcome.json'));
    need=strcmp(manifest,'repeat') && ~isfile(fullfile(folder,'actions.mat'));
    if done && ~need,continue;end
    fprintf('Start %d %s %d %s\n',j,t.scene,t.seed,t.mode);
    if ~done,trial71(t,folder);end
    if need,probes71(load(fullfile(folder,'trajectory.mat')),here);end
    fprintf('Done %d\n',j);
end
end
