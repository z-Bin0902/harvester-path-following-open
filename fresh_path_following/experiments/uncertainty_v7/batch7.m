function batch7(project,here,manifest,worker,count)
root=fullfile(project,'experiments');
v3=fullfile(root,'feedback_v3');addpath(v3);setup_feedback(project,v3);
mem=fullfile(root,'memory_v5');act=fullfile(root,'action_v6');
addpath(fullfile(root,'capacity_v4'),mem,fullfile(mem,'extended'),act,fullfile(act,'speed'),here);
q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
if strcmp(manifest,'longrun') && worker==1,action_exam(project,here);end
for j=worker:count:numel(q)
    t=q(j);folder=fullfile(here,'runs',t.cohort,t.scene,num2str(t.seed),t.mode);
    done=isfile(fullfile(folder,'outcome.json'));
    need=strcmp(manifest,'longrun') && ~isfile(fullfile(folder,'actions.mat'));
    if done && ~need,continue;end
    fprintf('Start %d %s %d %s\n',j,t.scene,t.seed,t.mode);
    if strcmp(manifest,'fork')
        source=fullfile(act,'runs','speedtest',t.scene,num2str(t.seed),'joint','trajectory.mat');
        fork7(t,folder,source);
    else
        if ~done,trial7(t,folder);end
        if need,probes7(load(fullfile(folder,'trajectory.mat')),here);end
    end
    fprintf('Done %d\n',j);
end
end
