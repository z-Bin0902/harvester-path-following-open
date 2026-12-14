function replay8(project,here,manifest,worker,count)
root=fullfile(project,'experiments');
v3=fullfile(root,'feedback_v3');addpath(v3);setup_feedback(project,v3);
mem=fullfile(root,'memory_v5');act=fullfile(root,'action_v6');
addpath(fullfile(root,'capacity_v4'),mem,fullfile(mem,'extended'),act,fullfile(act,'speed'),fullfile(root,'uncertainty_v7'),fullfile(root,'uncertainty_v7','slip'),here,fullfile(here,'contrast'));
q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
q=q(strcmp({q.mode},'rateSlip'));
for j=worker:count:numel(q)
    t=q(j);folder=fullfile(here,'runs','matched',t.scene,num2str(t.seed),t.mode);
    if isfile(fullfile(folder,'branches.mat')),continue;end
    source=fullfile(here,'runs',manifest,t.scene,num2str(t.seed),t.mode,'trajectory.mat');
    fprintf('Replay %d %s %d %s\n',j,t.scene,t.seed,t.mode);
    limit=tic;
    while ~isfile(fullfile(fileparts(source),'outcome.json'))
        assert(toc(limit)<420,'Source run not available');pause(2);
    end
    branch8(t,folder,source);
end
end
