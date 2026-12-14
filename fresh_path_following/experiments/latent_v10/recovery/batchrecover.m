function batchrecover(project,here,manifest,worker,count)
setup10(project,here);addpath(fullfile(here,'followup'),fullfile(here,'diagnostic'),fullfile(here,'reserve'));
if worker==1 && strcmp(manifest,'retest'),exam8(project,here,manifest);examload(project,here,manifest);end
q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
for j=worker:count:numel(q)
    t=q(j);
    folder=fullfile(here,'runs',t.cohort,t.scene,num2str(t.seed),t.mode);
    if isfile(fullfile(folder,'outcome.json')),continue;end
    fprintf('Start %d %s %d %s\n',j,t.scene,t.seed,t.mode);
    if strcmp(t.mode,'recover'),trialrecover(t,folder);elseif strcmp(t.mode,'reserve'),trialreserve(t,folder);elseif strcmp(t.mode,'trust'),trialtrust(t,folder);else,trialwide(t,folder);end;fprintf('Done %d\n',j);
end
end
