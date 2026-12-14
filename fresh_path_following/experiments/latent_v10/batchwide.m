function batchwide(project,here,manifest,worker,count)
setup10(project,here);
if worker==1 && any(strcmp(manifest,{'short','long','mirror'})),exam8(project,here,manifest);end
q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
for j=worker:count:numel(q)
    t=q(j);
    folder=fullfile(here,'runs',t.cohort,t.scene,num2str(t.seed),t.mode);
    if isfile(fullfile(folder,'outcome.json')),continue;end
    fprintf('Start %d %s %d %s\n',j,t.scene,t.seed,t.mode);
    trialwide(t,folder);fprintf('Done %d\n',j);
end
end
