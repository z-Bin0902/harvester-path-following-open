function batch9(project,here,manifest,worker,count)
setup9(project,here);
if strcmp(manifest,'fork')
    q=jsondecode(fileread(fullfile(here,'prefix.json')));
else
    q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
end
for j=worker:count:numel(q)
    t=q(j);
    if strcmp(manifest,'fork')
        folder=fullfile(here,'runs','fork',t.scene,num2str(t.seed));
        if isfile(fullfile(folder,'branches.mat')),continue;end
        fprintf('Start %d %s %d\n',j,t.scene,t.seed);
        branch9(t,folder,fullfile(project,'experiments','lookup_v8','runs',t.cohort,t.scene,num2str(t.seed),'sync','trajectory.mat'));
    else
        folder=fullfile(here,'runs',t.cohort,t.scene,num2str(t.seed),t.mode);
        if isfile(fullfile(folder,'outcome.json')),continue;end
        fprintf('Start %d %s %d %s\n',j,t.scene,t.seed,t.mode);
        trial9(t,folder);
    end
    fprintf('Done %d\n',j);
end
end
