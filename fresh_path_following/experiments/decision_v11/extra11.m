function extra11(project,here,manifest,worker,count)
b=fullfile(project,'experiments','latent_v10');addpath(b);setup10(project,b);
addpath(fullfile(b,'diagnostic'),here);
cd(fullfile(here,'sensitivity'));
assert(contains(which('joint11.Policy'),'sensitivity'));
if worker==1 && strcmp(manifest,'bare'),exam8(project,here,manifest);examload(project,here,manifest);end
q=jsondecode(fileread(fullfile(here,[manifest '.json'])));
for j=worker:count:numel(q)
    t=q(j);
    folder=fullfile(here,'runs',t.cohort,t.scene,num2str(t.seed),t.mode);
    if isfile(fullfile(folder,'outcome.json')),continue;end
    fprintf('Start %d %s %d %s %s\n',j,t.scene,t.seed,t.cohort,t.mode);
    trial11(t,folder);fprintf('Done %d\n',j);
end
end
