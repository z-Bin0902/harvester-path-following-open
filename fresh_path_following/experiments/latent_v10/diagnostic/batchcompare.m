function batchcompare(project,here,worker,count)
setup10(project,here);addpath(fullfile(here,'followup'),fullfile(here,'diagnostic'));
qs=jsondecode(fileread(fullfile(here,'intervention.json')));
for j=worker:count:numel(qs)
    q=qs(j);
    folder=fullfile(here,'runs','intervention',q.scene,num2str(q.seed));
    if isfile(fullfile(folder,'compare.mat')),continue;end
    base=fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed),'trust');
    while ~isfile(fullfile(base,'outcome.json')),pause(5);end
    compare10(q,folder,fullfile(base,'trajectory.mat'));
    fprintf('Verified %d %s %d\n',j,q.scene,q.seed);
end
end
