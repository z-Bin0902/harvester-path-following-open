function exitbatch9(project,here,manifest,worker,count)
assert(strcmp(manifest,'exits'));setup9(project,here);
for k=["mirror","long"]
    q=jsondecode(fileread(fullfile(here,k+".json")));q=q(strcmp({q.mode},'sync'));
    for j=worker:count:numel(q)
        t=q(j);folder=fullfile(here,'runs','exits',t.scene,num2str(t.seed));
        if isfile(fullfile(folder,'exits.mat')),continue;end
        source=fullfile(here,'runs',k,t.scene,num2str(t.seed),'sync','trajectory.mat');
        lim=tic;while ~isfile(fullfile(fileparts(source),'outcome.json')),pause(2);assert(toc(lim)<420);end
        fprintf('Start %s %d\n',k,j);
        exit9(t,folder,source);fprintf('Done %s %d\n',k,j);
    end
end
end
