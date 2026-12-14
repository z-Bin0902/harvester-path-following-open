function splitbatch9(project,here,manifest,worker,count)
assert(strcmp(manifest,'split'));setup9(project,here);
for k=["mirror","long"]
    q=jsondecode(fileread(fullfile(here,k+".json")));q=q(strcmp({q.mode},'sync'));
    for j=worker:count:numel(q)
        t=q(j);folder=fullfile(here,'runs','split',t.scene,num2str(t.seed));
        if isfile(fullfile(folder,'split.mat')),continue;end
        source=fullfile(here,'runs',k,t.scene,num2str(t.seed),'sync','trajectory.mat');
        lim=tic;while ~isfile(fullfile(fileparts(source),'outcome.json')),pause(2);assert(toc(lim)<420);end
        fprintf('Start %s %d\n',k,j);
        split9run(t,folder,source);fprintf('Done %s %d\n',k,j);
    end
end
end
