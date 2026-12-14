function intervene(project,here,worker,num)
% Exploratory verification on the six known fifth turns. Audit restored
% trajectory, identical prefix and first delivered channels against source.
setup_feedback(project,here);addpath(fullfile(here,'diagnostics'));
schedule=jsondecode(fileread(fullfile(here,'extensions.json')));
cases=schedule(ismember([schedule.route],[226381 267193]) & strcmp({schedule.mode},'joint'));
assert(numel(cases)==6);
labels=["joint","speedOnly","turnOnly","neither"];
for j=worker:num:numel(cases)
    q=cases(j);f=fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed));
    b=load(fullfile(f,'joint','trajectory.mat'));
    q.at=find(b.trace(:,2)>=b.gates(5,1) & b.additional(:,2)<2,1);
    assert(~isempty(q.at) && b.trace(q.at,2)<b.gates(5,3));
    for a=1:4
        q.mode=labels(a);q.nominalTurn=ismember(a,[2 4]);q.nominalSpeed=ismember(a,[3 4]);
        dest=fullfile(here,'runs','attribution',q.scene,num2str(q.seed),q.mode);
        if ~isfile(fullfile(dest,'outcome.json')),speed_probe_trial(q,dest);end
        z=load(fullfile(dest,'trajectory.mat'));k=q.at-1;if a==1,k=size(b.trace,1);end
        cols=setdiff(1:62,[36 37 62]);assert(isequaln(b.trace(1:k,cols),z.trace(1:k,cols)));
        assert(isequaln(b.paramsLog(1:k,:),z.paramsLog(1:k,:)) && z.result.complete)
        assert(isequaln(b.trace(q.at,1:14),z.trace(q.at,1:14)))
        actual(a,:)=[z.trace(q.at,16),z.additional(q.at,2)];
        fprintf('%d %d %s at %.1f verified\n',q.route,q.seed,q.mode,b.trace(q.at,1));
    end
    assert(isequal(actual([1,2],2),actual([2,1],2)) && all(actual(3:4,2)==2))
    assert(isequal(actual([1,2],1),actual([3 4],1)))
end
end
