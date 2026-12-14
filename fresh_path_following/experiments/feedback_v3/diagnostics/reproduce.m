function reproduce(project,here,worker,num)
% Validate each held-out comparator against the original driver. The new
% cohort switch is the same known timing as the held-out condition.
setup_feedback(project,here);
addpath(fullfile(project,'experiments','normal_measurement_v2'),fullfile(project,'experiments','fourway'));
schedule=jsondecode(fileread(fullfile(here,'holdout.json')));
which=ismember({schedule.mode},{'online','half','mhe','fixed','freeze10','freeze60'});
cases=schedule(which);
% Also verify unchanged controller decisions after adding the later arms.
cases=[cases;schedule(ismember({schedule.mode},{'hull','joint','jointNV','grid','fork'}))];
cases=[cases;jsondecode(fileread(fullfile(here,'development.json')))];
for f=["constrained","extensions"]
    a=jsondecode(fileread(fullfile(here,f+".json")));
    cases=[cases;a(ismember([a.route],[102181,244997]) & ismember([a.seed],[46337,51193]))]; %#ok<AGROW>
end
cols=setdiff(1:62,[36 37 62]);
for i=worker:num:numel(cases)
    q=cases(i);from=fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed),q.mode);
    dest=fullfile(here,'runs','replication',q.scene,num2str(q.seed),q.mode);
    original=load(fullfile(from,'trajectory.mat'));
    if ~isfile(fullfile(dest,'outcome.json'))
        if strcmp(q.cohort,'holdout') && ismember(q.mode,{'online','half','mhe','fixed','freeze10','freeze60'})
            q.cohort='new';
            if ismember(q.mode,{'fixed','mhe','freeze60'}),comparison_trial(q,dest);else,normal_trial(q,dest);end
        else
            feedback_trial(q,dest);
        end
    end
    d=load(fullfile(dest,'trajectory.mat'));
    assert(isequaln(original.trace(:,cols),d.trace(:,cols)) && isequaln(original.paramsLog,d.paramsLog))
    for name=["noise","rawNav","gates","reference","fieldLog"]
        assert(isequaln(original.(name),d.(name)))
    end
    assert(strcmp(d.result.stop,original.result.stop));
    fprintf('verified %d %d %s %d\n',q.route,q.seed,q.mode,d.result.ticks);
end
end
