function confirm(project,here)
% Exploratory conditional load probes. Deterministic replays from archived initial conditions.
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);addpath(here,fullfile(here,'diagnostics'));
jobs=jsondecode(fileread(fullfile(here,'holdout.json')));
cases=jobs(ismember({jobs.mode},{'joint','gservo'}));
for j=1:numel(cases)
    q=cases(j);folder=fullfile(here,'runs','conditional',q.scene,num2str(q.seed),q.mode);
    source=fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed),q.mode,'trajectory.mat');
    if isfile(fullfile(folder,'checked.json')),continue;end
    z=load_trial(q,folder,source);
    fprintf('verified events %d %d %s %d\n',q.route,q.seed,q.mode,z.prefix);
end
% Validate one counterfactual driver per development method against the original saved run.
for name=["development","geometry","servo"]
    jobs=jsondecode(fileread(fullfile(here,name+".json")));
    cases=jobs([jobs.route]==318263 & [jobs.seed]==127157);
    for j=1:numel(cases)
        q=cases(j);folder=fullfile(here,'runs','replication',q.mode);
        a=load(fullfile(here,'runs',q.cohort,q.scene,num2str(q.seed),q.mode,'trajectory.mat'));
        if ~isfile(fullfile(folder,'outcome.json')),capacity_trial(q,folder);end
        b=load(fullfile(folder,'trajectory.mat'));
        cols=setdiff(1:62,[36 37 62]);assert(isequaln(a.trace(:,cols),b.trace(:,cols)));
        for f=["gates","reference","rawNav","paramsLog","fieldLog","resources","additional","longitudinal","audit"]
            assert(isequaln(a.(f),b.(f)))
        end
        fprintf('verified earlier build %s\n',q.mode);
    end
end
end
