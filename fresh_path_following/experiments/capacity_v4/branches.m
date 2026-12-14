function branches(project,here)
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);addpath(here);
for batch=["holdout","extensions"]
    schedule=jsondecode(fileread(fullfile(v3,batch+".json")));
    cases=schedule(strcmp({schedule.mode},'joint'));
    for j=1:numel(cases)
        q=cases(j);turn=0;
        if ismember(q.route,[226381 267193 402107]),turn=5;end
        if q.route==318263,turn=6;end
        if batch=="extensions" && turn==0,continue;end
        folder=fullfile(here,'runs','probes',q.scene,num2str(q.seed));
        source=fullfile(v3,'runs',q.cohort,q.scene,num2str(q.seed),'joint','trajectory.mat');
        if isfile(fullfile(folder,'checked.json')),continue;end
        r=branch_trial(q,folder,source,turn);
        fprintf("verified %d %d %d\n",q.route,q.seed,r.prefix)
    end
end
end
