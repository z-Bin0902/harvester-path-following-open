function experience(project,here,group)
v3=fullfile(project,'experiments','feedback_v3');addpath(v3);setup_feedback(project,v3);addpath(here);
if strcmp(group,'old'),base=v3;else,base=here;end
schedule=jsondecode(fileread(fullfile(base,'holdout.json')));
cases=schedule(strcmp({schedule.mode},'hull'));
assert(~isempty(cases))
for j=1:numel(cases)
    q=cases(j);folder=fullfile(here,'runs','experience',q.scene,num2str(q.seed));
    source=fullfile(base,'runs',q.cohort,q.scene,num2str(q.seed),'hull','trajectory.mat');
    if isfile(fullfile(folder,'checked.json')),continue;end
    q.budget=300;
    result=experience_trial(q,folder,source);
    fprintf("verified %d %d %d\n",q.route,q.seed,result.arms)
end
end
