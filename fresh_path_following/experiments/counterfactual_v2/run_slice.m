function run_slice(project,study,stage,shard,workers)
cd(study);setup_cf(project,study);
list=jsondecode(fileread(fullfile(study,'schedule.json')));list=list([list.stage]==stage);
for i=shard:workers:numel(list)
    job=list(i);folder=fullfile(study,'runs',job.family,job.scene,num2str(job.seed),job.mode);
    if isfile(fullfile(folder,'outcome.json')) && isfile(fullfile(folder,'trajectory.mat')),continue;end
    fprintf('START %d/%d | %s %s %d %s\n',i,numel(list),job.family,job.scene,job.seed,job.mode);
    r=counterfactual_trial(job,folder,string(job.mode));
    fprintf('END %s %d\n',string(r.stop),r.ticks);
end
end
