function run_fleet(stage,worker)
test=fileparts(mfilename('fullpath'));root=fileparts(fileparts(test));out=fullfile(root,'results','fleet_online_20261208');
addpath(test,fullfile(root,'src'),fullfile(root,'tests','dualtrack'),fullfile(root,'tests','dualtrack_value'), ...
    fullfile(root,'results','dualtrack_value_20261208','runtime'),fullfile(out,'runtime'));dualtrack.prepare();
p=jsondecode(fileread(fullfile(test,'protocol.json')));arms=string(p.arms);
if stage=="replay" || stage=="replay_extra",fleet_replay(worker,p,out,stage=="replay_extra");return;end
if stage=="extra_prepare"
    ext=jsondecode(fileread(fullfile(out,'supplement_protocol.json')));
    for j=1:numel(ext.environments),saveRoad(ext.environments(j),out,ext.omega_counts(j));end
    return;
end
if stage=="prepare"
    if ~isfolder(fullfile(out,'roads')),mkdir(fullfile(out,'roads'));end
    check_wheel(root,out);
    for id=unique([p.training_environments(:);p.test_environments(:)])'
        saveRoad(id,out,[]);
    end
    copyfile(fullfile(test,'protocol.json'),fullfile(out,'protocol.json'));return;
end
chain=ceil(worker/2);arm=arms(mod(worker-1,2)+1);seed=p.policy_seeds(chain);saved=[];
base=fullfile(out,sprintf('chain%d',chain),arm);if ~isfolder(base),mkdir(base);end
if stage=="extra"
    ext=jsondecode(fileread(fullfile(out,'supplement_protocol.json')));a=load(fullfile(base,'round06','checkpoint.mat'));saved=a.saved;
    for id=ext.environments(:)'
        folder=fullfile(base,'extra06',string(id));if isfile(fullfile(folder,'finished.json')),continue;end
        if ~isfolder(folder),mkdir(folder);end
        a=load(fullfile(out,'roads',string(id),'course.mat'));fprintf('START extra %s %d\n',arm,id);
        final=fleet_drive(a.road,a.e,seed,arm,saved,false,folder,arm=="shared");
        save(fullfile(folder,'test_end.mat'),'final','-v7');
        f=fopen(fullfile(folder,'finished.json'),'w');fprintf(f,'true\n');fclose(f);
        fprintf('DONE extra %s %d\n',arm,id);
    end
    return;
end
if stage=="train" || stage=="all"
    for r=1:p.training_rounds
        id=p.training_environments(chain,r);folder=fullfile(base,sprintf('round%02d',r));cp=fullfile(folder,'checkpoint.mat');
        if isfile(cp),a=load(cp);saved=a.saved;continue;end
        if ~isfolder(folder),mkdir(folder);end
        a=load(fullfile(out,'roads',string(id),'course.mat'));fprintf('START training %d %s %d\n',r,arm,id);
        saved=fleet_drive(a.road,a.e,seed,arm,saved,true,folder,false);
        tmp=fullfile(folder,'checkpoint-writing.mat');save(tmp,'saved','-v7');movefile(tmp,cp);
        fprintf('DONE training %d %s %d\n',r,arm,id);
    end
end
if startsWith(stage,"test") || stage=="all"
    for r=p.checkpoints_for_test(:)'
        if stage~="all" && stage~="test" && stage~="test"+string(r),continue;end
        saved=[];
        if r>0,a=load(fullfile(base,sprintf('round%02d',r),'checkpoint.mat'));saved=a.saved;end
        for id=p.test_environments(:)'
            folder=fullfile(base,sprintf('test%02d',r),string(id));if isfile(fullfile(folder,'finished.json')),continue;end
            if ~isfolder(folder),mkdir(folder);end
            a=load(fullfile(out,'roads',string(id),'course.mat'));fprintf('START test %d %s %d\n',r,arm,id);
            final=fleet_drive(a.road,a.e,seed,arm,saved,false,folder,r==6 && arm=="shared");
            save(fullfile(folder,'test_end.mat'),'final','-v7');
            f=fopen(fullfile(folder,'finished.json'),'w');fprintf(f,'true\n');fclose(f);
            fprintf('DONE test %d %s %d\n',r,arm,id);
        end
    end
end
end

function saveRoad(id,out,expected)
road=fleet_road(id);e=fleet_environment(road);folder=fullfile(out,'roads',string(id));if ~isfolder(folder),mkdir(folder);end
        if ~isempty(expected),assert(size(road.gates,1)==expected);end
        save(fullfile(folder,'course.mat'),'road','e','-v7');
        samples=road.samples;gates=road.gates;maneuvers=road.maneuvers;segments=road.segments; %#ok<NASGU>
        save(fullfile(folder,'geometry.mat'),'samples','gates','maneuvers','segments','-v7.3');
        f=fopen(fullfile(folder,'environment.json'),'w');fprintf(f,'%s',jsonencode(e));fclose(f);
end
