function run_dualtrack_value_learning(stage,worker,workers)
% Online terminal value and active exploration on the independent tracked plant.
if nargin<2,worker=1;workers=1;end
root=fileparts(mfilename('fullpath'));test=fullfile(root,'tests','dualtrack_value');
out=fullfile(root,'results','dualtrack_value_20261208');runtime=fullfile(out,'runtime');
addpath(fullfile(root,'src'),fullfile(root,'tests','dualtrack'),test);
dualtrack.prepare();reg=jsondecode(fileread(fullfile(test,'protocol.json')));
if string(stage)=="prepare"
    if ~isfolder(runtime),mkdir(runtime);end
    source=fullfile(test,'value_plan.cpp');
    if strcmp(mexext,'mexmaca64') && isfile('/Library/Developer/CommandLineTools/usr/bin/clang++')
        [status,message]=system(sprintf('/bin/sh "%s" "%s" "%s" "%s"',fullfile(test,'build_macos.sh'), ...
            matlabroot,source,fullfile(runtime,['dualtrack_value_plan.' mexext])));
        assert(status==0,'%s',message);
    else
        mex('-R2018a','CXXFLAGS=$CXXFLAGS -std=c++17 -O3','-outdir',runtime,'-output','dualtrack_value_plan',source);
    end
    addpath(runtime);copyfile(fullfile(test,'protocol.json'),fullfile(out,'protocol.json'));
    for g=[reg.development_roads;reg.old_roads;reg.new_roads]'
        for m=[2,6]
            route=track_route(g,m);d=fullfile(out,'roads',sprintf('r%d_%d',g,m));
            if ~isfolder(d),mkdir(d);end
            save(fullfile(d,'route.mat'),'route','-v7');
            writematrix(route.samples,fullfile(d,'reference.csv'));writematrix(route.gates,fullfile(d,'turns.csv'));
        end
    end
    % Prove that zero value/zero exploration reproduces the archived search.
    random=RandStream('mt19937ar','Seed',2817);worst=0;
    for i=1:8
        c=.035*randn(random,6,3);s=.1*randn(random,6,1);k=.1*randn(random,28,1);
        warm=.3*randn(random,28,1);[old,cost]=dualtrack_io_plan(c,s,k,2,warm);
        [new,log]=dualtrack_value_plan(c,s,k,2,warm,zeros(16,1),zeros(6),zeros(3,1));
        worst=max([worst;abs(old-new);abs(cost-log(1))]);
    end
    assert(worst<1e-11);jsonOut(fullfile(out,'planner_parity.json'),struct('samples',8,'maximum_difference',worst));return
end
addpath(runtime);index=0;stage=string(stage);
if stage=="development"
    configs=[0 0;.35 0;1 0;0 .035;0 .14];
    tags=["model","c035","c100","a035","a140"];
    arms=["model","critic","critic","active","active"];
    for g=reg.development_roads'
        r=loadRoad(g,6);
        for j=1:numel(tags)
            if ~assigned(),continue;end
            folder=fullfile(out,'development',char(tags(j)),sprintf('r%d_6',g));
            drive(r,"adverse",arms(j),reg.development_seed,reg.development_seed, ...
                  struct('gain',configs(j,1),'margin',configs(j,2)),[],struct(),folder);
        end
    end
    return;
end
cfg=jsondecode(fileread(fullfile(out,'selection.json')));budgets=reg.budgets_s(:)';
for cohort=["historical","new"]
    if cohort=="new",roads=reg.new_roads;seeds=reg.new_seeds;modes=["adverse","mechanical"];
    else,roads=reg.old_roads;seeds=reg.old_seeds;modes="adverse";end
    for g=roads'
        r=loadRoad(g,6);r2=loadRoad(g,2);
        for seed=seeds'
            for mode=modes
                base=fullfile(out,'runs',char(cohort),sprintf('r%d_6',g),char(mode));
                for arm=string(reg.arms(:))'
                    folder=fullfile(base,char(arm),num2str(seed));
                    if stage=="formal" && assigned()
                        b=[];if cohort=="new" && mode=="adverse",b=budgets;end
                        drive(r,mode,arm,seed,seed,cfg,b,struct(),folder);
                    elseif stage=="probe" && cohort=="new" && mode=="adverse"
                        for j=1:numel(budgets)
                            if ~assigned(),continue;end
                            dirProbe=fullfile(out,'probes',sprintf('r%d_6',g),char(arm),num2str(seed),sprintf('s%d',budgets(j)));
                            if existDone(dirProbe),continue;end
                            source=fullfile(folder,'checkpoints.mat');
                            if ~isfile(source)
                                assert(isfile(fullfile(folder,'error.json')),'Missing checkpoint source.');cp=[];
                            else
                                snapshots=load(source,'checkpoints');cp=snapshots.checkpoints{j};
                            end
                            if isempty(cp)
                                jsonOut(fullfile(dirProbe,'error.json'),struct('reason','BUDGET_NOT_REACHED'));continue;
                            end
                            drive(r,mode,arm,seed,seed+27183,cfg,[],struct('par',cp),dirProbe);
                        end
                    end
                end
            end
            if stage=="formal" && assigned()
                dirFork=fullfile(out,'forks',char(cohort),sprintf('r%d_2',g),num2str(seed));
                branches=["zero","entry","exit"];
                if all(arrayfun(@(tag)existDone(fullfile(dirFork,tag)),branches)),continue;end
                [prefix,~,f]=value_trial(r2,"adverse","model",seed,seed,cfg,[],struct('capture',true));
                if isempty(f)
                    for tag=branches
                        jsonOut(fullfile(dirFork,tag,'error.json'),struct('reason',prefix.finish,'detail','Did not reach the first exit.'));
                    end
                    continue;
                end
                if ~isfolder(dirFork),mkdir(dirFork);end
                checkpoint=rmfield(f,{'agent','prefix'});
                for prop=string(properties(f.agent))'
                    if prop~="path",checkpoint.controller.(prop)=f.agent.(prop);end
                end
                save(fullfile(dirFork,'first_exit.mat'),'checkpoint','-v7');
                for arm=branches
                    drive(r2,"adverse",arm,seed,seed,cfg,[],struct('fork',f),fullfile(dirFork,arm));
                end
            end
        end
    end
end
    function result=assigned()
        index=index+1;result=mod(index-1,workers)+1==worker;
    end
    function road=loadRoad(g,m)
        raw=load(fullfile(out,'roads',sprintf('r%d_%d',g,m),'route.mat'),'route');road=raw.route;
    end
end
function yes=existDone(folder)
yes=isfile(fullfile(folder,'run.mat')) || isfile(fullfile(folder,'error.json'));
end
function drive(r,mode,arm,seed,driver,cfg,b,start,folder)
if existDone(folder),return;end
if ~isfolder(folder),mkdir(folder);end
try
    [record,checkpoints]=value_trial(r,mode,arm,seed,driver,cfg,b,start);
    if ~isempty(b),save(fullfile(folder,'checkpoints.mat'),'checkpoints','-v7');end
    tmp=fullfile(folder,'pending.mat');save(tmp,'record','-v7.3');movefile(tmp,fullfile(folder,'run.mat'));
catch err
    jsonOut(fullfile(folder,'error.json'),struct('reason',err.identifier,'detail',getReport(err,'extended','hyperlinks','off')));
    rethrow(err);
end
end
function jsonOut(file,data)
d=fileparts(file);if ~isfolder(d),mkdir(d);end
f=fopen(file,'w');assert(f>=0);guard=onCleanup(@()fclose(f));fprintf(f,'%s\n',jsonencode(data,'PrettyPrint',true));
end
