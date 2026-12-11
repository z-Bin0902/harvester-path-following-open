function run_dualtrack_study(phase,worker,workers)
% Run from fresh_path_following. 'all' builds, verifies, runs and replays.
if nargin<1,phase='all';end
if nargin<2,worker=1;workers=1;end
root=fileparts(mfilename('fullpath'));test=fullfile(root,'tests','dualtrack');
addpath(fullfile(root,'src'),test,fullfile(root,'tests','continual_omega','forecast'), ...
    fullfile(root,'tests','continual_omega'),fullfile(root,'tests','fast_online_omega','course'),fullfile(root,'tests','fast_online_omega'));
out=fullfile(root,'results','dualtrack_20261208');runtime=dualtrack.prepare();
archive=fullfile(root,'results','continual_omega_20261208','forecast');addpath(fullfile(archive,'runtime'));
if exist('forecast_rollout','file')~=3
    mex('-R2018a','CXXFLAGS=$CXXFLAGS -std=c++17 -O3','-outdir',runtime,fullfile(archive,'runtime','forecast_rollout.cpp'));
end
if exist('dualtrack_io_plan','file')~=3
    mex('-R2018a','CXXFLAGS=$CXXFLAGS -std=c++17 -O3','-outdir',runtime,'-output','dualtrack_io_plan',fullfile(test,'io_rollout.cpp'));
end
reg=jsondecode(fileread(fullfile(test,'protocol.json')));
old=jsondecode(fileread(fullfile(archive,'protocol.json')));sel=jsondecode(fileread(fullfile(archive,'selection.json')));
policy=struct('learner',old.learner,'selection',sel.bounded);
if ismember(string(phase),["prepare","all"])
    local=fullfile(tempdir,sprintf('dualtrack_setup_%d',feature('getpid')));
    Simulink.fileGenControl('set','CacheFolder',fullfile(local,'cache'),'CodeGenFolder',fullfile(local,'codegen'),'createDir',true);
    if ~isfolder(out),mkdir(out);end
    writejson(fullfile(out,'protocol.json'),reg);writejson(fullfile(out,'policy.json'),policy);
    for g=[reg.development_geometry;reg.evaluation_geometries(:)]'
        for n=[2 6]
            route=track_route(g,n); folder=fullfile(out,'roads',sprintf('r%d_%d',g,n));
            if ~isfolder(folder),mkdir(folder);end
            save(fullfile(folder,'route.mat'),'route','-v7');
            writematrix(route.samples,fullfile(folder,'reference.csv'));writematrix(route.gates,fullfile(folder,'turns.csv'));
            writematrix(route.terrainCenters,fullfile(folder,'mud_centers.csv'));
        end
    end
    build_dualtrack_harvester();
    track_check('physics',root,out,policy);
end
if string(phase)=="pilot" || string(phase)=="all"
    for mode=["base","adverse"]
        for arm=["geometry","online","freeze20","io","io20"]
            runOne(reg.development_geometry,2,mode,arm,reg.initialization_seeds(1),'development');
        end
    end
end
if string(phase)=="batch" || string(phase)=="all"
    index=0;
    for g=reg.evaluation_geometries(:)'
        for mode=string(reg.models(:))'
            for seed=reg.initialization_seeds(:)'
                for arm=string(reg.arms(:))'
                    for n=[2 6]
                        index=index+1;
                        if mod(index-1,workers)+1==worker,runOne(g,n,mode,arm,seed,'runs');end
                    end
                end
            end
        end
        for mode=["soil_only","nav_only"]
            for arm=["online","io"]
                index=index+1;
                if mod(index-1,workers)+1==worker,runOne(g,6,mode,arm,reg.initialization_seeds(1),'diagnostic');end
            end
        end
    end
end
if ismember(string(phase),["replay","all"])
    local=fullfile(tempdir,sprintf('dualtrack_replay_%d',feature('getpid')));
    Simulink.fileGenControl('set','CacheFolder',fullfile(local,'cache'),'CodeGenFolder',fullfile(local,'codegen'),'createDir',true);
    track_check('replay',root,out,policy);
end
    function runOne(g,n,mode,arm,seed,stage)
        folder=fullfile(out,stage,sprintf('r%d_%d',g,n),char(mode),char(arm),num2str(seed));
        if isfile(fullfile(folder,'run.mat')) || isfile(fullfile(folder,'error.json')),return;end
        if ~isfolder(folder),mkdir(folder);end
        pathfile=fullfile(out,'roads',sprintf('r%d_%d',g,n),'route.mat');file=load(pathfile,'route');
        try
            record=track_trial(file.route,mode,arm,seed,policy);
            temp=fullfile(folder,'pending.mat');save(temp,'record','-v7.3');movefile(temp,fullfile(folder,'run.mat'));
        catch err
            writejson(fullfile(folder,'error.json'),struct('reason',err.identifier,'detail',getReport(err,'extended','hyperlinks','off')));
            if strcmp(stage,'development'),rethrow(err);end
        end
    end
end
function writejson(name,data)
fp=fopen(name,'w');assert(fp>=0);guard=onCleanup(@()fclose(fp));fprintf(fp,'%s\n',jsonencode(data,'PrettyPrint',true));
end
