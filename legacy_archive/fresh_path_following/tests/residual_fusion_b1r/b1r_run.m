function [r,elapsed,info]=b1r_run(root,scene,level,residual,doReset,wallLimit)
%B1R_RUN One stage-4 MP trajectory, optionally with the opt-in residual.
% Configuration identical to the MP arm of tests/mhe_actuator_stage4/stage4_case.m
% (matrix platform, empty load, unified scene, controller-side level K0..K4;
% Plant untouched). residual=[] runs the unchanged stack. doReset closes the
% persistent harness first (as stage 4 did for every case). A watchdog stops
% the simulation after wallLimit seconds; that run then counts as failed.
args=b1r_args(root,scene,level,residual);
if doReset, fixed_mpc_scenario_runner('reset'); end
[~,token]=fileparts(tempname); key=['PFCS_B1R_WALL_' regexprep(token,'[^A-Za-z0-9_]','_')];
setappdata(0,key,false);
watchdog=timer('ExecutionMode','singleShot','StartDelay',round(wallLimit),'TimerFcn',@(~,~)stopAll(key));
guard=onCleanup(@()closeGuard(watchdog,key)); start(watchdog);
watch=tic;
r=fixed_mpc_scenario_runner(args{:});
elapsed=toc(watch); timedOut=getappdata(0,key); clear guard
info=struct('scene',scene,'level',level,'timed_out',timedOut, ...
    'execution_status',string(r.execution_status),'termination',string(r.termination.logical_reason));
info.completed=~timedOut && r.execution_status=="COMPLETED" && r.termination.logical_reason=="PATH_END_REACHED";
end

function stopAll(key)
setappdata(0,key,true);
models=find_system('type','block_diagram');
for i=1:numel(models)
    if startsWith(models{i},'PFCS_FMPSR_') && ~strcmp(get_param(models{i},'SimulationStatus'),'stopped')
        set_param(models{i},'SimulationCommand','stop');
    end
end
end

function closeGuard(watchdog,key)
if isvalid(watchdog), stop(watchdog); delete(watchdog); end
if isappdata(0,key), rmappdata(0,key); end
end
