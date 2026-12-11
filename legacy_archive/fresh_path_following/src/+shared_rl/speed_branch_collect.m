function run = speed_branch_collect(c,v,modelFile)
%COLLECT Bounded diagnostic rollout. No learner calls, no TRAIN relabelling.
if isstring(c) && isscalar(c) && c=="decode_log"
    run=decodeLog(v,modelFile); return;
end
if c.purpose=="INTEGRATION_DIAGNOSTIC"
assert(v.role==c.purpose && ...
    v.tEnd==10 && v.wallLimit==120 && v.seed==2026101304 && ~c.arbiter.trained, ...
    'SharedRL:Scope','Only the approved diagnostic budget is supported.');
else
    shared_rl.speed_branch_protocol("case_validate",c.pilot_case);
    assert(isequal(c.pilot_case,v.pilot_case) && c.purpose==v.role && ...
        v.tEnd==c.pilot_case.duration && v.seed==c.pilot_case.seed && ...
        v.wallLimit>0 && v.wallLimit<=900 && ~c.arbiter.trained, ...
        'SharedRL:Scope','Pilot collection declaration mismatch.');
    assert((v.role=="TRAIN" && v.origin=="TRAIN_ROLLOUT") || ...
        (v.role=="EVALUATION" && v.origin=="EVALUATION_ROLLOUT"), ...
        'SharedRL:Split','Rollout origin mismatch.');
end
shared_rl.speed_branch_policy("validate",c.policy,c.purpose);
assert(~isfile(modelFile),'SharedRL:Overwrite','Do not overwrite a model.');
[~,model]=fileparts(char(modelFile));
assert(~bdIsLoaded(model),'SharedRL:ModelOwnership','Do not replace an open model.');
cleanup=onCleanup(@()closeModel(model)); %#ok<NASGU>
watch=tic; wiring=shared_rl.speed_branch_harness(model,c,v); save_system(model,char(modelFile));
remaining=v.wallLimit-toc(watch);
assert(remaining>0,'SharedRL:Budget','Model build exhausted the case budget.');
[~,token]=fileparts(tempname); key=['SHARED_RL_LIMIT_' token]; setappdata(0,key,false);
watchdog=timer('ExecutionMode','singleShot','StartDelay',floor(remaining*1000)/1000, ...
    'TimerFcn',@(~,~)stopAtLimit(model,key));
guard=onCleanup(@()closeGuard(watchdog,key)); %#ok<NASGU>
start(watchdog);
input=Simulink.SimulationInput(model);
input=input.setModelParameter('StartTime','0','StopTime',num2str(v.tEnd),'SimulationMode','normal');
out=sim(input); seconds=toc(watch); timedOut=getappdata(0,key);
logs=struct; names={'truth','sensor','provenance','applied','controller','trace'};
schema=shared_rl.schema(c.cfg); widths=[43,12,0,1,30,schema.width];
if isfield(c,'legacy_policy'), widths(end)=14; end
if c.mode=="FUSION"
    names=[names,{'mhe_estimate','mhe_diagnostic'}]; widths=[widths,15,150];
end
for k=1:numel(names), logs.(names{k})=readLog(out,['shared_' names{k}],widths(k)); end
reason="TIME_LIMIT";
if timedOut || seconds>=v.wallLimit, reason="WALL_LIMIT";
elseif any(logs.truth.values(:,31)<=.5), reason="PLANT_INVALID";
elseif any(logs.controller.values(:,10)>.5), reason="CONTROL_FAULT";
elseif c.purpose~="INTEGRATION_DIAGNOSTIC" && logs.controller.values(end,3)>=c.path.totalLength, reason="PATH_END";
elseif logs.truth.t(end)<v.tEnd-1e-8, reason="REFERENCE_FAILURE";
end
run=struct('role',v.role,'origin',v.origin,'mode',c.mode,'scenario',v, ...
    'policy_id',c.policy.identity,'policy_status',c.policy.status,'end_reason',reason, ...
    'logs',logs,'wiring',wiring,'wall_seconds',seconds,'wall_timeout',timedOut, ...
    'completed',reason=="PATH_END" || (reason=="TIME_LIMIT" && abs(logs.truth.t(end)-v.tEnd)<1e-8), ...
    'actor_updates',0,'critic_updates',0,'arbiter_updates',0,'conclusion_allowed',false);
run.environment_steps=ceil(logs.truth.t(end)/c.cfg.Ts-1e-9);
% Export only measurements and controller records to the transition builder.
measured=struct('sensor',logs.sensor,'controller',logs.controller,'trace',logs.trace);
if isfield(c,'legacy_policy')
    run.policy_id=c.legacy_policy.source_sha256; run.policy_status="ORIGINAL_FROZEN";
    run.transitions={}; run.transition_report=struct('role',"EVALUATION",'count',0);
else
    [run.transitions,run.transition_report]=shared_rl.transitions(measured,c, ...
        v.episode_id,reason,logs.truth.t(end));
end
end
function channel=readLog(out,name,width)
channel=decodeLog(out.get(name),width);
end
function channel=decodeLog(raw,width)
t=double(raw.time(:)); a=squeeze(double(raw.signals.values));
if width==0, width=numel(a)/numel(t); end
if width==1, a=a(:);
elseif size(a,1)~=numel(t) && size(a,1)==width && size(a,2)==numel(t), a=a.';
end
assert(~isempty(t) && all(isfinite(t)) && all(diff(t)>=0) && ...
    isequal(size(a),[numel(t),width]) && all(isfinite(a),'all'), ...
    'SharedRL:Log','Missing, nonfinite or malformed log.');
[t,index]=unique(t,'last'); channel=struct('t',t,'values',a(index,:));
end
function stopAtLimit(model,key)
setappdata(0,key,true);
if bdIsLoaded(model) && ~strcmp(get_param(model,'SimulationStatus'),'stopped')
    set_param(model,'SimulationCommand','stop');
end
end
function closeGuard(watchdog,key)
if isvalid(watchdog), stop(watchdog); delete(watchdog); end
if isappdata(0,key), rmappdata(0,key); end
end
function closeModel(model)
if bdIsLoaded(model), set_param(model,'Dirty','off'); close_system(model,0); end
end
