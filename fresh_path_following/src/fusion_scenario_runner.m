function varargout=fusion_scenario_runner(action,varargin)
%FUSION_SCENARIO_RUNNER Two approved short wiring cases, no learned policy.
switch string(action)
    case "configuration"
        [varargout{1:2}]=configuration();
    case "simulate"
        varargout={simulate(varargin{:})};
    case "simulate_collection"
        varargout={simulate(varargin{:},"COLLECTION_ACCEPTANCE")};
    case "simulate_frozen_train"
        varargout={simulate(varargin{:},"FROZEN_POLICY_TRAIN")};
    otherwise
        error('PFCS:Fusion:RunnerAction','Unknown runner action.');
end
end

function [c,v]=configuration()
root=fileparts(fileparts(mfilename('fullpath')));
source=fullfile(root,'results','plant_mismatch','time_varying_disturbed_mismatch', ...
    'payload_ramp_force_1000N_20260917_205346_358');
loaded=load(fullfile(source,'raw_01_2.mat'),'run');
% Extract only declared path/configuration/provenance, never old logs/policy.
c.path=loaded.run.path; c.reference=loaded.run.refCfg;
c.mhe=loaded.run.meta.mhe_joint_config;
v.source_controller=loaded.run.meta.controller_summary;
v.seed=loaded.run.meta.request.seed;
v.source_file=string(fullfile(source,'raw_01_2.mat'));
v.source_lifecycle=load(fullfile(source,'run_lifecycle.mat'));
clear loaded;
base=init_pfcs18_params();
declaredNominal=base;
% The approved source froze its nominal tire scale at 1.10, before its
% payload/disturbance override. This is a declared configuration, not Truth.
declaredNominal.plant.Calpha0=1.10*declaredNominal.plant.Calpha0;
c.nom=fusion_mpc_nominal_model(declaredNominal);
assert(isequal(c.nom.modelGain,c.mhe.theta0), ...
    'PFCS:Fusion:Nominal','Frozen MHE and declared nominal model must agree.');
assert(isequal(c.nom.modelGain,v.source_controller.theta0));
c.sensor=sensor_config("SENS-IDEAL-SYNC");
spec=struct('parameter_source',"SYNTHETIC_CLOSED_LOOP_WIRING_TEST_NOT_TRAINING", ...
    'residual_max_rad',deg2rad(1),'alpha_max',.8,'alpha_initial',.2, ...
    'trust_window',3,'trust_weights',[1;4],'trust_threshold',.5,'trust_eta',.1, ...
    'theta_center',c.nom.modelGain,'theta_scale',abs(c.nom.modelGain), ...
    'theta_filter_tau_s',.2/log(2),'state_scale',[2;.5;3;1], ...
    'history_scale_rad',deg2rad(32),'initial_history_rad',[0;0], ...
    'reward_weights',[2;3;5;7],'violation_penalty',11);
c.fusion=fusion_config(spec); c.mpc=fusion_mpc_config(c.fusion); c.policy=@(~)0;
weightNames=fieldnames(v.source_controller.weights);
for k=1:numel(weightNames)
    key=weightNames{k}; assert(isequal(c.mpc.(key),v.source_controller.weights.(key)));
end
v.nominal_tire_scale=1.10;
v.preflight_note="Initial default nominal scale 1.0 failed equality before simulation; corrected once to the source frozen nominal scale 1.10. No MHE or source parameters changed.";
assert(c.path.name=="straight" && c.path.totalLength==60);
pathCheck=reference_path_validate(c.path,c.reference); assert(pathCheck.pass);
assert(c.mhe.Tsync==.2 && c.mhe.Ne==10 && c.sensor.Tsync==.2);
v.tEnd=8; v.wallLimit=120; v.vxRef=1.25; v.initial_s=2; v.initial_ey=.4;
v.initial_epsi=0; v.rhoCalpha=1.10;
v.muX=base.environment.mu_x; v.muY=base.environment.mu_y;
% Actual Plant is built only after the independent nominal snapshot is fixed.
v.plant=base.plant; v.plant.Calpha0=v.rhoCalpha*v.plant.Calpha0;
v.plant.massModel.time=[0;v.tEnd]; v.plant.massModel.payload=[0;0];
props=pfcs_mass_properties(v.plant.massModel,0);
q=reference_path_eval(c.path,v.initial_s); psi=q.psi+v.initial_epsi;
v.controlPointLever=c.reference.controlPointX-props.lr;
x=zeros(18,1); x(1)=q.X-v.initial_ey*sin(q.psi)-v.controlPointLever*cos(psi);
x(2)=q.Y+v.initial_ey*cos(q.psi)-v.controlPointLever*sin(psi);
x(3)=psi; x(4)=v.vxRef;
radius=v.plant.wheelRadius(:);
if isscalar(radius), radius=repmat(radius,4,1); end
assert(numel(radius)==4 && all(radius>0)); x(7:10)=v.vxRef./radius;
v.plant.x0=x; v.plant.m=props.m; v.plant.lf=props.lf; v.plant.lr=props.lr;
v.plant.hG=props.hG; v.plant.Iz=props.Iz;
v.conclusion_allowed=false; v.policy_role="CONSTANT_TEST_CALLBACK_NOT_TRAINED_RL";
end

function run=simulate(c,v,actorOutput,mode)
if nargin<4, mode="LEGACY_WIRING"; end
training=mode=="FROZEN_POLICY_TRAIN";
if training
    assert(v.tEnd==100 && v.wallLimit==180 && isa(actorOutput,'dlnetwork') && ...
        ismember(v.initial_ey,[-.35,.35]) && v.vxRef==1.25 && v.initial_s==2 && ...
        v.initial_epsi==0 && c.path.name=="straight" && c.path.totalLength==60 && ...
        ismember(v.seed,[2026092801,2026092802]),'PFCS:Fusion:Scope','Unapproved TRAIN scenario.');
    assert((v.probe.time_s==-1 && v.probe.value==0) || ...
        (ismember(v.probe.time_s,[4,16]) && ismember(v.probe.value,[-.25,.25])), ...
        'PFCS:Fusion:Scope','Unapproved single-tick probe.');
    actor=actorOutput; outputLayer=string(actor.Learnables.Layer)=="actor_output";
    assert(nnz(outputLayer)==2 && all(cellfun(@(x) all(extractdata(x)==0,'all'), ...
        actor.Learnables.Value(outputLayer))),'PFCS:Fusion:ZeroActor','TRAIN Actor must remain zero.');
    actorOutput=0;
else
    assert(v.tEnd==8 && v.wallLimit==120, ...
        'PFCS:Fusion:Scope','Only approved eight-second cases are accepted.');
end
if mode=="COLLECTION_ACCEPTANCE"
    assert(isa(actorOutput,'dlnetwork') && ismember(v.initial_ey,[-.4,.4]) && ...
        v.vxRef==1.25 && v.initial_s==2 && v.initial_epsi==0 && c.path.name=="straight", ...
        'PFCS:Fusion:Scope','Collection is limited to the two frozen zero-Actor cases.');
    actor=actorOutput;
    outputLayer=string(actor.Learnables.Layer)=="actor_output";
    assert(nnz(outputLayer)==2 && all(cellfun(@(x) all(extractdata(x)==0,'all'), ...
        actor.Learnables.Value(outputLayer))),'PFCS:Fusion:ZeroActor','Actor must start at zero output.');
    c.policy=@(o) double(extractdata(predict(actor,dlarray(o,'CB'))));
    actorOutput=0;
else
    assert(ismember(actorOutput,[0,.5]),'PFCS:Fusion:Scope','Unapproved callback.');
    c.policy=@(~)actorOutput;
end
[~,token]=fileparts(tempname); model=['PFCS_FUSION_' token];
if training
    probeSpec=v.probe;
    c.policy=@(o) frozenProbePolicy(o,actor,model,probeSpec);
    v.stop_at_path_end=true;
end
cleanup=onCleanup(@() closeModel(model));
wiring=buildHarness(model,c,v);
key=['PFCS_FUSION_WALL_' token]; setappdata(0,key,false);
watchdog=timer('ExecutionMode','singleShot','StartDelay',v.wallLimit, ...
    'TimerFcn',@(~,~) stopAtLimit(model,key));
guard=onCleanup(@() closeGuard(watchdog,key));
start(watchdog); clock=tic;
input=Simulink.SimulationInput(model);
input=input.setModelParameter('StartTime','0','StopTime',num2str(v.tEnd),'SimulationMode','normal');
out=sim(input); wall=toc(clock); timedOut=getappdata(0,key);
logs.truth=readLog(out,'fusion_truth',43);
logs.sensor=readLog(out,'fusion_sensor',12);
logs.provenance=readLog(out,'fusion_provenance',[]);
logs.mhe_estimate=readLog(out,'fusion_mhe_estimate',15);
logs.mhe_diagnostic=readLog(out,'fusion_mhe_diagnostic',150);
logs.controller=readLog(out,'fusion_controller',30);
logs.trace=readLog(out,'fusion_trace',40);
logs.applied=readLog(out,'fusion_applied',1);
run=struct('status',"EXPLORATORY_WIRING_ONLY",'conclusion_allowed',false, ...
    'policy_role',v.policy_role,'actor_normalized_output',actorOutput, ...
    'configuration',c,'scenario',v,'logs',logs,'wiring',wiring, ...
    'wall_clock_s',wall,'wall_clock_limit_s',v.wallLimit,'wall_timeout',timedOut);
run.completed=~timedOut && wall<v.wallLimit && abs(logs.truth.t(end)-v.tEnd)<1e-8 && ...
    all(logs.truth.values(:,31)>.5) && all(logs.controller.values(:,10)<.5) && ...
    all(logs.controller.values(logs.controller.values(:,11)>.5,5)>.5);
if mode=="COLLECTION_ACCEPTANCE" || training
    % Keep evidence/configuration, not a serialized deployable policy handle.
    run.configuration=rmfield(c,'policy');
    run.status="COLLECTION_ACCEPTANCE_ONLY";
end
if training
    valid=all(logs.truth.values(:,31)>.5) && all(logs.controller.values(:,10)<.5) && ...
        all(logs.controller.values(:,5)>.5);
    reached=logs.controller.values(end,3)>=c.path.totalLength;
    run.completed=~timedOut && wall<v.wallLimit && valid && reached;
    run.end_reason="ABNORMAL";
    if run.completed, run.end_reason="PATH_END"; end
    if valid && ~reached && ~timedOut, run.end_reason="TIME_LIMIT"; end
    run.status="FROZEN_POLICY_TRAIN_ONLY";
end
clear guard cleanup;
end

function wiring=buildHarness(model,c,v)
new_system(model); mw=get_param(model,'ModelWorkspace');
assignin(mw,'fusion_bundle',c); assignin(mw,'fusion_plant',v.plant);
assignin(mw,'fusion_sensor_cfg',c.sensor); assignin(mw,'fusion_mhe_cfg',c.mhe);
assignin(mw,'fusion_path',c.path); assignin(mw,'fusion_ref',c.reference);
assignin(mw,'fusion_seed',v.seed); assignin(mw,'fusion_end',v.tEnd);
set_param(model,'SolverType','Variable-step','Solver','ode15s', ...
    'MaxStep','0.01','RelTol','1e-6','AbsTol','1e-8', ...
    'ReturnWorkspaceOutputs','on','SignalLogging','off','FastRestart','off');
addSfun(model,'Plant','plant_known_18state_sfun','fusion_plant');
addSfun(model,'Sensor','sensor_sfun','fusion_sensor_cfg,fusion_seed,fusion_end');
addSfun(model,'MHE','mhe_joint_sfun','fusion_mhe_cfg,fusion_sensor_cfg,fusion_path,fusion_ref');
addSfun(model,'Fusion','fusion_controller_sfun','fusion_bundle');
inputs=[v.vxRef,zeros(1,5),v.muX,v.muY];
add_block('simulink/Sources/Constant',[model '/Environment'],'Value',mat2str(inputs.'));
add_line(model,'Environment/1','Plant/2');
edges={'Plant/1','Sensor/1';'Sensor/1','MHE/1';'Sensor/3','MHE/2'; ...
    'Sensor/1','Fusion/1';'MHE/1','Fusion/2';'Fusion/1','Plant/1'};
for k=1:size(edges,1), add_line(model,edges{k,1},edges{k,2}); end
logMap={'Plant/1','truth';'Sensor/1','sensor';'Sensor/2','provenance'; ...
    'MHE/1','mhe_estimate';'MHE/2','mhe_diagnostic'; ...
    'Fusion/1','applied';'Fusion/2','controller';'Fusion/3','trace'};
for k=1:size(logMap,1)
    name=['Log_' logMap{k,2}];
    add_block('simulink/Sinks/To Workspace',[model '/' name], ...
        'VariableName',['fusion_' logMap{k,2}],'SaveFormat','StructureWithTime', ...
        'MaxDataPoints','inf','Decimation','1');
    add_line(model,logMap{k,1},[name '/1']);
end
addFailureStop(model);
if isfield(v,'stop_at_path_end') && v.stop_at_path_end
    add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
        [model '/Path End Reached'],'relop','>=','const',num2str(c.path.totalLength));
    add_line(model,'Control Monitor/3','Path End Reached/1');
    add_block('simulink/Sinks/Stop Simulation',[model '/Stop At Path End']);
    add_line(model,'Path End Reached/1','Stop At Path End/1');
end
set_param(model,'SimulationCommand','update');
source=strings(size(edges,1),1); destination=source;
for k=1:size(edges,1)
    from=strsplit(edges{k,1},'/'); to=strsplit(edges{k,2},'/');
    src=get_param([model '/' from{1}],'PortHandles');
    dst=get_param([model '/' to{1}],'PortHandles');
    line=get_param(dst.Inport(str2double(to{2})),'Line');
    assert(get_param(line,'SrcPortHandle')==src.Outport(str2double(from{2})), ...
        'PFCS:Fusion:Wiring','Unexpected source block or port.');
    source(k)=edges{k,1}; destination(k)=edges{k,2};
end
ports=get_param([model '/Fusion'],'PortHandles');
assert(numel(ports.Inport)==2);
wiring=table(source,destination,true(size(source)), ...
    'VariableNames',{'source_port','destination_port','verified'});
end

function addSfun(model,name,fn,parameters)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/' name],'FunctionName',fn,'Parameters',parameters);
end

function value=frozenProbePolicy(observation,actor,model,probe)
% Scenario-time intervention, not an added Actor input or Plant-state read.
value=double(extractdata(predict(actor,dlarray(observation,'CB'))));
assert(value==0,'PFCS:Fusion:ZeroActor','Frozen network unexpectedly produced a residual.');
t=get_param(model,'SimulationTime');
if abs(t-probe.time_s)<1e-9, value=value+probe.value; end
end

function addFailureStop(model)
add_block('simulink/Signal Routing/Demux',[model '/Truth Monitor'],'Outputs','43');
add_block('simulink/Signal Routing/Demux',[model '/Control Monitor'],'Outputs','30');
add_line(model,'Plant/1','Truth Monitor/1'); add_line(model,'Fusion/2','Control Monitor/1');
signals={'Truth Monitor/31','<=','Plant Invalid';'Control Monitor/10','>','Control Fault'; ...
    'Control Monitor/5','<=','Reference Invalid';'Control Monitor/11','>','Enabled'};
for k=1:size(signals,1)
    add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
        [model '/' signals{k,3}],'relop',signals{k,2},'const','0.5');
    add_line(model,signals{k,1},[signals{k,3} '/1']);
end
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Active Reference Failure'],'Operator','AND','Inputs','2');
add_line(model,'Reference Invalid/1','Active Reference Failure/1');
add_line(model,'Enabled/1','Active Reference Failure/2');
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Any Failure'],'Operator','OR','Inputs','3');
add_line(model,'Plant Invalid/1','Any Failure/1');
add_line(model,'Control Fault/1','Any Failure/2');
add_line(model,'Active Reference Failure/1','Any Failure/3');
add_block('simulink/Sinks/Stop Simulation',[model '/Stop On Failure']);
add_line(model,'Any Failure/1','Stop On Failure/1');
end

function channel=readLog(out,name,width)
raw=out.get(name); t=double(raw.time(:)); a=squeeze(double(raw.signals.values));
if isempty(width), width=numel(a)/numel(t); end
if width==1
    a=a(:);
elseif size(a,1)==width && size(a,2)==numel(t)
    a=a.';
end
assert(~isempty(t) && all(isfinite(t)) && all(diff(t)>=0) && ...
    isequal(size(a),[numel(t),width]),'PFCS:Fusion:Log','Malformed log.');
channel=struct('t',t,'values',a);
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
