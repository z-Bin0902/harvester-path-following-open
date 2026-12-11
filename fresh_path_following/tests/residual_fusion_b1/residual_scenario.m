function run=residual_scenario(c,v,wallLimit)
%RESIDUAL_SCENARIO One B1 residual-fusion closed loop on the matrix platform.
% Same Plant/Sensor/joint-MHE wiring, failure stop, path-end stop and wall
% watchdog as tests/frozen_fusion_evidence/frozen_evidence_scenario (matrix
% branch); the controller block is residual_controller_sfun. In-memory model only.
[~,token]=fileparts(tempname); model=['RESB1_' strrep(token,'-','_')];
model=model(1:min(end,60));
cleanup=onCleanup(@()closeModel(model));
build=tic; buildHarness(model,c,v);
key=['PFCS_RESB1_WALL_' token]; setappdata(0,key,false);
watchdog=timer('ExecutionMode','singleShot','StartDelay',max(1,wallLimit-toc(build)), ...
    'TimerFcn',@(~,~)stopAtLimit(model,key));
guard=onCleanup(@()closeGuard(watchdog,key)); start(watchdog); clock=tic;
input=Simulink.SimulationInput(model);
input=input.setModelParameter('StartTime','0','StopTime',num2str(v.tEnd),'SimulationMode','normal');
exception=[];
try
    out=sim(input);
catch ME
    out=[]; exception=struct('identifier',string(ME.identifier),'message',string(ME.message));
end
wall=toc(clock); timedOut=getappdata(0,key);
ix=residual_runtime("trace_index",c);
logs=struct();
if ~isempty(out)
    logs.truth=readLog(out,'resb1_truth',43); logs.sensor=readLog(out,'resb1_sensor',12);
    logs.mhe_estimate=readLog(out,'resb1_mhe_estimate',15); logs.controller=readLog(out,'resb1_controller',30);
    logs.trace=readLog(out,'resb1_trace',ix.width); logs.applied=readLog(out,'resb1_applied',1);
end
run=struct('scene',v.scene,'level',v.level,'mode',c.residual.mode,'logs',logs,'wall_s',wall, ...
    'build_and_sim_s',toc(build),'wall_timeout',timedOut,'exception',exception,'conclusion_allowed',false);
run.completed=false; run.path_end=false; run.failure=true;
if ~isempty(out) && isempty(exception)
    ctl=logs.controller.values;
    valid=all(logs.truth.values(:,31)>.5) && all(ctl(:,10)<.5) && all(ctl(ctl(:,11)>.5,5)>.5);
    run.path_end=ctl(end,3)>=c.path.totalLength;
    run.failure=~valid;
    run.completed=~timedOut && valid && run.path_end;
end
clear guard cleanup;
end

function buildHarness(model,c,v)
new_system(model); mw=get_param(model,'ModelWorkspace');
assignin(mw,'resb1_bundle',c); assignin(mw,'resb1_plant',v.plant);
assignin(mw,'resb1_sensor_cfg',c.sensor); assignin(mw,'resb1_mhe_cfg',c.mhe);
assignin(mw,'resb1_path',c.path); assignin(mw,'resb1_ref',c.reference);
assignin(mw,'resb1_seed',v.seed); assignin(mw,'resb1_end',v.tEnd);
set_param(model,'SolverType','Variable-step','Solver','ode15s','MaxStep','0.01','RelTol','1e-6', ...
    'AbsTol','1e-8','ReturnWorkspaceOutputs','on','SignalLogging','off','FastRestart','off');
addSfun(model,'Plant','plant_known_18state_sfun','resb1_plant');
addSfun(model,'Sensor','sensor_sfun','resb1_sensor_cfg,resb1_seed,resb1_end');
addSfun(model,'MHE','mhe_joint_sfun','resb1_mhe_cfg,resb1_sensor_cfg,resb1_path,resb1_ref');
addSfun(model,'Fusion','residual_controller_sfun','resb1_bundle');
add_block('simulink/Sources/Constant',[model '/Environment'],'Value',mat2str([v.vxRef,zeros(1,5),v.muX,v.muY].'));
add_line(model,'Environment/1','Plant/2');
edges={'Plant/1','Sensor/1';'Sensor/1','MHE/1';'Sensor/3','MHE/2'; ...
    'Sensor/1','Fusion/1';'MHE/1','Fusion/2';'Fusion/1','Plant/1'};
for k=1:size(edges,1), add_line(model,edges{k,1},edges{k,2}); end
logMap={'Plant/1','truth';'Sensor/1','sensor';'MHE/1','mhe_estimate'; ...
    'Fusion/1','applied';'Fusion/2','controller';'Fusion/3','trace'};
for k=1:size(logMap,1)
    name=['Log_' logMap{k,2}];
    add_block('simulink/Sinks/To Workspace',[model '/' name],'VariableName',['resb1_' logMap{k,2}], ...
        'SaveFormat','StructureWithTime','MaxDataPoints','inf','Decimation','1');
    add_line(model,logMap{k,1},[name '/1']);
end
add_block('simulink/Signal Routing/Demux',[model '/Truth Monitor'],'Outputs','43');
add_block('simulink/Signal Routing/Demux',[model '/Control Monitor'],'Outputs','30');
add_line(model,'Plant/1','Truth Monitor/1'); add_line(model,'Fusion/2','Control Monitor/1');
signals={'Truth Monitor/31','<=','Plant Invalid';'Control Monitor/10','>','Control Fault'; ...
    'Control Monitor/5','<=','Reference Invalid';'Control Monitor/11','>','Enabled'};
for k=1:size(signals,1)
    add_block('simulink/Logic and Bit Operations/Compare To Constant',[model '/' signals{k,3}], ...
        'relop',signals{k,2},'const','0.5');
    add_line(model,signals{k,1},[signals{k,3} '/1']);
end
add_block('simulink/Logic and Bit Operations/Logical Operator',[model '/Active Reference Failure'], ...
    'Operator','AND','Inputs','2');
add_line(model,'Reference Invalid/1','Active Reference Failure/1'); add_line(model,'Enabled/1','Active Reference Failure/2');
add_block('simulink/Logic and Bit Operations/Logical Operator',[model '/Any Failure'],'Operator','OR','Inputs','3');
add_line(model,'Plant Invalid/1','Any Failure/1'); add_line(model,'Control Fault/1','Any Failure/2');
add_line(model,'Active Reference Failure/1','Any Failure/3');
add_block('simulink/Sinks/Stop Simulation',[model '/Stop On Failure']); add_line(model,'Any Failure/1','Stop On Failure/1');
add_block('simulink/Logic and Bit Operations/Compare To Constant',[model '/Path End Reached'], ...
    'relop','>=','const',num2str(c.path.totalLength));
add_line(model,'Control Monitor/3','Path End Reached/1');
add_block('simulink/Sinks/Stop Simulation',[model '/Stop At Path End']); add_line(model,'Path End Reached/1','Stop At Path End/1');
end

function addSfun(model,name,fn,parameters)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/' name], ...
    'FunctionName',fn,'Parameters',parameters);
end

function channel=readLog(out,name,width)
raw=out.get(name); t=double(raw.time(:)); a=squeeze(double(raw.signals.values));
if width==1
    a=a(:);
elseif ~(size(a,1)==numel(t) && size(a,2)==width) && size(a,1)==width && size(a,2)==numel(t)
    a=a.';
end
assert(~isempty(t) && isequal(size(a),[numel(t),width]),'PFCS:ResidualB1:Log','Malformed log %s.',name);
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
