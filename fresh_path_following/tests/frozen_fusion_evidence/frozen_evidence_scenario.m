function run=frozen_evidence_scenario(c,v,modelFile)
% Approved two-condition contribution ablation; original production cores preserved.
run=simulate(c,v,modelFile,true,true);
end

function run=simulate(c,v,modelFile,fullPath,matrixMode)
if nargin<4, fullPath=false; end
if nargin<5, matrixMode=false; end
if matrixMode
    assert(v.matrix_restoration && v.stop_at_path_end && v.tEnd<=600 && ...
        v.wallLimit<=900 && ismember(v.vxRef,[.8,1.25,2]) && ...
        ismember(c.control_variant,["FUSION","MPC_ONLY_ABLATION"]), ...
        'PFCS:RestoredRL:Scope','Require explicit restoration matrix configuration.');
elseif fullPath
    assert(v.tEnd==75 && v.wallLimit==600 && v.stop_at_path_end && ...
        ismember(c.control_variant,["FUSION","MPC_ONLY_ABLATION"]), ...
        'PFCS:SharedRL:Scope','Only the approved full-straight pair is permitted.');
else
    assert(v.tEnd==10 && v.wallLimit==120 && ~isfield(c,'control_variant'), ...
        'PFCS:SharedRL:Scope','Keep the original ten-second case unchanged.');
end
assert((matrixMode || (v.vxRef==1.25 && c.path.name=="straight")) && v.initial_ey==.4 && ...
    v.initial_epsi==0 && v.initial_s==2 && ...
    c.mpc.uMax==deg2rad(32) && c.fusion.alpha_max==.8, ...
    'PFCS:SharedRL:Scope','Only the frozen straight scene is permitted.');
[~,token]=fileparts(tempname); [~,model]=fileparts(modelFile);
% checked() may return a string path; block-path concatenation below is char.
model=char(model);
assert(~bdIsLoaded(model),'PFCS:SharedRL:ModelOwnership','Do not replace an open model.');
cleanup=onCleanup(@()closeModel(model));
buildClock=tic;
wiring=buildHarness(model,c,v);
save_system(model,modelFile);
key=['PFCS_SHARED_RL_WALL_' token]; setappdata(0,key,false);
remaining=v.wallLimit;
if matrixMode, remaining=remaining-toc(buildClock); end
assert(remaining>0,'PFCS:RestoredRL:BuildBudget','Build exhausted the trajectory budget.');
watchdog=timer('ExecutionMode','singleShot','StartDelay',remaining, ...
    'TimerFcn',@(~,~)stopAtLimit(model,key));
guard=onCleanup(@()closeGuard(watchdog,key)); start(watchdog); clock=tic;
input=Simulink.SimulationInput(model);
input=input.setModelParameter('StartTime','0','StopTime',num2str(v.tEnd),'SimulationMode','normal');
out=sim(input); wall=toc(clock); timedOut=getappdata(0,key);
logs.truth=readLog(out,'fusion_truth',43,matrixMode);
logs.sensor=readLog(out,'fusion_sensor',12,matrixMode);
logs.provenance=readLog(out,'fusion_provenance',[],matrixMode);
logs.mhe_estimate=readLog(out,'fusion_mhe_estimate',15,matrixMode);
logs.mhe_diagnostic=readLog(out,'fusion_mhe_diagnostic',150,matrixMode);
logs.controller=readLog(out,'fusion_controller',30,matrixMode);
schema=fusion_shared_rl_output_schema();
logs.trace=readLog(out,'fusion_trace',schema.width,matrixMode);
logs.applied=readLog(out,'fusion_applied',1,matrixMode);
logs.environment=readLog(out,'fusion_environment',8,matrixMode);
run=struct('status',"EXPLORATORY_SHARED_RL_SHORT_LOOP",'conclusion_allowed',false, ...
    'policy_role',v.policy_role,'configuration',rmfield(c,'policy'),'scenario',v, ...
    'logs',logs,'wiring',wiring,'wall_clock_s',wall,'wall_clock_limit_s',v.wallLimit,'wall_timeout',timedOut);
run.completed=~timedOut && wall<v.wallLimit && abs(logs.truth.t(end)-v.tEnd)<1e-8 && ...
    all(logs.truth.values(:,31)>.5) && all(logs.controller.values(:,10)<.5) && ...
    all(logs.controller.values(logs.controller.values(:,11)>.5,5)>.5);
if fullPath
    valid=all(logs.truth.values(:,31)>.5) && all(logs.controller.values(:,10)<.5) && ...
        all(logs.controller.values(logs.controller.values(:,11)>.5,5)>.5);
    reached=logs.controller.values(end,3)>=c.path.totalLength;
    run.completed=~timedOut && wall<v.wallLimit && valid && reached;
    run.status="EXPLORATORY_FULL_STRAIGHT_ABLATION";
    run.control_variant=c.control_variant; run.end_reason="ABNORMAL";
    if valid && ~reached && ~timedOut, run.end_reason="TIME_LIMIT"; end
    if timedOut, run.end_reason="WALL_LIMIT"; end
    if run.completed, run.end_reason="PATH_END"; end
end
if matrixMode
    run.status="EXPLORATORY_RESTORED_SHARED_MATRIX";
    run.build_and_simulation_wall_s=toc(buildClock);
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
addSfun(model,'Fusion','frozen_evidence_controller_sfun','fusion_bundle');
inputs=[v.vxRef,zeros(1,5),v.muX,v.muY];
if isfield(v,'environment_data')
    assignin(mw,'frozen_environment',v.environment_data);
    add_block('simulink/Sources/From Workspace',[model '/Environment'], ...
        'VariableName','frozen_environment','Interpolate','on','OutputAfterFinalValue','Holding final value');
else
    add_block('simulink/Sources/Constant',[model '/Environment'],'Value',mat2str(inputs.'));
end
add_line(model,'Environment/1','Plant/2');
edges={'Plant/1','Sensor/1';'Sensor/1','MHE/1';'Sensor/3','MHE/2'; ...
    'Sensor/1','Fusion/1';'MHE/1','Fusion/2';'Fusion/1','Plant/1'};
for k=1:size(edges,1), add_line(model,edges{k,1},edges{k,2}); end
logMap={'Plant/1','truth';'Sensor/1','sensor';'Sensor/2','provenance'; ...
    'MHE/1','mhe_estimate';'MHE/2','mhe_diagnostic'; ...
    'Fusion/1','applied';'Fusion/2','controller';'Fusion/3','trace';'Environment/1','environment'};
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

function channel=readLog(out,name,width,matrixMode)
raw=out.get(name); t=double(raw.time(:)); a=squeeze(double(raw.signals.values));
if isempty(width), width=numel(a)/numel(t); end
if width==1
    a=a(:);
elseif matrixMode && size(a,1)==numel(t) && size(a,2)==width
    % New matrix branch: retain time-by-channel even for square logs.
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
function verifyEntry(file,manifestFile)
a=load(manifestFile,'run_lifecycle'); l=a.run_lifecycle;
assert(l.state=="SEALED",'PFCS:SharedRL:Seal','Source must be sealed.');
[~,name,ext]=fileparts(file);
index=find(string({l.manifest.relative_path})==string(name)+string(ext));
assert(isscalar(index),'PFCS:SharedRL:Manifest','Expected one source entry.');
d=dir(file);
assert(l.manifest(index).bytes==d.bytes && string(l.manifest(index).sha256)==fileHash(file), ...
    'PFCS:SharedRL:Manifest','Source differs from its manifest entry.');
end

function hash=fileHash(file)
fid=fopen(file,'rb'); assert(fid>=0); cleanup=onCleanup(@()fclose(fid));
digest=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid)
    bytes=fread(fid,1024*1024,'*uint8');
    if ~isempty(bytes), digest.update(typecast(bytes,'int8')); end
end
hash=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
end
