function wiring = speed_branch_harness(model,c,v)
%BUILD_HARNESS Diagnostic-only Plant/Sensor adapters; Truth is not a control input.
model=char(model);
assert(~bdIsLoaded(model),'SharedRL:ModelOwnership','Do not replace an open model.');
assert(v.role==c.purpose && ~c.arbiter.trained,'SharedRL:Scope','Role or arbiter mismatch.');
if c.purpose~="INTEGRATION_DIAGNOSTIC"
    shared_rl.speed_branch_protocol("case_validate",c.pilot_case);
    assert(isequal(c.pilot_case,v.pilot_case),'SharedRL:Scope','Case mismatch.');
end
new_system(model); mw=get_param(model,'ModelWorkspace');
assignin(mw,'shared_context',c); assignin(mw,'shared_plant',v.plant);
assignin(mw,'shared_sensor',v.sensor); assignin(mw,'shared_seed',v.seed);
assignin(mw,'shared_end',v.tEnd);
set_param(model,'SolverType','Variable-step','Solver','ode15s', ...
    'MaxStep','0.01','RelTol','1e-6','AbsTol','1e-8', ...
    'ReturnWorkspaceOutputs','on','SignalLogging','off','FastRestart','off');
addSfun(model,'Plant','plant_known_18state_sfun','shared_plant');
addSfun(model,'Sensor','sensor_sfun','shared_sensor,shared_seed,shared_end');
fn='shared_rl_speed_branch_controller_sfun';
if c.mode=="FUSION", fn='shared_rl_speed_branch_fusion_sfun'; end
if isfield(c,'legacy_policy')
    assert(c.purpose=="EVALUATION" && c.pilot_case.policy_stage=="ORIGINAL", ...
        'SharedRL:Split','Original Actor is evaluation only.');
    assignin(mw,'original_policy',c.legacy_policy); assignin(mw,'original_cfg',c.legacy_policy.cfg);
    assignin(mw,'shared_path',c.path); assignin(mw,'shared_reference',c.reference);
    addSfun(model,'Controller','rl_td3_preview_controller_sfun', ...
        'original_policy,shared_path,shared_reference,original_cfg');
else
    addSfun(model,'Controller',fn,'shared_context');
end
add_block('simulink/Sources/Constant',[model '/Environment'], ...
    'Value',mat2str([v.vxRef,zeros(1,5),v.muX,v.muY].'));
edges={'Environment/1','Plant/2';'Plant/1','Sensor/1'; ...
    'Sensor/1','Controller/1';'Controller/1','Plant/1'};
logMap={'Plant/1','truth';'Sensor/1','sensor';'Sensor/2','provenance'; ...
    'Controller/1','applied';'Controller/2','controller';'Controller/3','trace'};
if c.mode=="FUSION"
    assignin(mw,'shared_mhe',c.mhe); assignin(mw,'shared_path',c.path);
    assignin(mw,'shared_reference',c.reference);
    addSfun(model,'MHE','mhe_joint_sfun','shared_mhe,shared_sensor,shared_path,shared_reference');
    edges=[edges;{'Sensor/1','MHE/1';'Sensor/3','MHE/2';'MHE/1','Controller/2'}];
    logMap=[logMap;{'MHE/1','mhe_estimate';'MHE/2','mhe_diagnostic'}];
end
for k=1:size(edges,1), add_line(model,edges{k,1},edges{k,2}); end
for k=1:size(logMap,1)
    name=['Log_' logMap{k,2}];
    add_block('simulink/Sinks/To Workspace',[model '/' name], ...
        'VariableName',['shared_' logMap{k,2}],'SaveFormat','StructureWithTime', ...
        'MaxDataPoints','inf','Decimation','1');
    add_line(model,logMap{k,1},[name '/1']);
end
add_block('simulink/Signal Routing/Demux',[model '/Truth Monitor'],'Outputs','43');
add_block('simulink/Signal Routing/Demux',[model '/Control Monitor'],'Outputs','30');
add_line(model,'Plant/1','Truth Monitor/1'); add_line(model,'Controller/2','Control Monitor/1');
checks={'Truth Monitor/31','<=','Plant Invalid';'Control Monitor/10','>','Control Fault'; ...
    'Control Monitor/5','<=','Reference Invalid';'Control Monitor/11','>','Enabled'};
for k=1:size(checks,1)
    add_block('simulink/Logic and Bit Operations/Compare To Constant',[model '/' checks{k,3}], ...
        'relop',checks{k,2},'const','0.5');
    add_line(model,checks{k,1},[checks{k,3} '/1']);
end
% Reference invalidity must also stop when it disabled the policy itself.
add_block('simulink/Signal Routing/Demux',[model '/Sensor Monitor'],'Outputs','12');
add_line(model,'Sensor/1','Sensor Monitor/1');
add_block('simulink/Logic and Bit Operations/Logical Operator',[model '/Active Reference Failure'], ...
    'Operator','AND','Inputs','2');
add_line(model,'Reference Invalid/1','Active Reference Failure/1');
add_line(model,'Sensor Monitor/1','Active Reference Failure/2');
add_block('simulink/Logic and Bit Operations/Logical Operator',[model '/Any Failure'], ...
    'Operator','OR','Inputs','3');
add_line(model,'Plant Invalid/1','Any Failure/1'); add_line(model,'Control Fault/1','Any Failure/2');
add_line(model,'Active Reference Failure/1','Any Failure/3');
add_block('simulink/Sinks/Stop Simulation',[model '/Stop On Failure']);
add_line(model,'Any Failure/1','Stop On Failure/1');
if c.purpose~="INTEGRATION_DIAGNOSTIC"
    add_block('simulink/Logic and Bit Operations/Compare To Constant',[model '/Path Complete'], ...
        'relop','>=','const',num2str(c.path.totalLength));
    add_line(model,'Control Monitor/3','Path Complete/1');
    add_block('simulink/Sinks/Stop Simulation',[model '/Stop On Path Complete']);
    add_line(model,'Path Complete/1','Stop On Path Complete/1');
end
set_param(model,'SimulationCommand','update');
source=strings(size(edges,1),1); destination=source;
for k=1:size(edges,1)
    from=strsplit(edges{k,1},'/'); to=strsplit(edges{k,2},'/');
    src=get_param([model '/' from{1}],'PortHandles'); dst=get_param([model '/' to{1}],'PortHandles');
    line=get_param(dst.Inport(str2double(to{2})),'Line');
    assert(get_param(line,'SrcPortHandle')==src.Outport(str2double(from{2})), ...
        'SharedRL:Wiring','Unexpected controller/estimator wiring.');
    source(k)=edges{k,1}; destination(k)=edges{k,2};
end
ports=get_param([model '/Controller'],'PortHandles');
assert(numel(ports.Inport)==1+double(c.mode=="FUSION"),'SharedRL:Wiring','Unexpected controller input.');
wiring=table(source,destination,true(size(source)),'VariableNames',{'source','destination','verified'});
end
function addSfun(model,name,fn,parameters)
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/' name],'FunctionName',fn,'Parameters',parameters);
end
