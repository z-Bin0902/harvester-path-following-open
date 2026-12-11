function run=shared_rl_path_speed_runner(d,policy,wallLimit,modelFile)
%SHARED_RL_PATH_SPEED_RUNNER Frozen shared Actor; original Plant/Analysis semantics.
% Harness, initialization and scoring adapter derive from current rl_td3_scenario_runner.
% No learner, exploration, Critic or arbitration evaluation is invoked.
p=shared_rl_path_speed_protocol(); a=d.row; shared_rl.policy("validate",policy,"EVALUATION");
assert(policy.identity==p.policy_identity && policy.warmstart_updates==2300 && policy.actor_updates==0);
assert(a.load_id=="empty" && a.sensor_profile_id=="SENS-IDEAL-SYNC" && ...
    ismember(a.speed_mps,p.speeds) && a.rho_calpha==1.1 && a.initial_ey_m==.4 && a.initial_epsi_rad==0);
assert(a.requested_duration_s<=p.single_simulation_seconds && wallLimit>0 && wallLimit<=p.single_wall_seconds);
assert(~isfile(modelFile),'SharedRL:Overwrite','Do not replace an existing model.');
path=d.path; vxRef=a.speed_mps; seed=a.random_seed; tEnd=a.requested_duration_s;
initialErrors=struct('ey',.4,'ePsi',0,'s',2); refCfg=reference_config();
pathReport=reference_path_validate(path,refCfg); assert(pathReport.pass);
scfg=sensor_config(a.sensor_profile_id); assert(scfg.Tsync==policy.cfg.Ts);
base=init_pfcs18_params(); [plant,overrideInfo]=applyPlantOverride(base.plant,struct('rhoCalpha',1.1));
plant=initializePlant(plant,path,vxRef,initialErrors,refCfg,tEnd,2,false);
% Analysis bridge only. The policy's frozen cfg remains untouched.
cfg=struct('Ts',policy.cfg.Ts,'action_upper_rad',policy.cfg.command_max, ...
    'action_lower_rad',-policy.cfg.command_max,'action_rate_limit_rad_s',policy.cfg.rate_max);
context=struct('status',"EXPLORATORY_NOT_OFFICIAL",'dataset_role',"EVALUATION", ...
    'study_purpose',"FROZEN_SHARED_ACTOR_PATH_SPEED_COMPARISON",'conclusion_allowed',false, ...
    'training_exploration',false,'plant_solver',"ode15s",'wall_clock_limit_s',wallLimit, ...
    'policy_artifact',struct('role',"FROZEN_REPAIRED_PRIMARY_ACTOR",'run_id',"check_20261018_225105_985", ...
    'directory',p.policy_source,'lifecycle_state',"SEALED",'integrity_status',"MATCH", ...
    'content_tree_sha256',"6760d2d8b8ba07a53c0e22f739f3d9cb14550be2ea62f4415791bd3e5c1b623c",'training_config_sha256',shared_rl.fingerprint(policy.cfg)));
c=struct('mode',"STANDALONE",'purpose',"EVALUATION",'cfg',policy.cfg,'policy',policy, ...
    'reference',refCfg,'path',path,'vref',vxRef,'arbiter',shared_rl.arbitration("empty"));
v=struct('plant',plant,'scfg',scfg,'seed',seed,'tEnd',tEnd,'path',path,'refCfg',refCfg, ...
    'cfg',cfg,'agent',policy,'vxRef',vxRef,'muX',base.environment.mu_x,'muY',base.environment.mu_y, ...
    'initialErrors',initialErrors,'loadId',"empty",'initialProgressM',2,'overrideInfo',overrideInfo, ...
    'runContext',context,'mismatch_enabled',false,'shared_context',c);
[~,model]=fileparts(char(modelFile));
assert(~bdIsLoaded(model),'SharedRL:ModelOwnership','Evaluation model already loaded.');
cleanup=onCleanup(@()closeHarness(model));
watch=tic; buildHarness(model,v); save_system(model,char(modelFile));
remaining=wallLimit-toc(watch); assert(remaining>0,'SharedRL:Budget','Model build exhausted wall budget.');
[watchdog,key]=startWallClockGuard(model,floor(remaining*1000)/1000);
guard=onCleanup(@()closeWallClockGuard(watchdog,key));
simulation=Simulink.SimulationInput(model);
simulation=simulation.setModelParameter('StartTime','0','StopTime',num2str(tEnd,'%.15g'),'SimulationMode','normal');
out=sim(simulation);
info=struct('wall_clock_s',toc(watch),'wall_clock_limit_s',wallLimit, ...
    'wall_clock_timeout_observed',wallClockGuardFired(key),'training_exploration',false);
logs=parseLogs(out); schema=shared_rl.schema(policy.cfg);
logs.policy_trace=readLog(out,'rleval_policy_trace',schema.width);
assert(isequal(logs.controller.t,logs.sensor.t),'SharedRL:Alignment','Controller and Sensor grids differ.');
run=makeRun(logs,path,refCfg,cfg,v,pathReport,info);
run.meta.shared_policy_identity=policy.identity; run.meta.frozen_policy_configuration=policy.cfg;
run.meta.initial_state18=plant.x0; run.meta.actor_updates=0; run.meta.critic_updates=0;
run.meta.shared_context=c; run.meta.policy_trace_schema=schema;
run.meta.plant_configuration=plant; run.meta.sensor_configuration=scfg;
run.role="EVALUATION"; run.origin="EVALUATION_ROLLOUT";
end

function [plant, info] = applyPlantOverride(basePlant, rawOverride)
if isempty(rawOverride)
    rawOverride = struct();
end
if ~isstruct(rawOverride) || ~isscalar(rawOverride)
    error('PFCS:RLTD3Runner:PlantOverride', ...
        'plantOverride must be empty or a scalar struct.');
end
fieldNames = string(fieldnames(rawOverride));
unsupported = setdiff(fieldNames, "rhoCalpha");
if ~isempty(unsupported)
    error('PFCS:RLTD3Runner:PlantOverrideField', ...
        'Unsupported plantOverride field %s.', unsupported(1));
end
rho = 1.0;
if isfield(rawOverride, 'rhoCalpha')
    validateattributes(rawOverride.rhoCalpha, {'numeric'}, ...
        {'real','finite','scalar','positive'}, mfilename, ...
        'plantOverride.rhoCalpha');
    rho = double(rawOverride.rhoCalpha);
end
plant = basePlant;
plant.Calpha0 = rho * plant.Calpha0;
if any(~isfinite(plant.Calpha0(:))) || any(plant.Calpha0(:) >= 0)
    error('PFCS:RLTD3Runner:CorneringStiffness', ...
        'The overridden Plant must preserve finite negative Calpha0 values.');
end
info = struct('rho_calpha', rho, ...
    'runtime_plant_parameter_reads_allowed', false, ...
    'runtime_truth_reads_allowed', false);
end

function context = normalizeRunContext(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:RLTD3Runner:RunContext', ...
        'runContext must be empty or a scalar struct.');
end
context = struct('status', "EXPLORATORY_NOT_OFFICIAL", ...
    'dataset_role', "DIAGNOSTIC_ONLY", ...
    'study_purpose', "RL_TD3_CONTROLLER_EVALUATION", ...
    'conclusion_allowed', false, ...
    'policy_artifact', defaultPolicyArtifact(), ...
    'wall_clock_limit_s', inf, 'training_exploration', false, ...
    'plant_solver', "ode23t");
names = {'status','dataset_role','study_purpose','conclusion_allowed', ...
    'policy_artifact'};
for k = 1:numel(names)
    if isfield(raw, names{k})
        context.(names{k}) = raw.(names{k});
    end
end
context.status = requireTextScalar(context.status, 'runContext.status');
context.dataset_role = requireTextScalar(context.dataset_role, ...
    'runContext.dataset_role');
context.study_purpose = requireTextScalar(context.study_purpose, ...
    'runContext.study_purpose');
if ~islogical(context.conclusion_allowed) || ...
        ~isscalar(context.conclusion_allowed) || context.conclusion_allowed
    error('PFCS:RLTD3Runner:RunContextConclusion', ...
        'runContext.conclusion_allowed must be scalar logical false.');
end
context.policy_artifact = normalizePolicyArtifact(context.policy_artifact);
% Explicit evaluation-only alignment; historical callers retain ode23t.
if isfield(raw, 'plant_solver')
    context.plant_solver = requireTextScalar(raw.plant_solver, 'plant_solver');
    if ~ismember(context.plant_solver, ["ode23t", "ode15s"])
        error('PFCS:RLTD3Runner:PlantSolver', 'Unsupported Plant solver.');
    end
end
if isfield(raw, 'wall_clock_limit_s')
    validateattributes(raw.wall_clock_limit_s, {'numeric'}, ...
        {'real','scalar','positive'});
    context.wall_clock_limit_s = double(raw.wall_clock_limit_s);
end
if isfield(raw, 'training_exploration')
    if ~islogical(raw.training_exploration) || ...
            ~isscalar(raw.training_exploration)
        error('PFCS:RLTD3Runner:TrainingExploration', ...
            'training_exploration must be scalar logical.');
    end
    context.training_exploration = raw.training_exploration;
end
end

function artifact = normalizePolicyArtifact(raw)
if ~isstruct(raw) || ~isscalar(raw)
    error('PFCS:RLTD3Runner:PolicyArtifact', ...
        'runContext.policy_artifact must be a scalar struct.');
end
artifact = defaultPolicyArtifact();
names = fieldnames(artifact);
for k = 1:numel(names)
    if isfield(raw, names{k})
        artifact.(names{k}) = raw.(names{k});
    end
    artifact.(names{k}) = requireTextScalar(artifact.(names{k}), ...
        "runContext.policy_artifact." + names{k});
end
end

function artifact = defaultPolicyArtifact()
artifact = struct('role', "UNSPECIFIED_TD3_POLICY", 'run_id', "", ...
    'directory', "", 'lifecycle_state', "", 'integrity_status', "", ...
    'content_tree_sha256', "", 'training_config_sha256', "");
end

function value = requireTextScalar(value, label)
if ~((ischar(value) && isrow(value)) || ...
        (isstring(value) && isscalar(value)))
    error('PFCS:RLTD3Runner:TextScalar', '%s must be a text scalar.', label);
end
value = string(value);
end

function plant = initializePlant(plant, path, vxRef, errors, refCfg, tEnd, ...
        initialProgressM,usingMismatch)
% Keep the same Plant-Known empty-load initialization as the RL trainer.
if ~usingMismatch
    plant.massModel.time = [0; tEnd];
    plant.massModel.payload = [0; 0];
end
props = pfcs_mass_properties(plant.massModel, 0);
maximumProgress = max(0.0, path.totalLength - refCfg.tolEdge);
if initialProgressM > maximumProgress
    error('PFCS:RLTD3Runner:InitialProgress', ...
        'Initial path progress must lie inside the declared path.');
end
q0 = reference_path_eval(path, initialProgressM);
psi0 = q0.psi + double(errors.ePsi);
Xc0 = q0.X - double(errors.ey) * sin(q0.psi);
Yc0 = q0.Y + double(errors.ey) * cos(q0.psi);
controlPointLever = refCfg.controlPointX - props.lr;
x0 = zeros(18, 1);
x0(1) = Xc0 - controlPointLever * cos(psi0);
x0(2) = Yc0 - controlPointLever * sin(psi0);
x0(3) = psi0;
x0(4) = vxRef;
wheelRadius = double(plant.wheelRadius(:));
if isscalar(wheelRadius)
    wheelRadius = repmat(wheelRadius, 4, 1);
end
if numel(wheelRadius) ~= 4 || any(~isfinite(wheelRadius)) || ...
        any(wheelRadius <= 0)
    error('PFCS:RLTD3Runner:WheelRadius', ...
        'Plant-Known wheel radii must be four positive finite values.');
end
x0(7:10) = vxRef ./ wheelRadius;
plant.x0 = x0;
plant.m = props.m;
plant.lf = props.lf;
plant.lr = props.lr;
plant.hG = props.hG;
plant.Iz = props.Iz;
end

function model = uniqueModelName()
[~, token] = fileparts(tempname);
token = regexprep(token, '[^A-Za-z0-9_]', '_');
model = ['PFCS_SHARED_PATH_' token];
end

function buildHarness(model, v)
new_system(model);
mw = get_param(model, 'ModelWorkspace');
assignin(mw, 'rleval_plant', v.plant);
assignin(mw, 'rleval_scfg', v.scfg);
assignin(mw, 'rleval_seed', v.seed);
assignin(mw, 'rleval_tEnd', v.tEnd);
assignin(mw, 'rleval_path', v.path);
assignin(mw, 'rleval_refCfg', v.refCfg);
assignin(mw, 'rleval_cfg', v.cfg);
assignin(mw, 'rleval_agent', v.agent);
assignin(mw, 'rleval_vxRef', v.vxRef);
assignin(mw, 'rleval_muX', v.muX);
assignin(mw, 'rleval_muY', v.muY);
if v.mismatch_enabled
    assignin(mw,'rleval_lateral_force',v.mismatch_forcing.lateral_force_data);
    assignin(mw,'rleval_force_height',v.mismatch_forcing.height_m);
end
set_param(model, 'SolverType', 'Variable-step', 'Solver', char(v.runContext.plant_solver), ...
    'MaxStep', '0.01', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off', ...
    'FastRestart', 'off', 'SimulationMode', 'normal');

add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Plant'], 'FunctionName', 'plant_known_18state_sfun', ...
    'Parameters', 'rleval_plant', 'Position', [650 180 830 280]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/Sensor'], 'FunctionName', 'sensor_sfun', ...
    'Parameters', 'rleval_scfg,rleval_seed,rleval_tEnd', ...
    'Position', [650 350 830 430]);
controllerFunction = 'shared_rl_controller_sfun';
assignin(mw,'shared_path_context',v.shared_context);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/RL TD3 Controller'], 'FunctionName',controllerFunction, ...
    'Parameters','shared_path_context','Position',[340 350 540 450]);
add_block('simulink/Sources/Constant', [model '/vxRef'], ...
    'Value', 'rleval_vxRef', 'Position', [420 140 480 160]);
for k = 1:5
    if v.mismatch_enabled && k==2
        add_block('simulink/Sources/From Workspace',[model '/Disturbance 2'], ...
            'VariableName','rleval_lateral_force','Interpolate','on', ...
            'OutputAfterFinalValue','Holding final value');
        continue;
    end
    add_block('simulink/Sources/Constant', [model sprintf('/Disturbance %d', k)], ...
        'Value', '0', 'Position', [420 170 + 25*k 480 190 + 25*k]);
end
if v.mismatch_enabled
    set_param([model '/Disturbance 5'],'Value','rleval_force_height');
    addLog(model,'Environment Log','rleval_environment',[890 110 1010 150]);
end
add_block('simulink/Sources/Constant', [model '/muX'], ...
    'Value', 'rleval_muX', 'Position', [420 320 480 340]);
add_block('simulink/Sources/Constant', [model '/muY'], ...
    'Value', 'rleval_muY', 'Position', [420 345 480 365]);
add_block('simulink/Signal Routing/Mux', [model '/Plant Inputs'], ...
    'Inputs', '8', 'Position', [550 170 560 340]);
addLog(model, 'Truth Log', 'rleval_truth', [890 190 1010 220]);
addLog(model, 'Sensor Log', 'rleval_sensor', [890 360 1010 390]);
addLog(model, 'Controller Log', 'rleval_controller', [570 450 700 480]);
addLog(model, 'Applied Log', 'rleval_applied', [510 100 630 130]);
addLog(model, 'Provenance Log', 'rleval_provenance', [890 400 1030 430]);
addFailureStop(model);

add_line(model, 'RL TD3 Controller/1', 'Plant/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/1', 'Applied Log/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/2', 'Controller Log/1', 'autorouting', 'on');
if isstruct(v.agent)
    addLog(model, 'Policy Trace Log', 'rleval_policy_trace', [570 640 700 670]);
    add_line(model, 'RL TD3 Controller/3', 'Policy Trace Log/1', 'autorouting', 'on');
end
add_line(model, 'vxRef/1', 'Plant Inputs/1', 'autorouting', 'on');
for k = 1:5
    add_line(model, sprintf('Disturbance %d/1', k), ...
        sprintf('Plant Inputs/%d', k + 1), 'autorouting', 'on');
end
add_line(model, 'muX/1', 'Plant Inputs/7', 'autorouting', 'on');
add_line(model, 'muY/1', 'Plant Inputs/8', 'autorouting', 'on');
add_line(model, 'Plant Inputs/1', 'Plant/2', 'autorouting', 'on');
if v.mismatch_enabled
    add_line(model,'Plant Inputs/1','Environment Log/1','autorouting','on');
end
add_line(model, 'Plant/1', 'Sensor/1', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Truth Log/1', 'autorouting', 'on');
add_line(model, 'Sensor/1', 'RL TD3 Controller/1', 'autorouting', 'on');
add_line(model, 'Sensor/1', 'Sensor Log/1', 'autorouting', 'on');
add_line(model, 'Sensor/2', 'Provenance Log/1', 'autorouting', 'on');
add_line(model, 'Plant/1', 'Failure Truth Demux/1', 'autorouting', 'on');
add_line(model, 'RL TD3 Controller/2', ...
    'Failure Controller Demux/1', 'autorouting', 'on');
assertHarnessIntegrity(model, controllerFunction);
end

function addFailureStop(model)
% Stop only after a failure event that already closes the scoring window.
% No path-end or time-horizon event is shortened by this monitor.
add_block('simulink/Signal Routing/Demux', ...
    [model '/Failure Truth Demux'], 'Outputs', '43', ...
    'Position', [1060 170 1065 350]);
add_block('simulink/Signal Routing/Demux', ...
    [model '/Failure Controller Demux'], 'Outputs', '30', ...
    'Position', [760 450 765 610]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Plant Invalid'], 'const', '0.5', 'relop', '<=', ...
    'Position', [1120 280 1190 310]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Reference Invalid'], 'const', '0.5', 'relop', '<=', ...
    'Position', [820 470 900 500]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Controller Fault'], 'const', '0.5', 'relop', '>', ...
    'Position', [820 525 900 555]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', ...
    [model '/Sensor Enabled'], 'const', '0.5', 'relop', '>', ...
    'Position', [820 580 900 610]);
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Enabled Reference Invalid'], 'Operator', 'AND', ...
    'Inputs', '2', 'Position', [940 470 990 515]);
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model '/Any Failure'], 'Operator', 'OR', 'Inputs', '3', ...
    'Position', [1230 430 1280 500]);
add_block('simulink/Sinks/Stop Simulation', ...
    [model '/Stop On Failure'], 'Position', [1320 440 1400 490]);

add_line(model, 'Failure Truth Demux/31', 'Plant Invalid/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/5', 'Reference Invalid/1', ...
    'autorouting', 'on');
add_line(model, 'Failure Controller Demux/10', 'Controller Fault/1', ...
    'autorouting', 'on');
add_block('simulink/Signal Routing/Demux',[model '/Failure Sensor Demux'],'Outputs','12');
add_line(model,'Sensor/1','Failure Sensor Demux/1');
add_line(model,'Failure Sensor Demux/1','Sensor Enabled/1');
add_line(model, 'Reference Invalid/1', ...
    'Enabled Reference Invalid/1', 'autorouting', 'on');
add_line(model, 'Sensor Enabled/1', ...
    'Enabled Reference Invalid/2', 'autorouting', 'on');
add_line(model, 'Plant Invalid/1', 'Any Failure/1', 'autorouting', 'on');
add_line(model, 'Controller Fault/1', 'Any Failure/2', ...
    'autorouting', 'on');
add_line(model, 'Enabled Reference Invalid/1', 'Any Failure/3', ...
    'autorouting', 'on');
add_line(model, 'Any Failure/1', 'Stop On Failure/1', ...
    'autorouting', 'on');
end

function addLog(model, name, variableName, position)
add_block('simulink/Sinks/To Workspace', [model '/' name], ...
    'VariableName', variableName, 'SaveFormat', 'Structure With Time', ...
    'Decimation', '1', 'MaxDataPoints', 'inf', 'Position', position);
end

function assertHarnessIntegrity(model, controllerFunction)
expected = {'Plant','plant_known_18state_sfun'; 'Sensor','sensor_sfun'; ...
    'RL TD3 Controller',controllerFunction};
for k = 1:size(expected, 1)
    if ~strcmp(get_param([model '/' expected{k,1}], 'FunctionName'), expected{k,2})
        error('PFCS:RLTD3Runner:HarnessFunction', ...
            'Unexpected S-function for %s.', expected{k,1});
    end
end
plant = get_param([model '/Plant'], 'PortHandles');
sensor = get_param([model '/Sensor'], 'PortHandles');
controller = get_param([model '/RL TD3 Controller'], 'PortHandles');
if sourceOf(controller.Inport(1)) ~= string([model '/Sensor']) || ...
        sourceOf(plant.Inport(1)) ~= string([model '/RL TD3 Controller']) || ...
        sourceOf(sensor.Inport(1)) ~= string([model '/Plant'])
    error('PFCS:RLTD3Runner:TruthIsolation', ...
        'The controller must see only Sensor/1; Truth is Analysis-only.');
end
expectedOutputCount = 3;
if numel(sensor.Outport) ~= 3 || numel(controller.Outport) ~= expectedOutputCount
    error('PFCS:RLTD3Runner:PortSchema', ...
        'The Sensor and RL controller port schemas are inconsistent.');
end
end

function name = sourceOf(inputPort)
line = get_param(inputPort, 'Line');
if line == -1
    name = "";
else
    name = string(get_param(get_param(line, 'SrcPortHandle'), 'Parent'));
end
end

function logs = parseLogs(simOut)
logs.truth = readLog(simOut, 'rleval_truth', 43);
logs.controller = readLog(simOut, 'rleval_controller', 30);
logs.sensor = readLog(simOut, 'rleval_sensor', 12);
logs.applied = readLog(simOut, 'rleval_applied', 1);
logs.provenance = readLog(simOut, 'rleval_provenance', []);
end

function channel = readLog(simOut, name, width)
raw = simOut.get(name);
if ~isstruct(raw) || ~isfield(raw, 'time') || ~isfield(raw, 'signals') || ...
        ~isfield(raw.signals, 'values')
    error('PFCS:RLTD3Runner:LogFormat', '%s is not a Structure With Time log.', name);
end
t = double(raw.time(:));
v = squeeze(double(raw.signals.values));
if isempty(width)
    width = numel(v) / max(numel(t), 1);
end
if width == 1
    v = v(:);
elseif ismatrix(v) && size(v, 1) == numel(t) && size(v, 2) == width
    % already time-by-channel
elseif ismatrix(v) && size(v, 2) == numel(t) && size(v, 1) == width
    v = v.';
elseif numel(t) == 1 && numel(v) == width
    v = reshape(v, 1, width);
else
    error('PFCS:RLTD3Runner:LogWidth', ...
        '%s has an unexpected logged signal orientation.', name);
end
if isempty(t) || any(~isfinite(t)) || any(diff(t) < 0) || ...
        size(v, 1) ~= numel(t) || size(v, 2) ~= width
    error('PFCS:RLTD3Runner:LogData', '%s log is incomplete or malformed.', name);
end
channel.t = t;
channel.values = v;
end

function run = makeRun(logs, path, refCfg, cfg, v, pathReport, runtimeInfo)
props = pfcs_mass_properties(v.plant.massModel, 0);
termination = determineLogicalTermination(logs, path, refCfg, v.tEnd, ...
    runtimeInfo);
analysisMeta = struct('run_status', "COMPLETED", ...
    'logical_end_time', termination.logical_time_s, ...
    'requested_duration', v.tEnd, ...
    'path_length', path.totalLength, ...
    'path_start_s', v.initialProgressM, ...
    'mu_x', v.muX, 'mu_y', v.muY, ...
    'uMax', cfg.action_upper_rad, ...
    'rateMax', v.plant.deltaRateMax, ...
    'deltaPhysicalMax', v.plant.deltaMax, ...
    'physicalRateMax', v.plant.deltaRateMax, ...
    'budgetSeconds', cfg.Ts);
run.status = v.runContext.status;
run.dataset_role = v.runContext.dataset_role;
run.study_purpose = v.runContext.study_purpose;
run.conclusion_allowed = v.runContext.conclusion_allowed;
run.execution_status = "COMPLETED";
run.path = path;
run.refCfg = refCfg;
run.logs = logs;
run.analysis_meta = analysisMeta;
run.config = struct('vx_ref_mps', v.vxRef, 'load_id', v.loadId, ...
    'sensor_profile', string(v.scfg.profile), 'random_seed', v.seed, ...
    'rho_calpha', v.overrideInfo.rho_calpha, ...
    'initial_ey_m', double(v.initialErrors.ey), ...
    'initial_epsi_rad', double(v.initialErrors.ePsi), ...
    'initial_s_m', v.initialProgressM, ...
    'requested_duration_s', v.tEnd, ...
    'policy_training_run', v.runContext.policy_artifact.run_id, ...
    'policy_content_tree_sha256', ...
        v.runContext.policy_artifact.content_tree_sha256);
run.meta = struct('status', run.status, 'dataset_role', run.dataset_role, ...
    'study_purpose', run.study_purpose, ...
    'conclusion_allowed', run.conclusion_allowed, ...
    'path_summary', struct('profile_id', string(path.name), ...
        'total_length_m', path.totalLength, 'validation_pass', pathReport.pass), ...
    'sensor_summary', struct('profile_id', v.scfg.profile, ...
        'sync_period_s', v.scfg.Tsync), ...
    'plant_summary', struct('mass_kg', props.m, 'payload_kg', props.mg, ...
        'yaw_inertia_kg_m2', props.Iz, 'lf_m', props.lf, 'lr_m', props.lr, ...
        'calpha0_n_per_rad', double(v.plant.Calpha0(:)).', ...
        'rho_calpha', v.overrideInfo.rho_calpha), ...
    'controller_summary', struct('sample_period_s', cfg.Ts, ...
        'ey_soft_limit_m', refCfg.eyMax, 'controller_classification', "SHARED_RL_FROZEN", ...
        'solver_semantics', "NOT_APPLICABLE", ...
        'inference_timing_semantics', ...
            "NOT_MEASURED_SHARED_ACTOR", ...
        'inference_timing_available', false, ...
        'controller_runtime_dependency', "FROZEN_SHARED_RL_STACK", ...
        'runtime_plant_parameter_reads_allowed', false, ...
        'runtime_truth_reads_allowed', false, ...
        'action_lower_rad', cfg.action_lower_rad, ...
        'action_upper_rad', cfg.action_upper_rad, ...
        'action_rate_limit_rad_s', cfg.action_rate_limit_rad_s, ...
        'policy_content_tree_sha256', ...
            v.runContext.policy_artifact.content_tree_sha256), ...
    'agent_artifact_role', v.runContext.policy_artifact.role, ...
    'policy_artifact', v.runContext.policy_artifact, ...
    'failure_stop_policy', ...
        "STOP_AFTER_PLANT_CONTROLLER_OR_REFERENCE_FAILURE", ...
    'wall_clock_limit_s', runtimeInfo.wall_clock_limit_s, ...
    'wall_clock_s', runtimeInfo.wall_clock_s, ...
    'wall_clock_timeout_observed', ...
        runtimeInfo.wall_clock_timeout_observed, ...
    'training_exploration', runtimeInfo.training_exploration, ...
    'logical_termination_reason', termination.logical_reason, ...
    'truth_isolation_wiring_verified', true);
run.termination = termination;
run.meta.plant_solver = v.runContext.plant_solver;
run.meta.plant_solver_settings = struct('MaxStep',0.01,'RelTol',1e-6,'AbsTol',1e-8);
if v.mismatch_enabled,run.meta.plant_variant=v.plant_variant;end
end

function termination = determineLogicalTermination(logs, path, refCfg, ...
        requestedTEnd, runtimeInfo)
truthValues = logs.truth.values;
controllerValues = logs.controller.values;
plantInvalidTime = firstEventTime(logs.truth.t, truthValues(:, 31) <= 0.5);
controllerFaultTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 10) > 0.5);
referenceInvalidTime = firstEventTime(logs.controller.t, ...
    logs.sensor.values(:,1) > 0.5 & controllerValues(:, 5) <= 0.5);
pathEndTime = firstEventTime(logs.controller.t, ...
    controllerValues(:, 3) >= path.totalLength - refCfg.tolEdge);
sensorEnabled = any(controllerValues(:, 11) > 0.5);
simulationFinalTime = max([logs.truth.t(end), logs.controller.t(end), ...
    logs.sensor.t(end), logs.applied.t(end)]);
earlyStop = simulationFinalTime < requestedTEnd - ...
    1e-9 * max(1, requestedTEnd);
if sensorEnabled
    sensorNeverTime = inf;
else
    sensorNeverTime = simulationFinalTime;
end
if runtimeInfo.wall_clock_timeout_observed
    horizonReason = "WALL_CLOCK_TIMEOUT";
elseif earlyStop
    horizonReason = "SIMULATION_STOPPED_EARLY";
else
    horizonReason = "TIME_HORIZON_REACHED";
end
eventTimes = [plantInvalidTime, controllerFaultTime, ...
    referenceInvalidTime, pathEndTime, sensorNeverTime, simulationFinalTime];
eventReasons = ["PLANT_INVALID", "CONTROLLER_FAULT", ...
    "REFERENCE_INVALID", "PATH_END_REACHED", "SENSOR_NEVER_ENABLED", ...
    horizonReason];
[logicalTime, eventIndex] = min(eventTimes);
termination = struct('logical_reason', eventReasons(eventIndex), ...
    'logical_time_s', logicalTime, ...
    'requested_stop_time_s', requestedTEnd, ...
    'simulation_final_time_s', simulationFinalTime, ...
    'path_end_reached', isfinite(pathEndTime), ...
    'path_end_time_s', finiteOrNaN(pathEndTime), ...
    'plant_invalid_observed', isfinite(plantInvalidTime), ...
    'controller_fault_observed', isfinite(controllerFaultTime), ...
    'reference_invalid_observed', isfinite(referenceInvalidTime), ...
    'sensor_ever_enabled', sensorEnabled, 'detail', "");
end

function [watchdog, key] = startWallClockGuard(model, limitS)
watchdog = [];
key = "";
if ~isfinite(limitS)
    return;
end
[~, token] = fileparts(tempname);
key = "PFCS_RLTD3_WATCHDOG_" + string(token);
setappdata(0, char(key), false);
watchdog = timer('ExecutionMode', 'singleShot', ...
    'StartDelay', limitS, 'TimerFcn', ...
    @(~,~) requestWallClockStop(model, key));
start(watchdog);
end

function requestWallClockStop(model, key)
if strlength(key) > 0
    setappdata(0, char(key), true);
end
if bdIsLoaded(model)
    try
        status = string(get_param(model, 'SimulationStatus'));
        if status ~= "stopped"
            set_param(model, 'SimulationCommand', 'stop');
        end
    catch
        % The synchronous simulation reports any primary failure itself.
    end
end
end

function fired = wallClockGuardFired(key)
fired = false;
if strlength(key) > 0 && isappdata(0, char(key))
    fired = logical(getappdata(0, char(key)));
end
end

function closeWallClockGuard(watchdog, key)
if ~isempty(watchdog) && isvalid(watchdog)
    stop(watchdog);
    delete(watchdog);
end
if strlength(key) > 0 && isappdata(0, char(key))
    rmappdata(0, char(key));
end
end

function restoreExploration(agent, value)
if isa(agent, 'rl.agent.rlTD3Agent') && isvalid(agent)
    agent.UseExplorationPolicy = value;
end
end

function time = firstEventTime(t, mask)
index = find(mask, 1, 'first');
if isempty(index)
    time = inf;
else
    time = t(index);
end
end

function value = finiteOrNaN(value)
if ~isfinite(value)
    value = NaN;
end
end

function closeHarness(model)
if bdIsLoaded(model)
    set_param(model, 'Dirty', 'off');
    close_system(model, 0);
end
end
