function run = rl_td3_mhe_state_scenario_runner(path, vxRef, loadId, sensorProfile, ...
        seed, initialErrors, tEnd, agent, plantOverride, runContext, plantVariant, mheCfg)
%RL_TD3_MHE_STATE_SCENARIO_RUNNER Isolated frozen-policy MHE-state experiment.
% Derived from the current independent RL runner; original runner is untouched.
% Adds Sensor-only joint MHE. There is no MPC control core in this harness.
%
% This runner is deliberately independent of fixed_mpc_scenario_runner.
% The Actor receives Sensor-derived observations and causal MHE states; Truth goes to
% Sensor and Analysis logs.  It creates an in-memory harness per scenario
% and never changes Fixed-MPC, MHE, Plant-Known or Sensor configuration.
% Optional PLANTOVERRIDE currently accepts only rhoCalpha.  Optional
% RUNCONTEXT supplies immutable exploratory labels and sealed-policy
% provenance; neither optional input is connected to the controller port.

if nargin < 9 || isempty(plantOverride)
    plantOverride = struct();
end
if nargin < 10 || isempty(runContext)
    runContext = struct();
end
if nargin<11,plantVariant=[];end
usingMismatch=~isempty(plantVariant);
assert(nargin==12 && isstruct(mheCfg),'Explicit frozen MHE config required.');

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(rootDir, fullfile(rootDir, 'src'));
validateattributes(vxRef, {'numeric'}, {'real','finite','scalar','positive'}, ...
    mfilename, 'vxRef');
validateattributes(seed, {'numeric'}, {'real','finite','scalar','nonnegative','integer'}, ...
    mfilename, 'seed');
validateattributes(tEnd, {'numeric'}, {'real','finite','scalar','positive'}, ...
    mfilename, 'tEnd');
if ~isstruct(initialErrors) || ~isscalar(initialErrors) || ...
        ~isfield(initialErrors, 'ey') || ~isfield(initialErrors, 'ePsi')
    error('PFCS:RLTD3Runner:InitialErrors', ...
        'initialErrors must declare finite ey and ePsi scalars.');
end
validateattributes(initialErrors.ey, {'numeric'}, {'real','finite','scalar'});
validateattributes(initialErrors.ePsi, {'numeric'}, {'real','finite','scalar'});
initialProgressM = 2.0;
if isfield(initialErrors, 's')
    validateattributes(initialErrors.s, {'numeric'}, ...
        {'real','finite','scalar','nonnegative'});
    initialProgressM = double(initialErrors.s);
end
loadId = lower(string(loadId));
if usingMismatch
    assert(loadId=="variant",'PFCS:MismatchPlant:LoadId','Use loadId="variant" with a mismatch Plant.');
elseif loadId ~= "empty"
    error('PFCS:RLTD3Runner:Load', ...
        'This approved RL evaluation runner accepts only the empty load.');
end

refCfg = reference_config();
pathReport = reference_path_validate(path, refCfg);
if ~pathReport.pass
    error('PFCS:RLTD3Runner:Path', 'Reference-path validation failed.');
end
cfg = rl_td3_config();
isPreview = isstruct(agent) && isfield(agent, 'schema_version') && ...
    string(agent.schema_version) == "PFCS_RL_TD3_PREVIEW_POLICY_V1";
if isPreview
    cfg = agent.cfg;
end
scfg = sensor_config(sensorProfile);
assert(isPreview && scfg.profile=="SENS-IDEAL-SYNC");
assert(abs(mheCfg.Tsync-cfg.Ts)<1e-12 && mheCfg.Ne==10);
assert(~agent.UseExplorationPolicy,'Only a frozen deterministic Actor is allowed.');
if abs(cfg.Ts - scfg.Tsync) > 1e-12
    error('PFCS:RLTD3Runner:SampleTime', ...
        'RL-TD3 and Sensor/1 synchronization periods must agree.');
end

base = init_pfcs18_params();
if usingMismatch
    assert(isempty(plantOverride) || (isstruct(plantOverride) && isempty(fieldnames(plantOverride))), ...
        'PFCS:MismatchPlant:DoubleOverride','Declare actual parameters in the Plant variant only.');
    [plant,~,mismatchForcing,plantVariant]=pfcs_mismatch_plant_bind(plantVariant,tEnd);
    [~,overrideInfo]=applyPlantOverride(base.plant,struct());
    overrideInfo.rho_calpha=plant.Calpha0(1)/base.plant.Calpha0(1);
else
    [plant, overrideInfo] = applyPlantOverride(base.plant, plantOverride);
end
plant = initializePlant(plant, path, double(vxRef), initialErrors, refCfg, ...
    double(tEnd), initialProgressM,usingMismatch);
runContext = normalizeRunContext(runContext);
if usingMismatch
    assert(~runContext.training_exploration,'PFCS:MismatchPlant:Exploration','Mismatch evaluation requires a frozen policy without exploration.');
end
previousExploration = agent.UseExplorationPolicy;
agent.UseExplorationPolicy = runContext.training_exploration;
variables = struct('plant', plant, 'scfg', scfg, 'seed', double(seed), ...
    'tEnd', double(tEnd), 'path', path, 'refCfg', refCfg, 'cfg', cfg, ...
    'agent', agent, 'vxRef', double(vxRef), ...
    'muX', base.environment.mu_x, 'muY', base.environment.mu_y, ...
    'initialErrors', initialErrors, 'loadId', loadId, ...
    'initialProgressM', initialProgressM, ...
    'overrideInfo', overrideInfo, 'runContext', runContext);
variables.mismatch_enabled=usingMismatch;
variables.mheCfg=mheCfg;
if usingMismatch
    variables.mismatch_forcing=mismatchForcing;
    variables.plant_variant=rmfield(plantVariant,{'plant','nominal_pfcs'});
end

model = uniqueModelName();
cleanupExploration = onCleanup(@() restoreExploration( ...
    agent, previousExploration));
try
    buildHarness(model, variables);
    cleanupModel = onCleanup(@() closeHarness(model));
    simulation = Simulink.SimulationInput(model);
    simulation = simulation.setModelParameter('StartTime', '0', ...
        'StopTime', num2str(tEnd, '%.15g'), 'SimulationMode', 'normal');
    [watchdog, watchdogKey] = startWallClockGuard( ...
        model, runContext.wall_clock_limit_s);
    cleanupWatchdog = onCleanup(@() closeWallClockGuard( ...
        watchdog, watchdogKey));
    wallTimer = tic;
    simOut = sim(simulation);
    wallClockS = toc(wallTimer);
    timeoutObserved = wallClockGuardFired(watchdogKey);
    runtimeInfo = struct('wall_clock_s', wallClockS, ...
        'wall_clock_limit_s', runContext.wall_clock_limit_s, ...
        'wall_clock_timeout_observed', timeoutObserved, ...
        'training_exploration', runContext.training_exploration);
    logs = parseLogs(simOut);
    logs.mhe_estimate=readLog(simOut,'rleval_mhe_estimate',15);
    logs.mhe_diagnostic=readLog(simOut,'rleval_mhe_diagnostic',150);
    logs.observation_bridge=readLog(simOut,'rleval_observation_bridge',25);
    if usingMismatch,logs.environment=readLog(simOut,'rleval_environment',8);end
    if isPreview
        logs.policy_trace = readLog(simOut, 'rleval_policy_trace', 14);
    end
    run = makeRun(logs, path, refCfg, cfg, variables, pathReport, ...
        runtimeInfo);
    run.meta.mhe_joint_config=mheCfg;
    run.meta.observation_source="MHE_EY_EPSI_VY_R_WITH_SENSOR_REFERENCE_MAPPING";
    if isPreview
        run.meta.policy_schema = agent.schema_version;
        run.meta.policy_trace_schema = "OBS12_REQUESTED_INCREMENT_APPLIED_COMMAND";
    end
    clear cleanupWatchdog;
    closeWallClockGuard(watchdog, watchdogKey);
    clear cleanupModel;
    closeHarness(model);
catch exception
    closeHarness(model);
    rethrow(exception);
end
clear cleanupExploration;
restoreExploration(agent, previousExploration);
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
model = ['PFCS_RLMHE_EVAL_' token];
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
assignin(mw, 'rleval_mheCfg', v.mheCfg);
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
controllerFunction = 'rl_td3_mhe_state_controller_sfun';
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/State MHE'],'FunctionName','mhe_joint_sfun', ...
    'Parameters','rleval_mheCfg,rleval_scfg,rleval_path,rleval_refCfg');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
    [model '/RL TD3 Controller'], 'FunctionName', controllerFunction, ...
    'Parameters', 'rleval_agent,rleval_path,rleval_refCfg,rleval_cfg,rleval_mheCfg', ...
    'Position', [340 350 540 450]);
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
addLog(model,'MHE Estimate Log','rleval_mhe_estimate',[890 500 1010 530]);
addLog(model,'MHE Diagnostic Log','rleval_mhe_diagnostic',[890 550 1010 580]);
addLog(model,'Observation Bridge Log','rleval_observation_bridge',[890 600 1010 630]);
add_line(model,'Sensor/1','State MHE/1','autorouting','on');
add_line(model,'Sensor/3','State MHE/2','autorouting','on');
add_line(model,'State MHE/1','RL TD3 Controller/2','autorouting','on');
add_line(model,'State MHE/1','MHE Estimate Log/1','autorouting','on');
add_line(model,'State MHE/2','MHE Diagnostic Log/1','autorouting','on');
add_line(model,'RL TD3 Controller/4','Observation Bridge Log/1','autorouting','on');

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
add_line(model, 'Failure Controller Demux/11', 'Sensor Enabled/1', ...
    'autorouting', 'on');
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
mhe=get_param([model '/State MHE'],'PortHandles');
assert(strcmp(get_param([model '/State MHE'],'FunctionName'),'mhe_joint_sfun'));
assert(sourceOf(controller.Inport(2))==string([model '/State MHE']));
assert(sourceOf(mhe.Inport(1))==string([model '/Sensor']));
assert(sourceOf(mhe.Inport(2))==string([model '/Sensor']));
expectedOutputCount = 4;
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
        'ey_soft_limit_m', refCfg.eyMax, 'controller_classification', "RL-TD3", ...
        'solver_semantics', "NOT_APPLICABLE", ...
        'inference_timing_semantics', ...
            "RL_POLICY_INFERENCE_SECONDS_DIAGNOSTIC_FIELD_8", ...
        'inference_timing_available', true, ...
        'controller_runtime_dependency', "INDEPENDENT_RL_TD3_WITH_MHE_STATE_FRONTEND", ...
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
    controllerValues(:, 11) > 0.5 & controllerValues(:, 5) <= 0.5);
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
