function env = rl_td3_plant_known_env(cfg)
%RL_TD3_PLANT_KNOWN_ENV TD3 function environment over Plant-Known/Sensor.
%
% The agent sees only Sensor/1-equivalent 12-vector observations.  Plant
% Truth stays inside the Plant-to-Sensor connection and is never returned
% in the observation or logged signals.  The private harness is created in
% memory and is not saved as a project model.

validateConfig(cfg);
[observationInfo, actionInfo] = rl_td3_specs(cfg);
context = prepareContext(cfg);
ensureHarness(context);
env = rlFunctionEnv(observationInfo, actionInfo, @stepFcn, @resetFcn);

    function [initialObservation, loggedSignals] = resetFcn()
        % Use the actual Sensor S-function at the initial operating point;
        % this avoids synthesizing a controller-visible measurement from
        % Truth outside the declared sensor interface.
        [sensor, ~] = simulateSegment(context, 0.0, min(1e-9, cfg.Ts), ...
            0.0, []);
        [initialObservation, ~, referenceState, enabled] = ...
            rl_td3_observation(sensor, context.path, [], context.refCfg, cfg);
        if ~enabled || any(~isfinite(initialObservation))
            error('PFCS:RLTD3:EnvironmentReset', ...
                'Plant-Known/Sensor did not provide a valid initial observation.');
        end
        loggedSignals = struct( ...
            'time_s', 0.0, 'simulation_state', [], 'has_simulation_state', false, ...
            'reference_state', referenceState, 'previous_action_rad', 0.0, ...
            'last_reason', "RESET");
    end

    function [nextObservation, reward, isDone, loggedSignals] = ...
            stepFcn(action, loggedSignals)
        action = rl_td3_limit_action(action, ...
            loggedSignals.previous_action_rad, cfg);
        t0 = loggedSignals.time_s;
        t1 = min(t0 + cfg.Ts, cfg.training.episode_duration_s);
        if t1 <= t0
            error('PFCS:RLTD3:EnvironmentTime', ...
                'The TD3 environment cannot advance beyond the declared episode time.');
        end
        if loggedSignals.has_simulation_state
            initialState = loggedSignals.simulation_state;
        else
            initialState = [];
        end
        [sensor, finalState] = simulateSegment(context, t0, t1, action, ...
            initialState);
        [nextObservation, refOut, referenceState, enabled] = ...
            rl_td3_observation(sensor, context.path, ...
            loggedSignals.reference_state, context.refCfg, cfg);
        [reward, isDone, reason] = rl_td3_reward(nextObservation, refOut, ...
            enabled, action, loggedSignals.previous_action_rad, cfg);
        if t1 >= cfg.training.episode_duration_s - 1e-12 && ~isDone
            isDone = true;
            reason = "EPISODE_LIMIT";
        end
        loggedSignals.time_s = t1;
        loggedSignals.simulation_state = finalState;
        loggedSignals.has_simulation_state = true;
        loggedSignals.reference_state = referenceState;
        loggedSignals.previous_action_rad = action;
        loggedSignals.last_reason = reason;
    end
end

function context = prepareContext(cfg)
rootDir = fileparts(fileparts(mfilename('fullpath')));
if exist('init_pfcs18_params', 'file') ~= 2
    addpath(rootDir);
end
base = init_pfcs18_params();
plant = base.plant;
duration = cfg.training.episode_duration_s;
% The smoke-training case is explicitly the empty Plant-Known load.
plant.massModel.time = [0.0; duration];
plant.massModel.payload = [0.0; 0.0];
props = pfcs_mass_properties(plant.massModel, 0.0);
path = reference_path_library(cfg.training.path_name, cfg.training.path_options);
refCfg = reference_config();
q0 = reference_path_eval(path, 2.0);
psi0 = q0.psi + cfg.training.initial_epsi_rad;
Xc0 = q0.X - cfg.training.initial_ey_m * sin(q0.psi);
Yc0 = q0.Y + cfg.training.initial_ey_m * cos(q0.psi);
controlPointLever = refCfg.controlPointX - props.lr;
x0 = zeros(18, 1);
x0(1) = Xc0 - controlPointLever * cos(psi0);
x0(2) = Yc0 - controlPointLever * sin(psi0);
x0(3) = psi0;
x0(4) = cfg.training.speed_m_s;
wheelRadius = double(plant.wheelRadius(:));
if isscalar(wheelRadius)
    wheelRadius = repmat(wheelRadius, 4, 1);
end
if numel(wheelRadius) ~= 4 || any(~isfinite(wheelRadius)) || ...
        any(wheelRadius <= 0)
    error('PFCS:RLTD3:EnvironmentWheelRadius', ...
        'Plant-Known must declare four positive wheel radii.');
end
x0(7:10) = cfg.training.speed_m_s ./ wheelRadius;
plant.x0 = x0;
plant.m = props.m;
plant.lf = props.lf;
plant.lr = props.lr;
plant.hG = props.hG;
plant.Iz = props.Iz;

context.model = 'PFCS_RL_TD3_TRAINING_HARNESS';
context.plant = plant;
context.scfg = sensor_config(cfg.training.sensor_profile);
context.seed = cfg.training.seed;
context.tEnd = duration;
context.vxRef = cfg.training.speed_m_s;
context.muX = base.environment.mu_x;
context.muY = base.environment.mu_y;
context.path = path;
context.refCfg = refCfg;
end

function ensureHarness(context)
model = context.model;
if bdIsLoaded(model)
    close_system(model, 0);
end
new_system(model);
try
    mw = get_param(model, 'ModelWorkspace');
    assignin(mw, 'rltd3_plant', context.plant);
    assignin(mw, 'rltd3_scfg', context.scfg);
    assignin(mw, 'rltd3_seed', context.seed);
    assignin(mw, 'rltd3_tend', context.tEnd);
    assignin(mw, 'rltd3_vxref', context.vxRef);
    assignin(mw, 'rltd3_mux', context.muX);
    assignin(mw, 'rltd3_muy', context.muY);
    assignin(mw, 'rltd3_action', 0.0);

    set_param(model, 'SolverType', 'Variable-step', 'Solver', 'ode23t', ...
        'MaxStep', '0.01', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
        'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off', ...
        'FastRestart', 'off', 'SimulationMode', 'normal');
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
        [model '/Plant'], 'FunctionName', 'plant_known_18state_sfun', ...
        'Parameters', 'rltd3_plant', 'Position', [500 180 680 280]);
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function', ...
        [model '/Sensor'], 'FunctionName', 'sensor_sfun', ...
        'Parameters', 'rltd3_scfg,rltd3_seed,rltd3_tend', ...
        'Position', [500 350 680 430]);
    add_block('simulink/Sources/Constant', [model '/Action'], ...
        'Value', 'rltd3_action', 'Position', [190 160 250 180]);
    add_block('simulink/Sources/Constant', [model '/vxRef'], ...
        'Value', 'rltd3_vxref', 'Position', [190 220 250 240]);
    disturbanceNames = {'Fdx', 'Fdy', 'Md', 'hDx', 'hDy'};
    for k = 1:numel(disturbanceNames)
        add_block('simulink/Sources/Constant', [model '/' disturbanceNames{k}], ...
            'Value', '0', 'Position', [190 240 + 30*k 250 258 + 30*k]);
    end
    add_block('simulink/Sources/Constant', [model '/muX'], ...
        'Value', 'rltd3_mux', 'Position', [190 420 250 440]);
    add_block('simulink/Sources/Constant', [model '/muY'], ...
        'Value', 'rltd3_muy', 'Position', [190 450 250 470]);
    add_block('simulink/Signal Routing/Mux', [model '/Plant In'], ...
        'Inputs', '8', 'Position', [370 190 375 480]);
    add_block('simulink/Sinks/To Workspace', [model '/Sensor Log'], ...
        'VariableName', 'rltd3_sensor_log', ...
        'SaveFormat', 'Structure With Time', 'Decimation', '1', ...
        'MaxDataPoints', 'inf', 'Position', [760 355 900 395]);

    add_line(model, 'Action/1', 'Plant/1', 'autorouting', 'on');
    add_line(model, 'vxRef/1', 'Plant In/1', 'autorouting', 'on');
    for k = 1:numel(disturbanceNames)
        add_line(model, [disturbanceNames{k} '/1'], ...
            sprintf('Plant In/%d', k + 1), 'autorouting', 'on');
    end
    add_line(model, 'muX/1', 'Plant In/7', 'autorouting', 'on');
    add_line(model, 'muY/1', 'Plant In/8', 'autorouting', 'on');
    add_line(model, 'Plant In/1', 'Plant/2', 'autorouting', 'on');
    add_line(model, 'Plant/1', 'Sensor/1', 'autorouting', 'on');
    add_line(model, 'Sensor/1', 'Sensor Log/1', 'autorouting', 'on');
catch exception
    if bdIsLoaded(model)
        close_system(model, 0);
    end
    rethrow(exception);
end
end

function [sensor, finalState] = simulateSegment(context, t0, t1, action, ...
        initialState)
model = context.model;
mw = get_param(model, 'ModelWorkspace');
assignin(mw, 'rltd3_action', action);
simIn = Simulink.SimulationInput(model);
simIn = simIn.setModelParameter( ...
    'StartTime', num2str(t0, 17), 'StopTime', num2str(t1, 17), ...
    'SaveFinalState', 'on', 'FinalStateName', 'rltd3_final_state', ...
    'SaveOutput', 'on', 'OutputSaveName', 'rltd3_sim_output');
if ~isempty(initialState)
    simIn = simIn.setInitialState(initialState);
end
simOut = sim(simIn);
sensor = latestSensor(simOut);
finalState = simOut.get('rltd3_final_state');
end

function sensor = latestSensor(simOut)
raw = simOut.get('rltd3_sensor_log');
if ~isstruct(raw) || ~isfield(raw, 'time') || ~isfield(raw, 'signals') || ...
        ~isfield(raw.signals, 'values')
    error('PFCS:RLTD3:EnvironmentSensorLog', ...
        'The training harness did not return a Sensor/1 workspace log.');
end
t = double(raw.time(:));
values = squeeze(double(raw.signals.values));
if isempty(t) || any(~isfinite(t))
    error('PFCS:RLTD3:EnvironmentSensorTime', ...
        'The training Sensor/1 log has no finite time samples.');
end
if isvector(values) && numel(values) == 12
    values = reshape(values, 1, 12);
elseif ismatrix(values) && size(values, 1) == numel(t) && size(values, 2) == 12
    % already time-by-channel
elseif ismatrix(values) && size(values, 2) == numel(t) && size(values, 1) == 12
    values = values.';
else
    error('PFCS:RLTD3:EnvironmentSensorShape', ...
        'The training Sensor/1 log must resolve to time-by-12 values.');
end
sensor = values(end, :).';
if any(~isfinite(sensor))
    error('PFCS:RLTD3:EnvironmentSensorFinite', ...
        'The training Sensor/1 log returned a nonfinite observation.');
end
end

function validateConfig(cfg)
if ~isstruct(cfg) || ~isfield(cfg, 'training') || ...
        cfg.training.episode_duration_s <= 0 || cfg.Ts <= 0 || ...
        cfg.training.episode_duration_s < cfg.Ts
    error('PFCS:RLTD3:EnvironmentConfig', ...
        'TD3 environment configuration must declare a positive episode horizon.');
end
end
