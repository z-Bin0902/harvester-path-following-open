function dataset = rl_td3_fixed_teacher_dataset(cfg, sourceDirectory)
%RL_TD3_FIXED_TEACHER_DATASET Build a Truth-free Fixed-MPC TD3 dataset.
%
% The source must be an immutable SEALED/MATCH Fixed-MPC twelve-scenario
% result.  Only Sensor/1, the public controller diagnostic and the command
% actually wired to Plant/1 are read into the returned whitelist dataset.

if nargin < 1 || isempty(cfg)
    cfg = rl_td3_staged_training_config();
end
rootDir = fileparts(fileparts(mfilename('fullpath')));
resultRoot = fullfile(rootDir, 'results', 'fixed_mpc_path_speed_matrix');
if nargin < 2 || strlength(string(sourceDirectory)) == 0
    sourceDirectory = resolveLatestSealedSource(resultRoot);
else
    sourceDirectory = string(sourceDirectory);
end
sourceDirectory = string(sourceDirectory);
sourceInfoBefore = inspectSource(resultRoot, sourceDirectory);

manifestFile = fullfile(sourceDirectory, ...
    'predeclared_scenario_manifest.csv');
if ~isfile(manifestFile)
    error('PFCS:RLTD3Teacher:Manifest', ...
        'The Fixed-MPC source has no predeclared scenario manifest.');
end
manifest = readtable(manifestFile, 'TextType', 'string');
requiredManifest = {'scenario_id','path_id','path_library_name','speed_mps'};
if ~all(ismember(requiredManifest, manifest.Properties.VariableNames)) || ...
        height(manifest) ~= 12
    error('PFCS:RLTD3Teacher:ManifestSchema', ...
        'The Fixed-MPC source manifest must contain twelve declared scenes.');
end

sampleTables = cell(height(manifest), 1);
audits = repmat(auditTemplate(), height(manifest), 1);
for sceneIndex = 1:height(manifest)
    scenarioId = string(manifest.scenario_id(sceneIndex));
    rawFile = fullfile(sourceDirectory, 'scenarios', scenarioId, ...
        'raw_scenario_record.mat');
    if ~isfile(rawFile)
        error('PFCS:RLTD3Teacher:RawRecord', ...
            'Missing Fixed-MPC raw record for %s.', scenarioId);
    end
    saved = load(rawFile, 'record');
    if ~isfield(saved, 'record') || ~isstruct(saved.record) || ...
            string(saved.record.schema_version) ~= ...
            "PFCS_FIXED_MPC_MATRIX_SCENARIO_V2"
        error('PFCS:RLTD3Teacher:RawSchema', ...
            'Scenario %s does not contain the required V2 record.', ...
            scenarioId);
    end
    [sampleTables{sceneIndex}, audits(sceneIndex)] = ...
        extractScenario(saved.record, manifest(sceneIndex, :), cfg);
end
samples = vertcat(sampleTables{:});
audit = struct2table(audits, 'AsArray', true);

validationIds = string(cfg.pretraining.validation_scenario_ids(:));
successMask = samples.trajectory_role == "SUCCESS_EXPERT";
samples.split(:) = "DIAGNOSTIC_ONLY";
samples.split(successMask & ismember(samples.scenario_id, validationIds)) = ...
    "VALIDATION";
samples.split(successMask & ~ismember(samples.scenario_id, validationIds)) = ...
    "TRAINING";
training = buildSubset(samples, "TRAINING");
validation = buildSubset(samples, "VALIDATION");
diagnostic = buildSubset(samples, "DIAGNOSTIC_ONLY");
if training.count < cfg.training.mini_batch_size || validation.count < 1
    error('PFCS:RLTD3Teacher:Split', ...
        'Teacher training and validation splits must both be populated.');
end
if ~isempty(intersect(unique(training.scenario_id), ...
        unique(validation.scenario_id)))
    error('PFCS:RLTD3Teacher:SplitLeakage', ...
        'Teacher train and validation trajectories must be disjoint.');
end

sourceInfoAfter = inspectSource(resultRoot, sourceDirectory);
if string(sourceInfoAfter.content_tree_sha256) ~= ...
        string(sourceInfoBefore.content_tree_sha256)
    error('PFCS:RLTD3Teacher:SourceMutation', ...
        'The immutable Fixed-MPC source tree changed during extraction.');
end
checks = teacherChecks(sourceInfoBefore, samples, audit, training, ...
    validation, diagnostic, cfg);
if ~all(checks.passed)
    error('PFCS:RLTD3Teacher:CheckFailure', ...
        'Fixed-MPC teacher-data checks failed: %s.', ...
        strjoin(checks.check(~checks.passed), ', '));
end

dataset = struct( ...
    'schema_version', "PFCS_RL_TD3_FIXED_TEACHER_DATASET_V1", ...
    'status', "EXPLORATORY_NOT_OFFICIAL", ...
    'dataset_role', "RL_FIXED_MPC_TEACHER_ONLY", ...
    'conclusion_allowed', false, ...
    'source_directory', sourceDirectory, ...
    'source_run_id', string(fileNameOnly(sourceDirectory)), ...
    'source_lifecycle_state', string(sourceInfoBefore.state), ...
    'source_integrity_status', string(sourceInfoBefore.integrity_status), ...
    'source_content_tree_sha256', ...
        string(sourceInfoBefore.content_tree_sha256), ...
    'truth_fields_included', false, ...
    'plant_parameters_included', false, ...
    'observation_names', cfg.observation_names, ...
    'action_name', "fixed_applied_rear_steer_command_rad", ...
    'samples', samples, 'training', training, ...
    'validation', validation, 'diagnostic', diagnostic, ...
    'scenario_audit', audit, 'checks', checks);
end

function [samples, audit] = extractScenario(record, declaration, cfg)
requiredRecord = {'controller_classification','run','summary'};
if ~all(isfield(record, requiredRecord)) || ...
        lower(string(record.controller_classification)) ~= "fixed-mpc" || ...
        ~isfield(record.run, 'logs') || ...
        ~all(isfield(record.run.logs, {'sensor','controller','applied'}))
    error('PFCS:RLTD3Teacher:ScenarioIdentity', ...
        'The source scenario is not a complete Fixed-MPC record.');
end
if logical(record.conclusion_allowed) || ...
        ~isfield(record.run.meta, 'truth_isolation_wiring_verified') || ...
        ~logical(record.run.meta.truth_isolation_wiring_verified)
    error('PFCS:RLTD3Teacher:TruthIsolation', ...
        'The source scenario lacks the required Truth-isolation evidence.');
end

controller = record.run.logs.controller;
sensor = record.run.logs.sensor;
applied = record.run.logs.applied;
validateLog(controller, 30, 'controller', [1, 2, 3, 4, 5, 10, 11, 13]);
validateLog(sensor, 12, 'sensor');
validateLog(applied, 1, 'applied');
controllerTime = double(controller.t(:));
sensorAtControl = previousAligned(sensor.t, sensor.values, controllerTime);
appliedAtControl = previousAligned(applied.t, applied.values, controllerTime);
appliedAtControl = appliedAtControl(:, 1);

count = numel(controllerTime);
observation = zeros(count, cfg.observation_dimension);
referenceValid = false(count, 1);
referencePathEnd = false(count, 1);
referenceState = [];
for sampleIndex = 1:count
    [value, refOut, referenceState, enabled] = rl_td3_observation( ...
        sensorAtControl(sampleIndex, :).', record.run.path, ...
        referenceState, record.run.refCfg, cfg);
    observation(sampleIndex, :) = value(:).';
    referenceValid(sampleIndex) = enabled && refOut.refValid > 0.5;
    referencePathEnd(sampleIndex) = logical(refOut.pathEnd);
end

physicalFeedback = [ ...
    observation(:, 1) * cfg.scale.ey_m, ...
    observation(:, 2) * cfg.scale.epsi_rad, ...
    observation(:, 7) * cfg.scale.kappa_m_inv];
publishedFeedback = double(controller.values(:, [1, 2, 4]));
reconstructionError = max(abs(physicalFeedback - publishedFeedback), [], ...
    'all');
commandError = max(abs(appliedAtControl - ...
    double(controller.values(:, 13))), [], 'all');
if reconstructionError > 1e-8 || commandError > 1e-10
    error('PFCS:RLTD3Teacher:PublicationMismatch', ...
        'Scenario %s failed observation/command publication agreement.', ...
        string(declaration.scenario_id));
end

controllerValid = controller.values(:, 11) > 0.5 & ...
    controller.values(:, 5) > 0.5 & controller.values(:, 10) <= 0.5;
valid = controllerValid & referenceValid;
pathEnd = referencePathEnd | controller.values(:, 3) >= ...
    record.run.path.totalLength - record.run.refCfg.tolEdge;
firstValid = find(valid, 1, 'first');
if isempty(firstValid)
    error('PFCS:RLTD3Teacher:NoValidSample', ...
        'Scenario %s has no valid controller sample.', ...
        string(declaration.scenario_id));
end
terminalIndex = find((pathEnd | ~valid) & ...
    (1:count).' > firstValid, 1, 'first');
if isempty(terminalIndex)
    terminalIndex = count;
end
transitionIndex = (firstValid:max(firstValid, terminalIndex - 1)).';
transitionIndex = transitionIndex(valid(transitionIndex));
if isempty(transitionIndex)
    error('PFCS:RLTD3Teacher:NoTransition', ...
        'Scenario %s has no causal teacher transition.', ...
        string(declaration.scenario_id));
end

outcome = outcomeText(record.summary);
if outcome == "SUCCESS"
    role = "SUCCESS_EXPERT";
else
    role = "FAILED_TRAJECTORY_DIAGNOSTIC";
end
rowCount = numel(transitionIndex);
scenarioId = repmat(string(declaration.scenario_id), rowCount, 1);
pathId = repmat(string(declaration.path_id), rowCount, 1);
speedMps = repmat(double(declaration.speed_mps), rowCount, 1);
timeS = controllerTime(transitionIndex);
nextTimeS = controllerTime(transitionIndex + 1);
obs = observation(transitionIndex, :);
nextObs = observation(transitionIndex + 1, :);
actionRad = appliedAtControl(transitionIndex);
previousActionRad = zeros(rowCount, 1);
for rowIndex = 1:rowCount
    sourceIndex = transitionIndex(rowIndex);
    if sourceIndex > firstValid
        previousActionRad(rowIndex) = appliedAtControl(sourceIndex - 1);
    end
end
isDone = transitionIndex + 1 >= terminalIndex;
terminalReason = repmat("RUNNING", rowCount, 1);
if any(isDone)
    if pathEnd(terminalIndex)
        terminalReason(isDone) = "PATH_COMPLETE";
    elseif ~referenceValid(terminalIndex)
        terminalReason(isDone) = "REFERENCE_INVALID";
    else
        terminalReason(isDone) = "SOURCE_TERMINATED";
    end
end
reward = zeros(rowCount, 1);
for rowIndex = 1:rowCount
    nextSourceIndex = transitionIndex(rowIndex) + 1;
    refOut = struct('refValid', double(referenceValid(nextSourceIndex)), ...
        'pathEnd', logical(pathEnd(nextSourceIndex)));
    [reward(rowIndex), ~, ~] = rl_td3_reward( ...
        nextObs(rowIndex, :).', refOut, ...
        controller.values(nextSourceIndex, 11) > 0.5, ...
        actionRad(rowIndex), previousActionRad(rowIndex), cfg);
end
trajectoryRole = repmat(role, rowCount, 1);
split = repmat("UNASSIGNED", rowCount, 1);
samples = table(scenarioId, pathId, speedMps, timeS, nextTimeS, ...
    obs(:,1), obs(:,2), obs(:,3), obs(:,4), obs(:,5), obs(:,6), obs(:,7), ...
    actionRad, previousActionRad, ...
    nextObs(:,1), nextObs(:,2), nextObs(:,3), nextObs(:,4), ...
    nextObs(:,5), nextObs(:,6), nextObs(:,7), reward, isDone, ...
    terminalReason, trajectoryRole, split, ...
    'VariableNames', {'scenario_id','path_id','speed_mps','time_s', ...
    'next_time_s','obs_ey','obs_epsi','obs_vx','obs_vy','obs_yaw_rate', ...
    'obs_delta_cal','obs_kappa_ref','action_rad','previous_action_rad', ...
    'next_obs_ey','next_obs_epsi','next_obs_vx','next_obs_vy', ...
    'next_obs_yaw_rate','next_obs_delta_cal','next_obs_kappa_ref', ...
    'reward','is_done','terminal_reason','trajectory_role','split'});

% Audit only actions exported as teacher targets.  A fail-loud controller
% may publish zero at the first invalid/path-end sample; that terminal
% safety reset is not a teacher action for the preceding valid state.
rate = abs(actionRad - previousActionRad) / cfg.Ts;
audit = auditTemplate();
audit.scenario_id = string(declaration.scenario_id);
audit.outcome = outcome;
audit.trajectory_role = role;
audit.controller_sample_count = count;
audit.transition_count = rowCount;
audit.observation_reconstruction_max_abs = reconstructionError;
audit.applied_command_publication_max_abs = commandError;
audit.command_rate_peak_abs_rad_s = max(rate);
audit.causal_terminal_reason = terminalReason(end);
audit.truth_fields_exported = false;
end

function subset = buildSubset(samples, splitName)
mask = samples.split == splitName;
rows = samples(mask, :);
observationNames = {'obs_ey','obs_epsi','obs_vx','obs_vy', ...
    'obs_yaw_rate','obs_delta_cal','obs_kappa_ref'};
nextNames = {'next_obs_ey','next_obs_epsi','next_obs_vx', ...
    'next_obs_vy','next_obs_yaw_rate','next_obs_delta_cal', ...
    'next_obs_kappa_ref'};
observations = rows{:, observationNames};
nextObservations = rows{:, nextNames};
experiences = repmat(struct('Observation', {{}}, 'Action', {{}}, ...
    'Reward', 0.0, 'NextObservation', {{}}, 'IsDone', false), ...
    height(rows), 1);
for index = 1:height(rows)
    experiences(index).Observation = {observations(index, :).'};
    experiences(index).Action = {double(rows.action_rad(index))};
    experiences(index).Reward = double(rows.reward(index));
    experiences(index).NextObservation = ...
        {nextObservations(index, :).'};
    experiences(index).IsDone = logical(rows.is_done(index));
end
subset = struct('name', splitName, 'count', height(rows), ...
    'scenario_id', unique(rows.scenario_id, 'stable'), ...
    'observations', observations, 'actions_rad', rows.action_rad, ...
    'next_observations', nextObservations, ...
    'experiences', experiences);
end

function checks = teacherChecks(sourceInfo, samples, audit, training, ...
        validation, diagnostic, cfg)
check = ["SourceSealedMatch"; "TruthWhitelist"; ...
    "ObservationPublicationAgreement"; "ActionPublicationAgreement"; ...
    "ActionLimits"; "TrajectoryBlockSplit"; "SuccessfulExpertOnly"; ...
    "FailureRetainedAsDiagnostic"];
sourcePass = string(sourceInfo.state) == "SEALED" && ...
    string(sourceInfo.integrity_status) == "MATCH" && ...
    logical(sourceInfo.manifest_verified);
truthPass = ~any(audit.truth_fields_exported) && ...
    ~any(contains(samples.Properties.VariableNames, ...
    ["truth","plant","calpha","mass","inertia"], 'IgnoreCase', true));
observationPass = max(audit.observation_reconstruction_max_abs) <= 1e-8;
actionPass = max(audit.applied_command_publication_max_abs) <= 1e-10;
limitPass = all(abs(samples.action_rad) <= ...
    cfg.action_upper_rad + 1e-10) && ...
    max(audit.command_rate_peak_abs_rad_s) <= ...
    cfg.action_rate_limit_rad_s + 1e-8;
splitPass = isempty(intersect(training.scenario_id, validation.scenario_id));
expertPass = all(samples.trajectory_role(samples.split ~= ...
    "DIAGNOSTIC_ONLY") == "SUCCESS_EXPERT");
diagnosticPass = diagnostic.count > 0 && ...
    any(samples.trajectory_role == "FAILED_TRAJECTORY_DIAGNOSTIC");
passed = [sourcePass; truthPass; observationPass; actionPass; ...
    limitPass; splitPass; expertPass; diagnosticPass];
detail = [ ...
    "Fixed source lifecycle and manifest are immutable and verified"; ...
    "Exported teacher schema contains no Truth or Plant parameter field"; ...
    "Seven-state reconstruction agrees with Fixed public feedback"; ...
    "Teacher action agrees with the command wired to Plant/1"; ...
    "Teacher commands satisfy deployed amplitude and rate limits"; ...
    "Training and validation use disjoint complete scenarios"; ...
    "Only successful Fixed trajectories supervise the policy"; ...
    "The failed compound-omega trajectory remains diagnostic only"];
checks = table(check, passed, detail);
end

function values = previousAligned(sourceTime, sourceValues, targetTime)
sourceTime = double(sourceTime(:));
sourceValues = double(sourceValues);
if isvector(sourceValues)
    sourceValues = sourceValues(:);
end
if size(sourceValues, 1) ~= numel(sourceTime) || ...
        isempty(sourceTime) || any(diff(sourceTime) < 0)
    error('PFCS:RLTD3Teacher:AlignmentSource', ...
        'Alignment source must be a nondecreasing time-by-channel log.');
end
values = zeros(numel(targetTime), size(sourceValues, 2));
sourceIndex = 1;
tolerance = 1e-10;
for targetIndex = 1:numel(targetTime)
    while sourceIndex < numel(sourceTime) && ...
            sourceTime(sourceIndex + 1) <= targetTime(targetIndex) + tolerance
        sourceIndex = sourceIndex + 1;
    end
    if sourceTime(sourceIndex) > targetTime(targetIndex) + tolerance
        error('PFCS:RLTD3Teacher:CausalAlignment', ...
            'No causal source sample exists at one controller time.');
    end
    values(targetIndex, :) = sourceValues(sourceIndex, :);
end
end

function validateLog(log, width, label, requiredFiniteColumns)
if nargin < 4
    requiredFiniteColumns = 1:width;
end
if ~isstruct(log) || ~all(isfield(log, {'t','values'})) || ...
        size(log.values, 1) ~= numel(log.t) || ...
        size(log.values, 2) ~= width || isempty(log.t) || ...
        any(~isfinite(log.t(:))) || ...
        any(~isfinite(log.values(:, requiredFiniteColumns)), 'all') || ...
        any(diff(log.t(:)) < 0)
    error('PFCS:RLTD3Teacher:LogSchema', ...
        '%s log does not match its declared schema.', label);
end
end

function outcome = outcomeText(summary)
names = {'outcome_status','outcome','status'};
outcome = "";
for index = 1:numel(names)
    if isfield(summary, names{index})
        value = summary.(names{index});
        if ischar(value) || (isstring(value) && isscalar(value))
            outcome = upper(string(value));
            break;
        end
    end
end
if outcome == ""
    error('PFCS:RLTD3Teacher:Outcome', ...
        'The source scenario does not declare an outcome.');
end
end

function info = inspectSource(resultRoot, sourceDirectory)
info = pfcs_result_lifecycle("inspect", resultRoot, sourceDirectory);
if string(info.state) ~= "SEALED" || ...
        string(info.integrity_status) ~= "MATCH" || ...
        ~logical(info.manifest_verified)
    error('PFCS:RLTD3Teacher:SourceLifecycle', ...
        'Fixed-MPC teacher source must be SEALED/MATCH.');
end
end

function directory = resolveLatestSealedSource(resultRoot)
if ~isfolder(resultRoot)
    error('PFCS:RLTD3Teacher:SourceRoot', ...
        'Fixed-MPC matrix result root does not exist.');
end
entries = dir(fullfile(resultRoot, 'run_*'));
entries = entries([entries.isdir]);
[~, order] = sort([entries.datenum], 'descend');
directory = "";
for index = order
    candidate = string(fullfile(entries(index).folder, entries(index).name));
    try
        inspectSource(resultRoot, candidate);
        if isfile(fullfile(candidate, ...
                'predeclared_scenario_manifest.csv'))
            directory = candidate;
            break;
        end
    catch
    end
end
if directory == ""
    error('PFCS:RLTD3Teacher:NoSource', ...
        'No SEALED/MATCH Fixed-MPC matrix source was found.');
end
end

function audit = auditTemplate()
audit = struct('scenario_id', "", 'outcome', "", ...
    'trajectory_role', "", 'controller_sample_count', 0, ...
    'transition_count', 0, ...
    'observation_reconstruction_max_abs', NaN, ...
    'applied_command_publication_max_abs', NaN, ...
    'command_rate_peak_abs_rad_s', NaN, ...
    'causal_terminal_reason', "", 'truth_fields_exported', false);
end

function name = fileNameOnly(pathValue)
[~, name] = fileparts(char(pathValue));
end
