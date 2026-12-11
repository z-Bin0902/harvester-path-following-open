function report = plant_unknown_isolation_audit(projectRoot)
%PLANT_UNKNOWN_ISOLATION_AUDIT Audit PU public interface and information flow.
%
%   report = PLANT_UNKNOWN_ISOLATION_AUDIT()
%   report = PLANT_UNKNOWN_ISOLATION_AUDIT(projectRoot)
%
% The audit is read-only. It proves structural dependency, saved/compiled
% public ports and saved-model wiring only. It does not claim signal-level
% Truth isolation for a closed-loop model that has not been authorized.

if nargin < 1
    projectRoot = fileparts(fileparts(mfilename('fullpath')));
end
projectRoot = validateProjectRoot(projectRoot);
srcDir = fullfile(projectRoot, 'src');
schema = plant_unknown_public_interface_schema();

dependency = dependencyIsolation(projectRoot, schema);
controller = controllerIsolation(srcDir);
sensor = sensorBoundary(srcDir);
runner = knownRunnerBoundary(srcDir);
model = modelBoundary(projectRoot, schema);
[g12aStatus, closedLoopAuthorized] = g12aGuard(projectRoot);

checks = [dependency.pass; controller.pass; sensor.pass; runner.pass; ...
    model.pass];
report.schema_version = "PFCS_PLANT_UNKNOWN_ISOLATION_AUDIT_V3";
report.pass = all(checks);
report.checks_total = numel(checks);
report.checks_passed = sum(checks);
report.dependency = dependency;
report.controller = controller;
report.sensor = sensor;
report.known_runner = runner;
report.model_interface = model;
report.g12a_status = g12aStatus;
report.closed_loop_authorized = closedLoopAuthorized;
report.conclusion_allowed = false;
report.scope = "STRUCTURAL_DEPENDENCY_AND_MODEL_WIRING_ONLY";
report.signal_level_closed_loop_truth_isolation_proven = false;
end

function projectRoot = validateProjectRoot(projectRoot)
if ~(ischar(projectRoot) && isrow(projectRoot)) && ...
        ~(isstring(projectRoot) && isscalar(projectRoot))
    error('PFCS:PlantUnknownIsolationAudit:ProjectRoot', ...
        'projectRoot must be a text scalar.');
end
projectRoot = char(projectRoot);
required = {fullfile(projectRoot, 'docs', 'PROJECT_CONTRACT.md'), ...
    fullfile(projectRoot, 'src', 'plant_unknown_params.m')};
if ~all(cellfun(@isfile, required))
    error('PFCS:PlantUnknownIsolationAudit:ProjectRoot', ...
        'projectRoot is not the authoritative fresh_path_following root.');
end
end

function result = dependencyIsolation(projectRoot, schema)
targets = { ...
    'src/plant_unknown_params.m', ...
    'src/plant_unknown_block_parameter_map.m', ...
    'src/plant_unknown_rear_steer_map.m', ...
    'src/plant_unknown_steering_actuator.m', ...
    'src/plant_unknown_speed_loop.m', ...
    'src/plant_unknown_load_schedule.m', ...
    'src/plant_unknown_body_mass_properties.m', ...
    'src/plant_unknown_rear_force_routing.m', ...
    'src/plant_unknown_validity.m', ...
    'src/plant_unknown_fault_latch.m', ...
    'src/plant_unknown_truth_layer.m', ...
    'src/plant_unknown_measurement_model.m', ...
    'src/plant_unknown_stream_generate.m', ...
    'src/plant_unknown_openloop_core.m', ...
    'src/plant_unknown_public_interface_schema.m', ...
    'src/plant_unknown_vdb_truth_adapter.m', ...
    'src/plant_unknown_causal_truth_sample.m', ...
    'src/plant_unknown_openloop_acceptance_config.m', ...
    'src/plant_unknown_openloop_acceptance_checks.m', ...
    'src/plant_unknown_openloop_acceptance_fingerprint.m', ...
    'src/build_plant_unknown_vdb_model.m', ...
    'run_plant_unknown_openloop_acceptance.m', ...
    'models/PlantUnknownVDB14DOF.slx'};
forbidden = lower(schema.independence.forbidden_dependencies);
hits = strings(0, 1);
failures = strings(0, 1);
for k = 1:numel(targets)
    target = string(targets{k});
    sourcePath = fullfile(projectRoot, char(target));
    if ~isfile(sourcePath)
        failures(end + 1, 1) = target + " -> MISSING"; %#ok<AGROW>
        continue;
    end
    try
        dependencies = matlab.codetools.requiredFilesAndProducts(sourcePath);
    catch cause
        failures(end + 1, 1) = target + " -> " + ...
            string(cause.identifier); %#ok<AGROW>
        continue;
    end
    for j = 1:numel(dependencies)
        [~, base] = fileparts(dependencies{j});
        if any(contains(lower(string(base)), forbidden))
            hits(end + 1, 1) = target + " -> " + string(base); %#ok<AGROW>
        end
    end
end
result.pass = isempty(hits) && isempty(failures);
result.files_checked = string(targets(:));
result.forbidden_dependency_hits = unique(hits);
result.audit_failures = unique(failures);
end

function result = controllerIsolation(srcDir)
names = {'controller_sfun.m', 'controller_core_step.m', ...
    'controller_qp.m', 'fixed_mpc_sfun.m'};
[hits, readable] = textReferenceHits(srcDir, names, "plant_unknown_");
result.pass = readable && isempty(hits);
result.files_checked = string(names(:));
result.plant_unknown_reference_hits = hits;
end

function result = sensorBoundary(srcDir)
path = fullfile(srcDir, 'sensor_sfun.m');
text = fileread(path);
input43 = contains(text, 'InputPort(1).Dimensions = 43');
output12 = contains(text, 'OutputPort(1).Dimensions = 12');
noPuReference = ~contains(lower(text), 'plant_unknown_');
result.pass = input43 && output12 && noPuReference;
result.truth_input_width_43 = input43;
result.controller_output_width_12 = output12;
result.no_pu_module_reference = noPuReference;
end

function result = knownRunnerBoundary(srcDir)
path = fullfile(srcDir, 'fixed_mpc_scenario_runner.m');
text = fileread(path);
knownFunction = contains(text, ...
    '''FunctionName'', ''plant_known_18state_sfun''');
noPuReference = ~contains(lower(text), 'plant_unknown_');
result.pass = knownFunction && noPuReference;
result.known_plant_function_locked = knownFunction;
result.no_pu_module_reference = noPuReference;
result.closed_loop_adapter_present = false;
end

function result = modelBoundary(projectRoot, schema)
modelFile = fullfile(projectRoot, 'models', schema.model_name + ".slx");
if ~isfile(modelFile)
    result = struct('pass', false, 'model_file', string(modelFile), ...
        'input_names_match', false, 'output_names_match', false, ...
        'saved_widths_match', false, 'compiled_widths_match', false, ...
        'recursive_metadata_clean', false, 'wheel_order_wiring_ok', false, ...
        'body_matrix_wiring_ok', false, 'normal_force_sign_wiring_ok', false, ...
        'frame_transform_wiring_ok', false, ...
        'ackermann_equations_ok', false, 'speed_antiwindup_wiring_ok', false, ...
        'body_geometry_first_moment_ok', false, 'subsystem_ports_ok', false);
    return;
end
mdl = char(schema.model_name);
alreadyLoaded = bdIsLoaded(mdl);
if ~alreadyLoaded
    load_system(modelFile);
end
cleanup = onCleanup(@() closeIfOwned(mdl, alreadyLoaded));

inputNames = orderedPortNames(mdl, 'Inport');
outputNames = orderedPortNames(mdl, 'Outport');
inputWidths = orderedPortWidths(mdl, 'Inport');
outputWidths = orderedPortWidths(mdl, 'Outport');
[compiledInputWidths, compiledOutputWidths, compileError] = ...
    compiledPortWidths(mdl);
[metadataClean, metadataHits] = recursiveMetadataAudit(mdl, schema);
  wheelOrderOk = adapterWheelOrderAudit(mdl);
  bodyMatrixOk = bodyMatrixOrderAudit(mdl);
  normalForceOk = normalForceSignAudit(mdl);
  frameTransformOk = frameTransformAudit(mdl);
  ackermannOk = ackermannEquationAudit(mdl);
  speedAntiWindupOk = speedAntiWindupAudit(mdl);
  bodyGeometryOk = bodyGeometryFirstMomentAudit(mdl);
  subsystemPortsOk = subsystemPortAudit(mdl);

result.model_file = string(modelFile);
result.input_names = inputNames;
result.output_names = outputNames;
result.saved_input_widths = inputWidths;
result.saved_output_widths = outputWidths;
result.compiled_input_widths = compiledInputWidths;
result.compiled_output_widths = compiledOutputWidths;
result.input_names_match = isequal(inputNames, schema.inputs.names);
result.output_names_match = isequal(outputNames, schema.outputs.names);
result.saved_widths_match = isequal(inputWidths, schema.inputs.widths) && ...
    isequal(outputWidths, schema.outputs.widths);
result.compiled_widths_match = strlength(compileError) == 0 && ...
    isequal(compiledInputWidths, schema.inputs.widths) && ...
    isequal(compiledOutputWidths, schema.outputs.widths);
result.compile_error = compileError;
result.recursive_metadata_clean = metadataClean;
result.forbidden_metadata_hits = metadataHits;
  result.wheel_order_wiring_ok = wheelOrderOk;
  result.body_matrix_wiring_ok = bodyMatrixOk;
  result.normal_force_sign_wiring_ok = normalForceOk;
  result.frame_transform_wiring_ok = frameTransformOk;
  result.ackermann_equations_ok = ackermannOk;
  result.speed_antiwindup_wiring_ok = speedAntiWindupOk;
  result.body_geometry_first_moment_ok = bodyGeometryOk;
  result.subsystem_ports_ok = subsystemPortsOk;
result.pass = result.input_names_match && result.output_names_match && ...
    result.saved_widths_match && result.compiled_widths_match && ...
      result.recursive_metadata_clean && result.wheel_order_wiring_ok && ...
      result.body_matrix_wiring_ok && result.normal_force_sign_wiring_ok && ...
      result.frame_transform_wiring_ok && ...
      result.ackermann_equations_ok && result.speed_antiwindup_wiring_ok && ...
      result.body_geometry_first_moment_ok && result.subsystem_ports_ok;
clear cleanup;
end

function names = orderedPortNames(mdl, blockType)
blocks = orderedPortBlocks(mdl, blockType);
if isempty(blocks)
    names = strings(0, 1);
    return;
end
names = strings(numel(blocks), 1);
for k = 1:numel(blocks)
    names(k) = string(get_param(blocks{k}, 'Name'));
end
end

function widths = orderedPortWidths(mdl, blockType)
blocks = orderedPortBlocks(mdl, blockType);
widths = nan(numel(blocks), 1);
for k = 1:numel(blocks)
    raw = get_param(blocks{k}, 'PortDimensions');
    if isnumeric(raw)
        dimensions = double(raw(:));
    else
        dimensions = str2num(char(raw)); %#ok<ST2NM>
        dimensions = dimensions(:);
    end
    if ~isempty(dimensions) && all(isfinite(dimensions)) && ...
            all(dimensions > 0)
        widths(k) = prod(dimensions);
    end
end
end

function blocks = orderedPortBlocks(mdl, blockType)
blocks = find_system(mdl, 'SearchDepth', 1, 'BlockType', blockType);
ports = zeros(numel(blocks), 1);
for k = 1:numel(blocks)
    ports(k) = str2double(get_param(blocks{k}, 'Port'));
end
[~, order] = sort(ports);
blocks = blocks(order);
end

function [inputWidths, outputWidths, errorText] = compiledPortWidths(mdl)
inputWidths = zeros(0, 1);
outputWidths = zeros(0, 1);
errorText = "";
cleanup = onCleanup(@() terminateCompiledModel(mdl));
try
    feval(mdl, [], [], [], 'compile');
    inputs = orderedPortBlocks(mdl, 'Inport');
    outputs = orderedPortBlocks(mdl, 'Outport');
    inputWidths = nan(numel(inputs), 1);
    outputWidths = nan(numel(outputs), 1);
    for k = 1:numel(inputs)
        compiled = get_param(inputs{k}, 'CompiledPortWidths');
        inputWidths(k) = scalarCompiledWidth(compiled.Outport);
    end
    for k = 1:numel(outputs)
        compiled = get_param(outputs{k}, 'CompiledPortWidths');
        outputWidths(k) = scalarCompiledWidth(compiled.Inport);
    end
catch cause
    errorText = string(cause.identifier) + ": " + string(cause.message);
    inputWidths = zeros(0, 1);
    outputWidths = zeros(0, 1);
end
clear cleanup;
end

function width = scalarCompiledWidth(raw)
raw = double(raw(:));
if numel(raw) ~= 1 || ~isfinite(raw) || raw <= 0
    width = NaN;
else
    width = raw;
end
end

function terminateCompiledModel(mdl)
try
    feval(mdl, [], [], [], 'term');
catch
    % Fail-closed information is returned by the compile/read operation.
end
end

function [clean, hits] = recursiveMetadataAudit(mdl, schema)
forbidden = unique([lower(schema.independence.forbidden_dependencies(:)); ...
    "controller"; "sensor"; "mhe"]);
blockParameters = {'ReferenceBlock', 'FunctionName', 'ModelName', ...
    'MaskInitialization', 'MaskCallbacks', 'InitFcn', 'StartFcn', ...
    'OpenFcn', 'LoadFcn'};
modelParameters = {'PreLoadFcn', 'LoadFcn', 'InitFcn', 'StartFcn', ...
    'StopFcn', 'CloseFcn'};
hits = strings(0, 1);
blocks = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
    'Type', 'Block');
for k = 1:numel(blocks)
    block = blocks{k};
    [texts, readable] = objectMetadataText(block, blockParameters);
    if ~readable
        hits(end + 1, 1) = string(block) + ...
            " -> METADATA_READ_FAILURE"; %#ok<AGROW>
    end
    hits = [hits; forbiddenTextHits(string(block), texts, forbidden)]; %#ok<AGROW>
end
[modelTexts, readable] = objectMetadataText(mdl, modelParameters);
if ~readable
    hits(end + 1, 1) = string(mdl) + ...
        " -> MODEL_METADATA_READ_FAILURE"; %#ok<AGROW>
end
hits = [hits; forbiddenTextHits(string(mdl), modelTexts, forbidden)];
hits = unique(hits);
clean = isempty(hits);
end

function [texts, readable] = objectMetadataText(object, parameters)
texts = strings(0, 1);
readable = true;
try
    available = get_param(object, 'ObjectParameters');
catch
    available = struct();
    readable = false;
end
for k = 1:numel(parameters)
    parameter = parameters{k};
    if ~isfield(available, parameter)
        continue;
    end
    try
        texts = [texts; flattenMetadataValue( ...
            get_param(object, parameter))]; %#ok<AGROW>
    catch
        readable = false;
    end
end
end

function texts = flattenMetadataValue(value)
if ischar(value)
    texts = string(value);
elseif isstring(value)
    texts = value(:);
elseif iscell(value)
    texts = strings(0, 1);
    for k = 1:numel(value)
        texts = [texts; flattenMetadataValue(value{k})]; %#ok<AGROW>
    end
elseif isstruct(value)
    texts = string(jsonencode(value));
elseif isnumeric(value) || islogical(value)
    texts = string(value(:));
else
    try
        texts = string(value);
        texts = texts(:);
    catch
        texts = "<UNREADABLE_METADATA>";
    end
end
texts = texts(~ismissing(texts) & strlength(texts) > 0);
end

function hits = forbiddenTextHits(label, texts, forbidden)
hits = strings(0, 1);
texts = lower(texts(:));
for k = 1:numel(forbidden)
    if any(contains(texts, forbidden(k)))
        hits(end + 1, 1) = label + " -> " + forbidden(k); %#ok<AGROW>
    end
end
end

function ok = adapterWheelOrderAudit(mdl)
front = [mdl '/Wheel Front 2DOF'];
rear = [mdl '/Wheel Rear 2DOF'];
pairs = {front, rear};
tags = {{'FR', 'FL'}, {'RR', 'RL'}};
inputNames = {'BrkPrs', 'AxlTrq', 'Vx', 'Vy', 'Camber', ...
    'YawRate', 'Prs', 'Gnd', 'Fext', 'ScaleFctrs'};
outputNames = {'Omega', 'Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz'};
ok = true;
for axle = 1:2
    pair = pairs{axle};
    for wheelIndex = 1:2
        wheel = [pair '/Wheel ' tags{axle}{wheelIndex}];
        ok = ok && blockExists(wheel) && ...
            strcmp(get_param(wheel, 'ReferenceBlock'), ...
            'vehdynlibtire/Combined Slip Wheel 2DOF');
        for p = 1:numel(inputNames)
            ok = ok && lineFeeds([pair '/Split ' inputNames{p}], ...
                wheelIndex, wheel, p);
        end
        for q = 1:numel(outputNames)
            ok = ok && lineFeeds(wheel, q + 1, ...
                [pair '/Mux ' outputNames{q}], wheelIndex);
        end
    end
end

topSources = {'VxHub FR', 'VxHub FL', 'VyHub FR', 'VyHub FL', ...
    'VxW RR', 'VxW RL', 'VyW RR', 'VyW RL', ...
    'YawRate RR', 'YawRate RL'};
topDestinations = {'MuxVxW_F', 'MuxVxW_F', 'MuxVyW_F', 'MuxVyW_F', ...
    'MuxVxW_R', 'MuxVxW_R', 'MuxVyW_R', 'MuxVyW_R', ...
    'MuxYawW_R', 'MuxYawW_R'};
topPorts = [1, 2, 1, 2, 1, 2, 1, 2, 1, 2];
for k = 1:numel(topSources)
    ok = ok && lineFeeds([mdl '/' topSources{k}], 1, ...
        [mdl '/' topDestinations{k}], topPorts(k));
end

parentOutputs = {'MuxOmega4', 'MuxFx4', 'MuxFy4', 'MuxFz4'};
for k = 1:numel(parentOutputs)
    ok = ok && lineFeeds(front, k + 1, ...
        [mdl '/' parentOutputs{k}], 1);
    ok = ok && lineFeeds(rear, k + 1, ...
        [mdl '/' parentOutputs{k}], 2);
end
ok = logical(ok);
end

function ok = bodyMatrixOrderAudit(mdl)
  fsuspSources = {'DemuxFxF', 'FyToBody FL', 'FzToBody FL', ...
      'DemuxFxF', 'FyToBody FR', 'FzToBody FR', ...
      'RearFxHalf', 'RearFyHalf', 'FzToBody Rear', ...
      'RearFxHalf', 'RearFyHalf', 'FzToBody Rear'};
fsuspPorts = [2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1];
  msuspSources = {'MxToBody FL', 'MyToBody FL', 'MzToBody FL', ...
      'MxToBody FR', 'MyToBody FR', 'MzToBody FR', ...
      'ZeroMoment', 'RearMyToBody RL', 'RearMzToBody RL', ...
      'ZeroMoment', 'RearMyToBody RR', 'RearMzToBody RR'};
msuspPorts = [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1];
ok = reshapeDimensionsAre(mdl, 'ReshapeFSusp', [3, 4]) && ...
    reshapeDimensionsAre(mdl, 'ReshapeMSusp', [3, 4]);
for k = 1:12
    ok = ok && lineFeeds([mdl '/' fsuspSources{k}], fsuspPorts(k), ...
        [mdl '/MuxFSusp'], k);
    ok = ok && lineFeeds([mdl '/' msuspSources{k}], msuspPorts(k), ...
        [mdl '/MuxMSusp'], k);
end
ok = ok && parameterScalarEquals([mdl '/MxToBody FL'], 'Gain', -1) && ...
    parameterScalarEquals([mdl '/MxToBody FR'], 'Gain', 1);
ok = ok && lineFeeds([mdl '/MuxFSusp'], 1, ...
    [mdl '/ReshapeFSusp'], 1) && ...
    lineFeeds([mdl '/ReshapeFSusp'], 1, ...
    [mdl '/Vehicle Body 6DOF'], 1);
ok = ok && lineFeeds([mdl '/MuxMSusp'], 1, ...
    [mdl '/ReshapeMSusp'], 1) && ...
    lineFeeds([mdl '/ReshapeMSusp'], 1, ...
    [mdl '/Vehicle Body 6DOF'], 2);
ok = ok && lineFeeds([mdl '/Dynamic Normal Loads'], 1, ...
    [mdl '/Wheel Front 2DOF'], 9) && ...
    lineFeeds([mdl '/Dynamic Normal Loads'], 2, ...
    [mdl '/Wheel Rear 2DOF'], 9);
ok = logical(ok);
end

function ok = frameTransformAudit(mdl)
s = diag([1, -1, -1]);
bodyTags = {'Vb', 'Pqr', 'Euler', 'Xe'};
bodyPorts = [2, 3, 5, 6];
bodyDestinations = {'DemuxVb', 'DemuxPqr', 'euler', 'xe'};
ok = true;
for k = 1:numel(bodyTags)
    gain = [mdl '/Body ' bodyTags{k} ' To G01'];
    ok = ok && parameterMatrixEquals(gain, 'Gain', s) && ...
        parameterTextEquals(gain, 'Multiplication', 'Matrix(K*u)') && ...
        lineFeeds([mdl '/Vehicle Body 6DOF'], bodyPorts(k), gain, 1) && ...
        lineFeeds(gain, 1, [mdl '/' bodyDestinations{k}], 1);
end
ok = ok && lineFeeds([mdl '/Body Vb To G01'], 1, [mdl '/vb'], 1) && ...
    lineFeeds([mdl '/Body Pqr To G01'], 1, [mdl '/pqr'], 1);

externalGains = {'Ext Force To SAE', 'Ext Moment To SAE', 'Wind To SAE'};
sources = {'ext_force_b', 'ext_moment_b', 'wind_xyz'};
bodyInputPorts = [3, 4, 5];
for k = 1:3
    gain = [mdl '/' externalGains{k}];
    ok = ok && parameterMatrixEquals(gain, 'Gain', s) && ...
        parameterTextEquals(gain, 'Multiplication', 'Matrix(K*u)') && ...
        lineFeeds([mdl '/' sources{k}], 1, gain, 1) && ...
        lineFeeds(gain, 1, [mdl '/Vehicle Body 6DOF'], ...
        bodyInputPorts(k));
end

frontBlocks = {'FyToBody FR', 'FyToBody FL', ...
    'MyToBody FR', 'MyToBody FL', 'MzToBody FR', 'MzToBody FL'};
frontSources = {'DemuxFyF', 'DemuxFyF', 'DemuxMyF', ...
    'DemuxMyF', 'DemuxMzF', 'DemuxMzF'};
frontPorts = [1, 2, 1, 2, 1, 2];
for k = 1:numel(frontBlocks)
    gain = [mdl '/' frontBlocks{k}];
    ok = ok && parameterScalarEquals(gain, 'Gain', -1) && ...
        lineFeeds([mdl '/' frontSources{k}], frontPorts(k), gain, 1);
end
ok = ok && parameterScalarEquals([mdl '/MxToBody FL'], 'Gain', -1) && ...
    parameterScalarEquals([mdl '/MxToBody FR'], 'Gain', 1) && ...
    lineFeeds([mdl '/DemuxMxF'], 2, [mdl '/MxToBody FL'], 1) && ...
    lineFeeds([mdl '/DemuxMxF'], 1, [mdl '/MxToBody FR'], 1);

rearTags = {'RR', 'RL'};
for j = 1:2
    suffix = rearTags{j};
    rearBlocks = {['RearFyToBody ' suffix], ...
        ['RearMyToBody ' suffix], ['RearMzToBody ' suffix]};
    rearSources = {['FyB ' suffix], ['MyB ' suffix], 'DemuxMzR'};
    rearPorts = [1, 1, j];
    for k = 1:3
        gain = [mdl '/' rearBlocks{k}];
        ok = ok && parameterScalarEquals(gain, 'Gain', -1) && ...
            lineFeeds([mdl '/' rearSources{k}], rearPorts(k), gain, 1);
    end
    ok = ok && parameterTextEquals([mdl '/FxB ' suffix], ...
        'Inputs', '++') && ...
        parameterScalarEquals([mdl '/FNegSin ' suffix], 'Gain', -1);
end
ok = logical(ok);
end

function ok = normalForceSignAudit(mdl)
tags = {'FR', 'FL', 'Rear'};
ok = true;
for k = 1:numel(tags)
    raw = [mdl '/FzBody ' tags{k}];
    gain = [mdl '/FzToBody ' tags{k}];
    ok = ok && blockExists(raw) && blockExists(gain) && ...
        parameterScalarEquals(gain, 'Gain', -1) && ...
        lineFeeds(raw, 1, gain, 1);
end
ok = logical(ok);
end

function ok = ackermannEquationAudit(mdl)
left = [mdl '/Ackermann Rear/SumL'];
right = [mdl '/Ackermann Rear/SumR'];
ok = parameterTextEquals(left, 'Inputs', '++') && ...
    parameterTextEquals(right, 'Inputs', '+-');
end

function ok = speedAntiWindupAudit(mdl)
antiWindup = [mdl '/Speed Loop Front/AntiWindup'];
tunsat = [mdl '/Speed Loop Front/Tunsat'];
tsat = [mdl '/Speed Loop Front/Tsat'];
ok = parameterTextEquals(antiWindup, 'Inputs', '-+') && ...
    lineFeeds(tunsat, 1, antiWindup, 1) && ...
    lineFeeds(tsat, 1, antiWindup, 2);
end

function ok = bodyGeometryFirstMomentAudit(mdl)
try
    PU = plant_unknown_params();
    loadState = plant_unknown_load_schedule(0, PU);
    body = plant_unknown_body_mass_properties(loadState, PU);
    wheelbase = double(PU.geometry.wheelbase_m);
    finitePositive = all(isfinite([wheelbase, body.mass_kg, body.lf_m, ...
        body.cg_from_rear_m, body.cg_height_m])) && ...
        body.mass_kg > 0 && wheelbase > 0 && body.lf_m > 0 && ...
        body.cg_from_rear_m > 0 && body.cg_height_m > 0;
    momentClosure = abs((body.lf_m + body.cg_from_rear_m) - wheelbase) <= ...
        1e-12 * max(1, abs(wheelbase));
    expected = [body.lf_m; body.cg_from_rear_m; body.lf_m; body.lf_m; ...
        -body.cg_from_rear_m; -body.cg_from_rear_m];
    blocks = {[mdl '/Vehicle Body 6DOF'], [mdl '/Vehicle Body 6DOF'], ...
        [mdl '/GainX FR'], [mdl '/GainX FL'], [mdl '/GainX RR'], ...
        [mdl '/GainX RL']};
    parameters = {'a', 'b', 'Gain', 'Gain', 'Gain', 'Gain'};
    matches = true;
    for k = 1:numel(blocks)
        matches = matches && parameterScalarEquals(blocks{k}, ...
            parameters{k}, expected(k));
    end
    ok = logical(finitePositive && momentClosure && matches);
catch
    ok = false;
end
end

function ok = parameterTextEquals(block, parameter, expected)
try
    ok = strcmp(char(get_param(block, parameter)), expected);
catch
    ok = false;
end
end

function ok = parameterScalarEquals(block, parameter, expected)
try
    value = str2double(get_param(block, parameter));
    tolerance = 1e-10 * max(1, abs(expected));
    ok = isfinite(value) && abs(value - expected) <= tolerance;
catch
    ok = false;
end
end

function ok = parameterMatrixEquals(block, parameter, expected)
try
    value = str2num(get_param(block, parameter)); %#ok<ST2NM>
    ok = isequal(size(value), size(expected)) && ...
        max(abs(double(value(:)) - double(expected(:)))) <= 1e-12;
catch
    ok = false;
end
end

function ok = reshapeDimensionsAre(mdl, blockName, expected)
ok = false;
try
    block = [mdl '/' blockName];
    dimensions = str2num(get_param(block, 'OutputDimensions')); %#ok<ST2NM>
    ok = strcmp(get_param(block, 'OutputDimensionality'), 'Customize') && ...
        isequal(double(dimensions(:)).', double(expected(:)).');
catch
    ok = false;
end
end

function ok = subsystemPortAudit(mdl)
subsystems = {'Steering Actuator Rear', 'Ackermann Rear', ...
    'Speed Loop Front'};
expectedInputs = {["cmd"], ["dv"], ["vrex"; "vx"]};
expectedOutputs = {["deltaVirtual"], ["dl"; "dr"], ["Tf"]};
ok = true;
for k = 1:numel(subsystems)
    subsystem = [mdl '/' subsystems{k}];
    ok = ok && isequal(orderedPortNames(subsystem, 'Inport'), ...
        expectedInputs{k}) && ...
        isequal(orderedPortNames(subsystem, 'Outport'), ...
        expectedOutputs{k});
end
ok = logical(ok);
end

function exists = blockExists(path)
try
    get_param(path, 'Handle');
    exists = true;
catch
    exists = false;
end
end

function connected = lineFeeds(sourceBlock, sourcePort, ...
        destinationBlock, destinationPort)
connected = false;
try
    sourceHandles = get_param(sourceBlock, 'PortHandles');
    destinationHandles = get_param(destinationBlock, 'PortHandles');
    if sourcePort > numel(sourceHandles.Outport) || ...
            destinationPort > numel(destinationHandles.Inport)
        return;
    end
    line = get_param(sourceHandles.Outport(sourcePort), 'Line');
    if line == -1
        return;
    end
    destinations = get_param(line, 'DstPortHandle');
    connected = any(destinations(:) == ...
        destinationHandles.Inport(destinationPort));
catch
    connected = false;
end
end

function closeIfOwned(mdl, alreadyLoaded)
if ~alreadyLoaded && bdIsLoaded(mdl)
    close_system(mdl, 0);
end
end

function [status, authorized] = g12aGuard(projectRoot)
path = fullfile(projectRoot, 'docs', 'THEORY_GATES.md');
text = fileread(path);
startAt = strfind(text, '### G12A');
if isempty(startAt)
    status = "MISSING_FAIL_CLOSED";
    authorized = false;
    return;
end
section = text(startAt(1):min(startAt(1) + 800, strlength(string(text))));
tokens = regexp(section, '\*\*状态：\*\*\s*`([^`]+)`', ...
    'tokens', 'once');
if isempty(tokens)
    status = "UNPARSEABLE_FAIL_CLOSED";
else
    status = string(tokens{1});
end
authorized = any(status == ["VERIFIED", "FROZEN"]);
end

function [hits, readable] = textReferenceHits(folder, names, token)
hits = strings(0, 1);
readable = true;
for k = 1:numel(names)
    path = fullfile(folder, names{k});
    if ~isfile(path)
        readable = false;
        hits(end + 1, 1) = string(names{k}) + " -> MISSING"; %#ok<AGROW>
        continue;
    end
    if contains(lower(fileread(path)), lower(token))
        hits(end + 1, 1) = string(names{k}); %#ok<AGROW>
    end
end
end
