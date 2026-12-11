function report = mhe_shadow_isolation_audit(model, shadowEnabled)
%MHE_SHADOW_ISOLATION_AUDIT Fail-closed online shadow wiring audit.
%
% The optional MHE receives only Sensor output 3 (arrived measurements) and
% the already-applied Fixed-MPC command. Its outputs and input batch may
% terminate only at the three declared Analysis logs. No MHE output has a
% path to Controller or Plant, so enabling the shadow cannot alter control.

report.schema_version = "PFCS_MHE_SHADOW_ISOLATION_AUDIT_V1";
report.pass = false;
report.model = string(model);
report.shadow_enabled = false;
report.details = strings(0, 1);

try
    shadowEnabled = validateFlag(shadowEnabled);
    report.shadow_enabled = shadowEnabled;
    if ~bdIsLoaded(model)
        error('PFCS:MheShadowAudit:NotLoaded', ...
            'The harness model is not loaded.');
    end

    sensor = [model '/Sensor'];
    controller = [model '/Controller'];
    plant = [model '/Plant'];
    sensorPorts = get_param(sensor, 'PortHandles');
    controllerPorts = get_param(controller, 'PortHandles');
    plantPorts = get_param(plant, 'PortHandles');
    if numel(sensorPorts.Outport) ~= 3 || ...
            numel(controllerPorts.Inport) ~= 1 || ...
            numel(controllerPorts.Outport) ~= 2 || ...
            numel(plantPorts.Inport) ~= 2
        error('PFCS:MheShadowAudit:BasePorts', ...
            'Sensor, Controller or Plant does not expose its declared ports.');
    end
    requireInputSource(controllerPorts.Inport(1), sensorPorts.Outport(1), ...
        'Controller input must originate from Sensor output 1.');
    requireInputSource(plantPorts.Inport(1), controllerPorts.Outport(1), ...
        'Plant command input must originate from Fixed Controller output 1.');

    applied = [model '/Applied Command Log'];
    validateWorkspaceSink(applied, 'fmpsr_applied_command');

    if ~shadowEnabled
        if ~isempty(lineDestinations(sensorPorts.Outport(3)))
            error('PFCS:MheShadowAudit:DisabledBatchConnected', ...
                'Sensor output 3 must be unconnected when shadow is disabled.');
        end
        forbidden = {'MHE Shadow','MHE Arrival Log','MHE Estimate Log', ...
            'MHE Diagnostic Log'};
        for k = 1:numel(forbidden)
            if blockExists([model '/' forbidden{k}])
                error('PFCS:MheShadowAudit:DisabledBlockExists', ...
                    'Block %s must not exist in a disabled harness.', ...
                    forbidden{k});
            end
        end
        requireExactDestinations(controllerPorts.Outport(1), ...
            [plantPorts.Inport(1); getInport(applied)], ...
            'Disabled Fixed command destinations');
        report.pass = true;
        report.details(end + 1) = ...
            "Shadow disabled: Sensor/3 is disconnected and no MHE block exists.";
        return;
    end

    mhe = [model '/MHE Shadow'];
    arrivalLog = [model '/MHE Arrival Log'];
    estimateLog = [model '/MHE Estimate Log'];
    diagnosticLog = [model '/MHE Diagnostic Log'];
    if ~blockExists(mhe) || ...
            ~strcmp(get_param(mhe, 'FunctionName'), 'mhe_sfun')
        error('PFCS:MheShadowAudit:MheFunction', ...
            'The enabled MHE Shadow block must use mhe_sfun.');
    end
    mhePorts = get_param(mhe, 'PortHandles');
    if numel(mhePorts.Inport) ~= 2 || numel(mhePorts.Outport) ~= 2
        error('PFCS:MheShadowAudit:MhePorts', ...
            'MHE Shadow must expose exactly two inputs and two outputs.');
    end

    validateWorkspaceSink(arrivalLog, 'fmpsr_mhe_arrivals');
    validateWorkspaceSink(estimateLog, 'fmpsr_mhe_estimate');
    validateWorkspaceSink(diagnosticLog, 'fmpsr_mhe_diagnostic');

    requireInputSource(mhePorts.Inport(1), sensorPorts.Outport(3), ...
        'MHE input 1 must originate from arrived-only Sensor output 3.');
    requireInputSource(mhePorts.Inport(2), controllerPorts.Outport(1), ...
        'MHE input 2 must originate from the applied Fixed command.');
    requireExactDestinations(sensorPorts.Outport(3), ...
        [mhePorts.Inport(1); getInport(arrivalLog)], ...
        'Sensor arrived-batch destinations');
    requireExactDestinations(mhePorts.Outport(1), getInport(estimateLog), ...
        'MHE estimate destinations');
    requireExactDestinations(mhePorts.Outport(2), getInport(diagnosticLog), ...
        'MHE diagnostic destinations');
    requireExactDestinations(controllerPorts.Outport(1), ...
        [plantPorts.Inport(1); getInport(applied); mhePorts.Inport(2)], ...
        'Fixed command destinations');

    plantOutputDestinations = lineDestinations(plantPorts.Outport(1));
    allowedTruthDestinations = [getInport(sensor); ...
        getInport([model '/Truth Log'])];
    if ~sameHandleSet(plantOutputDestinations, allowedTruthDestinations)
        error('PFCS:MheShadowAudit:TruthEscape', ...
            'Plant Truth may feed only Sensor and Truth Analysis log.');
    end
    if any(ismember([mhePorts.Outport(:); sensorPorts.Outport(3)], ...
            [controllerPorts.Inport(:); plantPorts.Inport(:)]))
        error('PFCS:MheShadowAudit:ControlAuthority', ...
            'MHE or batch output handle was aliased to a control input.');
    end

    report.pass = true;
    report.details(end + 1) = ...
        "Sensor/3 -> MHE/1 and arrival log; applied command -> MHE/2; MHE outputs -> Analysis logs only.";
catch ME
    report.details(end + 1) = string(ME.identifier) + ": " + ...
        string(ME.message);
end
end

function flag = validateFlag(value)
if ~isscalar(value) || ...
        ~(islogical(value) || isnumeric(value)) || ...
        ~isfinite(double(value)) || ~ismember(double(value), [0, 1])
    error('PFCS:MheShadowAudit:Flag', ...
        'shadowEnabled must be a scalar logical flag.');
end
flag = logical(value);
end

function tf = blockExists(block)
tf = getSimulinkBlockHandle(block) ~= -1;
end

function port = getInport(block)
ports = get_param(block, 'PortHandles');
if numel(ports.Inport) ~= 1
    error('PFCS:MheShadowAudit:SinkPort', ...
        '%s must expose exactly one input.', block);
end
port = ports.Inport(1);
end

function requireInputSource(inputPort, expectedOutputPort, message)
line = get_param(inputPort, 'Line');
if line == -1 || get_param(line, 'SrcPortHandle') ~= expectedOutputPort
    error('PFCS:MheShadowAudit:InputSource', '%s', message);
end
end

function requireExactDestinations(outputPort, expected, label)
observed = lineDestinations(outputPort);
if ~sameHandleSet(observed, expected)
    error('PFCS:MheShadowAudit:Destinations', ...
        '%s do not match the declared exact destination set.', label);
end
end

function tf = sameHandleSet(a, b)
a = sort(double(a(:)));
b = sort(double(b(:)));
tf = isequal(a, b);
end

function destinations = lineDestinations(outputPort)
line = get_param(outputPort, 'Line');
if line == -1
    destinations = zeros(0, 1);
    return;
end
destinations = get_param(line, 'DstPortHandle');
if isempty(destinations)
    destinations = zeros(0, 1);
end
destinations = destinations(:);
end

function validateWorkspaceSink(block, variableName)
if ~blockExists(block) || ...
        ~strcmp(get_param(block, 'BlockType'), 'ToWorkspace') || ...
        ~strcmp(get_param(block, 'VariableName'), variableName) || ...
        ~strcmp(get_param(block, 'SaveFormat'), 'Structure With Time') || ...
        str2double(get_param(block, 'Decimation')) ~= 1 || ...
        ~strcmpi(get_param(block, 'MaxDataPoints'), 'inf')
    error('PFCS:MheShadowAudit:LogContract', ...
        ['%s must be an untruncated, undecimated Structure With Time ' ...
         'To Workspace sink using variable %s.'], block, variableName);
end
end