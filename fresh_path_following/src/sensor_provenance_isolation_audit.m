function report = sensor_provenance_isolation_audit(model)
%SENSOR_PROVENANCE_ISOLATION_AUDIT Fail-closed wiring audit for the exit.
%
%   report = SENSOR_PROVENANCE_ISOLATION_AUDIT(model)
%
% The provenance exit of sensor_sfun (output port 2) is Analysis-only by
% construction. This audit verifies on a LOADED harness model that
%   1. the Sensor block keeps exactly one truth input and at least two
%      output ports;
%   2. the Controller has exactly one input and that input originates from
%      Sensor output port 1 (and only from port 1);
%   3. Sensor output port 1 feeds the Controller and the Sensor Log sink;
%   4. Sensor output port 2 feeds exactly one destination, the
%      'Sensor Provenance Log' To-Workspace sink (Analysis), and is never
%      connected to the Controller;
%   5. the provenance sink is a To-Workspace block logging the declared
%      variable name.
%
% Any violation makes report.pass false and the failure detail is carried
% in report.details, so a deliberate re-wiring of the provenance exit into
% the Controller input FAILS CLOSED (used both by the runner integrity gate
% and by the deliberate-break acceptance anti-check).

report = struct();
report.schema_version = "PFCS_SENSOR_PROVENANCE_ISOLATION_AUDIT_V2";
report.pass = false;
report.model = string(model);
report.details = strings(0, 1);

try
    if ~bdIsLoaded(model)
        error('PFCS:SensorProvenanceAudit:NotLoaded', ...
            'The harness model is not loaded.');
    end

    sensorBlock = [model '/Sensor'];
    controllerBlock = [model '/Controller'];
    provenanceLogBlock = [model '/Sensor Provenance Log'];
    sensorLogBlock = [model '/Sensor Log'];

    sensorPorts = get_param(sensorBlock, 'PortHandles');
    if numel(sensorPorts.Inport) ~= 1
        error('PFCS:SensorProvenanceAudit:SensorInput', ...
            'The Sensor block must keep exactly one truth input port.');
    end
    if numel(sensorPorts.Outport) ~= 3
        error('PFCS:SensorProvenanceAudit:SensorOutputs', ...
            ['The Sensor block must expose exactly three declared outputs: ' ...
             'Fixed, Analysis provenance and arrived-only MHE batch.']);
    end

    controllerPorts = get_param(controllerBlock, 'PortHandles');
    if numel(controllerPorts.Inport) ~= 1
        error('PFCS:SensorProvenanceAudit:ControllerInputCount', ...
            'The Controller must keep exactly one input port.');
    end

    % Controller input must originate from Sensor output port 1.
    controllerLine = get_param(controllerPorts.Inport(1), 'Line');
    if controllerLine == -1
        error('PFCS:SensorProvenanceAudit:ControllerInputMissing', ...
            'The Controller input is not connected.');
    end
    sourcePort = get_param(controllerLine, 'SrcPortHandle');
    sourceBlock = get_param(sourcePort, 'Parent');
    if ~strcmp(sourceBlock, sensorBlock) || ...
            sourcePort ~= sensorPorts.Outport(1)
        error('PFCS:SensorProvenanceAudit:ControllerSource', ...
            ['The Controller input must originate from Sensor output port 1 ' ...
             'only; the provenance exit must never feed the Controller.']);
    end

    % Sensor output port 1 must feed the Controller and the Sensor Log.
    destinations1 = lineDestinations(sensorPorts.Outport(1));
    sensorLogPort = get_param(sensorLogBlock, 'PortHandles').Inport(1);
    if numel(destinations1) ~= 2 || ...
            ~hasDestination(destinations1, controllerPorts.Inport(1)) || ...
            ~hasDestination(destinations1, ...
            sensorLogPort)
        error('PFCS:SensorProvenanceAudit:SensorPortOne', ...
            ['Sensor output port 1 must feed the Controller input and the ' ...
             'Sensor Log sink.']);
    end

    % Sensor output port 2 must feed exactly the provenance Analysis log
    % and never the Controller.
    destinations2 = lineDestinations(sensorPorts.Outport(2));
    provenancePort = get_param(provenanceLogBlock, 'PortHandles').Inport(1);
    if numel(destinations2) ~= 1 || destinations2(1) ~= provenancePort
        error('PFCS:SensorProvenanceAudit:ProvenanceUnconnected', ...
            ['Sensor output port 2 must have exactly one destination: the ' ...
             'unique input of the Analysis provenance log.']);
    end
    for i = 1:numel(destinations2)
        destinationPort = destinations2(i);
        parentBlock = get_param(destinationPort, 'Parent');
        if ~strcmp(parentBlock, provenanceLogBlock)
            error('PFCS:SensorProvenanceAudit:ProvenanceEscape', ...
                ['Sensor output port 2 must connect only to the Sensor ' ...
                 'Provenance Log Analysis sink; it was connected to %s.'], ...
                parentBlock);
        end
    end

    % The provenance sink must be a To-Workspace block with the declared
    % variable name.
    validateWorkspaceSink(provenanceLogBlock, ...
        'fmpsr_sensor_provenance');
    validateWorkspaceSink(sensorLogBlock, 'fmpsr_sensor');

    report.pass = true;
    report.details(end + 1) = ...
        "Sensor/1 -> Controller/1 and Sensor Log; Sensor/2 -> Sensor Provenance Log only.";
catch exception
    report.details(end + 1) = string(exception.identifier) + ": " + ...
        string(exception.message);
end

function validateWorkspaceSink(block, variableName)
if ~strcmp(get_param(block, 'BlockType'), 'ToWorkspace') || ...
        ~strcmp(get_param(block, 'VariableName'), variableName) || ...
        ~strcmp(get_param(block, 'SaveFormat'), 'Structure With Time') || ...
        str2double(get_param(block, 'Decimation')) ~= 1 || ...
        ~strcmpi(get_param(block, 'MaxDataPoints'), 'inf')
    error('PFCS:SensorProvenanceAudit:LogContract', ...
        ['%s must be an untruncated, undecimated To Workspace sink using ' ...
         'Structure With Time and variable %s.'], block, variableName);
end
end
end

function destinations = lineDestinations(outputPortHandle)
lineHandle = get_param(outputPortHandle, 'Line');
if lineHandle == -1
    destinations = zeros(0, 1);
    return;
end
destinations = get_param(lineHandle, 'DstPortHandle');
if isempty(destinations)
    destinations = zeros(0, 1);
end
destinations = destinations(:);
end

function tf = hasDestination(destinations, expectedPort)
tf = any(destinations == expectedPort);
end
