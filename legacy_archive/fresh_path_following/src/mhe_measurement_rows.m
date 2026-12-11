function rows = mhe_measurement_rows(win, scfg, mcfg)
%MHE_MEASUREMENT_ROWS Observations and declared whitening for one window.
%
% Values must be carried by the causal event contract.  No Truth signal or
% reconstructed future sample is consulted here.  Physical sensor noise,
% quantization q/sqrt(12), and the fixed numerical floor are combined as
% independent variances.

if ~isstruct(win) || ~isfield(win, 'events') || ...
        ~isfield(win, 'totalComponents')
    error('PFCS:MHERows:Window', ...
        'The MHE window does not carry events and totalComponents.');
end
if isempty(win.events) || win.totalComponents <= 0
    error('PFCS:MHERows:Empty', 'The MHE window has no measurement rows.');
end

n = win.totalComponents;
rows.value = zeros(n, 1);
rows.sigma = zeros(n, 1);
rows.isAngle = false(n, 1);
rows.channel = strings(n, 1);
rows.sampleId = zeros(n, 1);
rows.component = zeros(n, 1);
cursor = 0;
for k = 1:numel(win.events)
    event = win.events(k);
    validateEvent(event);
    index = find([scfg.channels.name] == string(event.name), 1);
    if isempty(index)
        error('PFCS:MHERows:Channel', ...
            'Window event names unknown channel "%s".', string(event.name));
    end
    channel = scfg.channels(index);
    component = event.components(:);
    observation = event.value(:);
    if numel(observation) ~= numel(component) || ...
            any(component < 1) || any(component > channel.dim) || ...
            any(component ~= round(component))
        error('PFCS:MHERows:Components', ...
            'Observed values do not match declared components for "%s".', ...
            string(event.name));
    end

    physicalSigma = zeros(numel(component), 1);
    quantSigma = zeros(numel(component), 1);
    if scfg.applyNoise
        physicalSigma = channel.sigma(component);
    end
    if scfg.applyQuant
        quantSigma = channel.quant(component) / sqrt(12);
    end
    floorSigma = numericalFloor(string(event.name), component, scfg, mcfg);
    sigma = sqrt(physicalSigma(:).^2 + quantSigma(:).^2 + ...
        floorSigma(:).^2);
    if any(~isfinite(sigma)) || any(sigma <= 0)
        error('PFCS:MHERows:Sigma', ...
            'Measurement whitening must be finite and positive.');
    end

    target = cursor + (1:numel(component));
    rows.value(target) = observation;
    rows.sigma(target) = sigma;
    rows.channel(target) = string(event.name);
    rows.sampleId(target) = event.sampleId;
    rows.component(target) = component;
    rows.isAngle(target) = string(event.name) == "gnss" & component == 3;
    cursor = cursor + numel(component);
end
if cursor ~= n || any(~isfinite(rows.value))
    error('PFCS:MHERows:RowCount', ...
        'Observed row count or values do not match the window contract.');
end
end

function sigma = numericalFloor(name, component, scfg, mcfg)
% Avoid accepting an independently chosen floor from a caller.  The
% supplied runtime profile is the single declared source for whitening.
if nargin < 4 || ~isstruct(mcfg) || ~isfield(mcfg, 'runtime')
    error('PFCS:MHERows:MHEConfig', 'mcfg must come from mhe_config.');
end
runtime = mcfg.runtime;
if ~isfield(runtime.measurementSigmaFloor, char(name))
    error('PFCS:MHERows:Floor', ...
        'No numerical sigma floor is declared for channel "%s".', name);
end
allFloors = runtime.measurementSigmaFloor.(char(name));
if isscalar(allFloors)
    sigma = repmat(allFloors, numel(component), 1);
else
    sigma = allFloors(component);
end
% scfg is deliberately touched only to make profile ownership explicit in
% this interface; it never supplies estimator tuning.
if ~isfield(scfg, 'profile')
    error('PFCS:MHERows:SensorConfig', 'scfg must come from sensor_config.');
end
end

function validateEvent(event)
required = {'name','t','tAvail','sampleId','components','value'};
if ~all(isfield(event, required)) || ...
        ~isscalar(event.t) || ~isfinite(event.t) || ...
        ~isscalar(event.tAvail) || ~isfinite(event.tAvail) || ...
        event.tAvail < event.t - 1e-12 || ...
        ~isscalar(event.sampleId) || ~isfinite(event.sampleId) || ...
        event.sampleId < 1 || event.sampleId ~= round(event.sampleId) || ...
        ~isnumeric(event.value) || any(~isfinite(event.value(:)))
    error('PFCS:MHERows:Event', ...
        'A measurement event violates the causal value contract.');
end
end
