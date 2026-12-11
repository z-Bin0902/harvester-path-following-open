function runtime = mhe_runtime_init(mcfg, scfg, mode)
%MHE_RUNTIME_INIT Deterministic state for shared online/offline MHE runtime.

if nargin < 3 || strlength(string(mode)) == 0
    mode = mcfg.runtime.defaultMode;
end
mode = validateMode(mode);
schema = sensor_mhe_batch_schema(scfg);
validateConfiguration(mcfg, scfg);

runtime.schemaVersion = "PFCS_MHE_RUNTIME_STATE_V1";
runtime.mode = mode;
runtime.batchWidth = schema.width;
runtime.maxRows = ceil(mcfg.runtime.windowLength / scfg.Tsync) + 2;
runtime.batchRows = nan(0, schema.width);
runtime.commands = zeros(0, 1);
runtime.lastTick = -scfg.Tsync;
runtime.stepCount = 0;
runtime.failCount = 0;
runtime.arrival = [];
runtime.warm = [];
runtime.runtimeStatus = "INITIALIZED";
runtime.lastEstimate = [];
end

function validateConfiguration(mcfg, scfg)
if ~isstruct(mcfg) || ~isfield(mcfg, 'runtime') || ...
        ~isfield(mcfg.runtime, 'windowLength') || ...
        ~isfield(mcfg, 'theta0') || numel(mcfg.theta0) ~= 4 || ...
        ~isstruct(scfg) || ~isfield(scfg, 'Tsync') || ...
        ~isscalar(scfg.Tsync) || ~isfinite(scfg.Tsync) || scfg.Tsync <= 0
    error('PFCS:MHERuntime:Configuration', ...
        'mcfg and scfg do not satisfy the runtime configuration contract.');
end
ratio = mcfg.runtime.windowLength / scfg.Tsync;
if ~isfinite(ratio) || ratio < 1 || abs(ratio - round(ratio)) > 1e-10
    error('PFCS:MHERuntime:WindowGrid', ...
        'The runtime window must be an integer number of MHE ticks.');
end
end

function mode = validateMode(mode)
mode = string(mode);
if ~isscalar(mode) || ~any(mode == ["M0", "M1", "M2", "M4"])
    error('PFCS:MHERuntime:Mode', ...
        'MHE mode must be one of M0, M1, M2 or M4.');
end
end
