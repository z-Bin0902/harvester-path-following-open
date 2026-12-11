function [estimateLog, diagnosticLog, runtime, estimates] = ...
        mhe_offline_replay(batchRows, commands, mcfg, scfg, mode)
%MHE_OFFLINE_REPLAY Replay causal batches through the online MHE runtime.
%
% This is not a separate estimator. Every row calls mhe_runtime_step, and
% the fixed-width pack/unpack round trip mirrors the Level-2 S-function's
% DWork boundary so equal inputs produce equal published outputs.

if nargin < 5 || strlength(string(mode)) == 0
    mode = mcfg.runtime.defaultMode;
end
schema = sensor_mhe_batch_schema(scfg);
if ~isnumeric(batchRows) || ~isreal(batchRows) || ...
        size(batchRows, 2) ~= schema.width
    error('PFCS:MHEOfflineReplay:BatchRows', ...
        'batchRows must be a real matrix with the causal batch width.');
end
commands = commands(:);
if numel(commands) ~= size(batchRows, 1) || any(~isfinite(commands))
    error('PFCS:MHEOfflineReplay:Commands', ...
        'commands must contain one finite applied command per batch row.');
end

runtime = mhe_runtime_init(mcfg, scfg, mode);
packed = mhe_runtime_pack(runtime, mcfg, scfg);
runtime = mhe_runtime_unpack(packed, mcfg, scfg);
output = mhe_output_schema("schema", mcfg.stateCount);
n = size(batchRows, 1);
estimateLog = nan(n, output.estimateWidth);
diagnosticLog = nan(n, output.diagnosticWidth);
estimates = cell(n, 1);
for k = 1:n
    tTick = batchRows(k, schema.tTickIndex);
    [runtime, estimate, meta] = mhe_runtime_step(runtime, ...
        batchRows(k, :), commands(k), tTick, mcfg, scfg, mode);
    [y, diagnostic] = mhe_output_schema("encode", estimate, meta, ...
        mcfg.stateCount);
    estimateLog(k, :) = y(:).';
    diagnosticLog(k, :) = diagnostic(:).';
    estimates{k} = estimate;
    packed = mhe_runtime_pack(runtime, mcfg, scfg);
    runtime = mhe_runtime_unpack(packed, mcfg, scfg);
end
end
