function varargout = mhe_output_schema(action, varargin)
%MHE_OUTPUT_SCHEMA Fixed online-shadow output contract and codecs.
%
%   schema = MHE_OUTPUT_SCHEMA()
%   [estimateVector,diagnosticVector] = ...
%       MHE_OUTPUT_SCHEMA("encode",estimate,runtimeMeta)
%   decoded = MHE_OUTPUT_SCHEMA("decode",estimateVector,diagnosticVector)
%
% Output 1 is deliberately small and controller-facing. In an adaptive
% mode, publishedTheta is the current numerically accepted constrained
% least-squares estimate; parameterGate remains diagnostic-only:
%   [schemaCode; valid; xHat(8); publishedTheta(4); publishedModeCode]
%
% Output 2 is a 32-entry diagnostic record.  String statuses are converted
% by closed enumerations: an unknown status is rejected instead of being
% silently collapsed into an apparently successful code.

if nargin == 0
    action = "schema";
end
action = string(action);
switch action
    case "schema"
        if numel(varargin) >= 1
            stateCount = varargin{1};
        else
            stateCount = 8;
        end
        varargout{1} = buildSchema(stateCount);
    case "encode"
        if numel(varargin) ~= 3
            error('PFCS:MHEOutput:EncodeArguments', ...
                'encode requires estimate, runtimeMeta and stateCount.');
        end
        [varargout{1}, varargout{2}] = encodeOutput( ...
            varargin{1}, varargin{2}, varargin{3});
    case "decode"
        if numel(varargin) ~= 3
            error('PFCS:MHEOutput:DecodeArguments', ...
                'decode requires the two output vectors and stateCount.');
        end
        varargout{1} = decodeOutput(varargin{1}, varargin{2}, varargin{3});
    case "mode_code"
        varargout{1} = enumCode(string(varargin{1}), modeNames(), ...
            'PFCS:MHEOutput:Mode');
    case "mode_name"
        varargout{1} = enumName(varargin{1}, modeNames(), ...
            'PFCS:MHEOutput:Mode');
    otherwise
        error('PFCS:MHEOutput:Action', ...
            'Unknown output-schema action "%s".', action);
end
end

function schema = buildSchema(stateCount)
if ~(isscalar(stateCount) && (stateCount == 6 || stateCount == 8))
    error('PFCS:MHEOutput:StateCount', ...
        'The output schema supports the declared 6- or 8-state models only.');
end
schema.schema_version = "PFCS_MHE_OUTPUT_V2";
schema.schema_code = 2;
schema.stateCount = stateCount;
schema.estimateWidth = stateCount + 7;
schema.diagnosticWidth = 32;

schema.estimate.schemaCode = 1;
schema.estimate.valid = 2;
schema.estimate.xHat = 3:(2 + stateCount);
schema.estimate.theta = (3 + stateCount):(2 + stateCount + 4);
schema.estimate.publishedMode = schema.estimateWidth;

names = ["schemaCode", "valid", "tTick", "tWindow", ...
    "measurementRows", "solverExitFlag", "solverStatus", ...
    "solveTimeMs", "deadlineExceeded", "objective", ...
    "firstOrderOptimality", "iterations", "functionCount", ...
    "fallbackUsed", "fallbackReason", "requestedMode", ...
    "publishedMode", "gatePassed", "gateReason", "gateStreak", ...
    "informationRank", "conditionNumber", "maxMarginalStd", ...
    "evidencePassed", "boundsInterior", "trajectoryBoundsPassed", ...
    "failCount", "d1", "d2", "d3", "batchEventCount", ...
    "runtimeStatus"];
for k = 1:numel(names)
    schema.diagnostic.(char(names(k))) = k;
end
schema.modeNames = modeNames();
schema.solverStatusNames = solverStatusNames();
schema.fallbackReasonNames = fallbackReasonNames();
schema.gateReasonNames = gateReasonNames();
schema.runtimeStatusNames = runtimeStatusNames();
end

function [y, diagnostic] = encodeOutput(estimate, meta, stateCount)
schema = buildSchema(stateCount);
estimate = validateEstimate(estimate, stateCount);
meta = validateMeta(meta);

y = nan(schema.estimateWidth, 1);
y(schema.estimate.schemaCode) = schema.schema_code;
y(schema.estimate.valid) = double(logical(estimate.valid));
y(schema.estimate.xHat) = estimate.xHat(:);
y(schema.estimate.theta) = estimate.theta(:);
y(schema.estimate.publishedMode) = enumCode( ...
    string(estimate.publishedMode), modeNames(), 'PFCS:MHEOutput:Mode');

gate = estimate.parameterGate;
diagnostic = nan(schema.diagnosticWidth, 1);
d = schema.diagnostic;
diagnostic(d.schemaCode) = schema.schema_code;
diagnostic(d.valid) = double(logical(estimate.valid));
diagnostic(d.tTick) = meta.tTick;
diagnostic(d.tWindow) = meta.tWindow;
diagnostic(d.measurementRows) = estimate.measurementRows;
diagnostic(d.solverExitFlag) = estimate.solverExitFlag;
diagnostic(d.solverStatus) = enumCode(string(estimate.solverStatus), ...
    solverStatusNames(), 'PFCS:MHEOutput:SolverStatus');
diagnostic(d.solveTimeMs) = estimate.solveTimeMs;
diagnostic(d.deadlineExceeded) = double(logical(estimate.deadlineExceeded));
diagnostic(d.objective) = estimate.objective;
diagnostic(d.firstOrderOptimality) = estimate.firstOrderOptimality;
diagnostic(d.iterations) = estimate.iterations;
diagnostic(d.functionCount) = estimate.functionCount;
diagnostic(d.fallbackUsed) = double(logical(estimate.fallbackUsed));
diagnostic(d.fallbackReason) = enumCode(string(estimate.fallbackReason), ...
    fallbackReasonNames(), 'PFCS:MHEOutput:FallbackReason');
diagnostic(d.requestedMode) = enumCode(string(estimate.requestedMode), ...
    modeNames(), 'PFCS:MHEOutput:Mode');
diagnostic(d.publishedMode) = y(schema.estimate.publishedMode);
diagnostic(d.gatePassed) = double(logical(gate.passed));
diagnostic(d.gateReason) = enumCode(string(gate.reason), ...
    gateReasonNames(), 'PFCS:MHEOutput:GateReason');
diagnostic(d.gateStreak) = gate.streak;
diagnostic(d.informationRank) = gate.informationRank;
diagnostic(d.conditionNumber) = gate.conditionNumber;
if isempty(gate.marginalStd)
    diagnostic(d.maxMarginalStd) = NaN;
else
    diagnostic(d.maxMarginalStd) = max(gate.marginalStd(:));
end
diagnostic(d.evidencePassed) = double(logical(gate.evidencePassed));
diagnostic(d.boundsInterior) = double(logical(gate.boundsInterior));
diagnostic(d.trajectoryBoundsPassed) = ...
    double(logical(estimate.trajectoryBoundsPassed));
diagnostic(d.failCount) = meta.failCount;
diagnostic([d.d1, d.d2, d.d3]) = estimate.d(:);
diagnostic(d.batchEventCount) = meta.batchEventCount;
diagnostic(d.runtimeStatus) = enumCode(string(meta.runtimeStatus), ...
    runtimeStatusNames(), 'PFCS:MHEOutput:RuntimeStatus');
end

function decoded = decodeOutput(y, diagnostic, stateCount)
schema = buildSchema(stateCount);
y = requireVector(y, schema.estimateWidth, 'estimate');
diagnostic = requireVector(diagnostic, schema.diagnosticWidth, 'diagnostic');
if y(schema.estimate.schemaCode) ~= schema.schema_code || ...
        diagnostic(schema.diagnostic.schemaCode) ~= schema.schema_code
    error('PFCS:MHEOutput:SchemaCode', ...
        'MHE output vectors have an unknown schema code.');
end
d = schema.diagnostic;
decoded.schema_version = schema.schema_version;
decoded.valid = logicalFlag(y(schema.estimate.valid), 'valid');
decoded.xHat = y(schema.estimate.xHat);
decoded.theta = y(schema.estimate.theta);
decoded.publishedMode = enumName(y(schema.estimate.publishedMode), ...
    modeNames(), 'PFCS:MHEOutput:Mode');
decoded.tTick = diagnostic(d.tTick);
decoded.tWindow = diagnostic(d.tWindow);
decoded.measurementRows = diagnostic(d.measurementRows);
decoded.solverExitFlag = diagnostic(d.solverExitFlag);
decoded.solverStatus = enumName(diagnostic(d.solverStatus), ...
    solverStatusNames(), 'PFCS:MHEOutput:SolverStatus');
decoded.solveTimeMs = diagnostic(d.solveTimeMs);
decoded.deadlineExceeded = logicalFlag( ...
    diagnostic(d.deadlineExceeded), 'deadlineExceeded');
decoded.objective = diagnostic(d.objective);
decoded.firstOrderOptimality = diagnostic(d.firstOrderOptimality);
decoded.iterations = diagnostic(d.iterations);
decoded.functionCount = diagnostic(d.functionCount);
decoded.fallbackUsed = logicalFlag(diagnostic(d.fallbackUsed), ...
    'fallbackUsed');
decoded.fallbackReason = enumName(diagnostic(d.fallbackReason), ...
    fallbackReasonNames(), 'PFCS:MHEOutput:FallbackReason');
decoded.requestedMode = enumName(diagnostic(d.requestedMode), ...
    modeNames(), 'PFCS:MHEOutput:Mode');
decoded.failCount = diagnostic(d.failCount);
decoded.d = diagnostic([d.d1, d.d2, d.d3]);
decoded.batchEventCount = diagnostic(d.batchEventCount);
decoded.runtimeStatus = enumName(diagnostic(d.runtimeStatus), ...
    runtimeStatusNames(), 'PFCS:MHEOutput:RuntimeStatus');
decoded.diagnosticVector = diagnostic;
end

function estimate = validateEstimate(estimate, stateCount)
required = {'valid', 'xHat', 'theta', 'd', 'requestedMode', ...
    'publishedMode', 'solverExitFlag', 'solverStatus', 'solveTimeMs', ...
    'deadlineExceeded', 'objective', 'firstOrderOptimality', ...
    'iterations', 'functionCount', 'measurementRows', 'fallbackUsed', ...
    'fallbackReason', 'parameterGate', 'trajectoryBoundsPassed'};
if ~isstruct(estimate) || ~all(isfield(estimate, required))
    error('PFCS:MHEOutput:EstimateContract', ...
        'The estimate does not satisfy the MHE core output contract.');
end
if numel(estimate.xHat) ~= stateCount || numel(estimate.theta) ~= 4 || ...
        numel(estimate.d) ~= 3
    error('PFCS:MHEOutput:EstimateDimensions', ...
        'xHat, theta and d must contain stateCount, 4 and 3 entries.');
end
gateFields = {'passed', 'reason', 'streak', 'informationRank', ...
    'conditionNumber', 'marginalStd', 'evidencePassed', 'boundsInterior'};
if ~isstruct(estimate.parameterGate) || ...
        ~all(isfield(estimate.parameterGate, gateFields))
    error('PFCS:MHEOutput:GateContract', ...
        'parameterGate does not satisfy the output contract.');
end
end

function meta = validateMeta(meta)
required = {'tTick', 'tWindow', 'failCount', 'batchEventCount', ...
    'runtimeStatus'};
if ~isstruct(meta) || ~all(isfield(meta, required)) || ...
        any(~isfinite([meta.tTick, meta.tWindow, meta.failCount, ...
        meta.batchEventCount])) || meta.tTick < 0 || meta.tWindow < 0 || ...
        meta.failCount < 0 || meta.failCount ~= floor(meta.failCount) || ...
        meta.batchEventCount < 0 || ...
        meta.batchEventCount ~= floor(meta.batchEventCount)
    error('PFCS:MHEOutput:RuntimeMeta', ...
        'runtimeMeta is missing or malformed.');
end
end

function value = requireVector(value, width, label)
if ~isnumeric(value) || ~isreal(value) || numel(value) ~= width
    error('PFCS:MHEOutput:VectorWidth', ...
        '%s output must contain exactly %d real entries.', label, width);
end
value = value(:);
end

function flag = logicalFlag(value, name)
if ~isscalar(value) || ~isfinite(value) || ~ismember(value, [0, 1])
    error('PFCS:MHEOutput:LogicalFlag', ...
        '%s must be encoded as zero or one.', name);
end
flag = logical(value);
end

function code = enumCode(name, names, identifier)
idx = find(names == string(name), 1);
if isempty(idx)
    error(identifier, 'Unknown enumeration value "%s".', string(name));
end
code = idx - 1;
end

function name = enumName(code, names, identifier)
if ~isscalar(code) || ~isfinite(code) || code ~= floor(code) || ...
        code < 0 || code >= numel(names)
    error(identifier, 'Unknown enumeration code %.17g.', code);
end
name = names(code + 1);
end

function names = modeNames()
names = ["M0", "M1", "M2", "M4"];
end

function names = solverStatusNames()
names = ["NOT_RUN", "ACCEPTED", "SOLVER_UNAVAILABLE", ...
    "INSUFFICIENT_ROWS", "NONFINITE_SOLUTION", ...
    "EXITFLAG_REJECTED", "OPTIMALITY_REJECTED", ...
    "DECISION_BOUNDS_REJECTED", "TRAJECTORY_BOUNDS_REJECTED", ...
    "PARAMETER_GATE_FALLBACK_M0_ACCEPTED", "M0_FALLBACK_FAILED", ...
    "WINDOW_EMPTY"];
end

function names = fallbackReasonNames()
names = ["NONE", "PARAMETER_GATE_FAILED_TO_M0", ...
    "NON_M0_SOLVER_FAILED_TO_M0", "SOLVER_UNAVAILABLE", ...
    "INSUFFICIENT_ROWS", "NONFINITE_SOLUTION", ...
    "EXITFLAG_REJECTED", "OPTIMALITY_REJECTED", ...
    "DECISION_BOUNDS_REJECTED", "TRAJECTORY_BOUNDS_REJECTED", ...
    "M0_FALLBACK_FAILED", "WINDOW_EMPTY"];
end

function names = gateReasonNames()
names = ["NOT_RUN", "NOT_EVALUATED", "M0_FIXED", "PASSED", ...
    "MASS_CG_EVIDENCE_MISSING", "MASS_CG_NOT_QUASI_STATIC", ...
    "INFORMATION_RANK", "INFORMATION_CONDITION", "MARGINAL_STD", ...
    "PARAMETER_AT_BOUND", "CONSECUTIVE_WINDOWS", ...
    "SOLVER_UNAVAILABLE", "INSUFFICIENT_ROWS", ...
    "NONFINITE_SOLUTION", "EXITFLAG_REJECTED", ...
    "OPTIMALITY_REJECTED", "DECISION_BOUNDS_REJECTED", ...
    "TRAJECTORY_BOUNDS_REJECTED", "M0_FALLBACK_FAILED"];
end

function names = runtimeStatusNames()
names = ["INITIALIZED", "STARTUP_ACCUMULATING", "SOLVED", ...
    "CORE_REJECTED", "WINDOW_EMPTY"];
end
