function result = pfcs_classify_endpoint_completion(data, policy)
%PFCS_CLASSIFY_ENDPOINT_COMPLETION Classify endpoint completion separately.
%
%   RESULT = PFCS_CLASSIFY_ENDPOINT_COMPLETION(DATA, POLICY) keeps the
%   performance scoring window outside this function.  It anchors endpoint
%   completion to the runner's controller path-end tick and, only when the
%   strict Truth scoring window is incomplete, may inspect the immediately
%   following real controller tick.  No synthetic sample, rolling grace, or
%   spatial tolerance is introduced.
%
%   DATA contains already canonicalized time vectors, Truth progress rebuilt
%   in full historical order at controller ticks, and precomputed guard
%   masks.  Truth remains an Analysis-only input.

validateInputs(data, policy);

tController = double(data.controller_time_s(:));
tTruth = double(data.truth_time_s(:));
tSensor = double(data.sensor_time_s(:));
tApplied = double(data.applied_time_s(:));
tolerance = double(policy.timeComparisonToleranceS);
anchorTime = double(data.controller_path_end_time_s);

result = defaultResult(policy, anchorTime);
if ~logical(data.runner_path_end_reached)
    result.completion_failure_reason = ...
        "CONTROLLER_PATH_END_ANCHOR_UNAVAILABLE";
    return;
end

anchorIndex = find(abs(tController - anchorTime) <= tolerance);
if numel(anchorIndex) ~= 1
    result.completion_failure_reason = ...
        "CONTROLLER_PATH_END_ANCHOR_UNAVAILABLE";
    return;
end
anchorIndex = anchorIndex(1);
result.completion_status = "INCOMPLETE";
result.completion_truth_path_end_at_anchor = ...
    logical(data.truth_path_end_at_controller(anchorIndex));
result.completion_measured_sstar_at_anchor_m = ...
    double(data.measured_sstar_m(anchorIndex));
result.completion_truth_sstar_at_anchor_m = ...
    double(data.truth_sstar_m(anchorIndex));

strictCompleted = logical(data.strict_path_completed);
if strictCompleted ~= result.completion_truth_path_end_at_anchor
    result.completion_failure_reason = ...
        "STRICT_COMPLETION_ALIGNMENT_MISMATCH";
    return;
end
if strictCompleted
    confirmationIndex = anchorIndex;
    result.completion_confirmation_tick_count = 0;
else
    confirmationIndex = anchorIndex + 1;
    if confirmationIndex > numel(tController)
        result.completion_failure_reason = ...
            "NEXT_CONTROLLER_TICK_UNAVAILABLE";
        return;
    end
    delay = tController(confirmationIndex) - tController(anchorIndex);
    maximumDelay = double(policy.controllerTsS) * ...
        double(policy.completionMaxGraceControllerTicks);
    if delay <= tolerance || delay > maximumDelay + tolerance
        result.completion_failure_reason = ...
            "NEXT_CONTROLLER_TICK_OUTSIDE_ONE_PERIOD";
        return;
    end
    if tController(confirmationIndex) > ...
            double(data.available_log_end_time_s) + tolerance
        result.completion_failure_reason = ...
            "NEXT_CONTROLLER_TICK_UNAVAILABLE";
        return;
    end
    result.completion_grace_used = true;
    result.completion_confirmation_tick_count = 1;
end

confirmationTime = tController(confirmationIndex);
result.completion_available = true;
result.completion_confirmation_time_s = confirmationTime;
result.completion_confirmation_delay_s = max(confirmationTime - ...
    anchorTime, 0);
result.completion_truth_path_end_at_confirmation = ...
    logical(data.truth_path_end_at_controller(confirmationIndex));
result.completion_truth_sstar_at_confirmation_m = ...
    double(data.truth_sstar_m(confirmationIndex));

controllerWindow = false(size(tController));
controllerWindow(anchorIndex:confirmationIndex) = true;
truthWindow = openClosedIntervalMask(tTruth, anchorTime, ...
    confirmationTime, tolerance);
sensorWindow = openClosedIntervalMask(tSensor, anchorTime, ...
    confirmationTime, tolerance);
appliedWindow = openClosedIntervalMask(tApplied, anchorTime, ...
    confirmationTime, tolerance);

result.completion_guard_evaluated = true;
result.completion_guard_solver_failure_count = sumMask( ...
    data.controller_guard_solver_failure, controllerWindow);
result.completion_guard_fallback_count = sumMask( ...
    data.controller_guard_fallback, controllerWindow);
result.completion_guard_controller_fault_count = sumMask( ...
    data.controller_guard_controller_fault, controllerWindow);
result.completion_guard_constraint_violation_count = ...
    sumMask(data.controller_guard_constraint_violation, controllerWindow) + ...
    sumMask(data.truth_guard_constraint_violation, truthWindow);
result.completion_guard_plant_invalid_sample_count = ...
    sumMask(data.controller_guard_plant_invalid, controllerWindow) + ...
    sumMask(data.truth_guard_plant_invalid, truthWindow);
result.completion_guard_data_invalid_sample_count = ...
    sumMask(data.controller_guard_data_invalid, controllerWindow) + ...
    sumMask(data.truth_guard_data_invalid, truthWindow) + ...
    sumMask(data.sensor_guard_data_invalid, sensorWindow) + ...
    sumMask(data.applied_guard_data_invalid, appliedWindow);
result.completion_guard_link_invalid_sample_count = ...
    sumMask(data.controller_guard_link_invalid, controllerWindow) + ...
    sumMask(data.sensor_guard_link_invalid, sensorWindow);

guardCounts = [ ...
    result.completion_guard_solver_failure_count; ...
    result.completion_guard_fallback_count; ...
    result.completion_guard_controller_fault_count; ...
    result.completion_guard_constraint_violation_count; ...
    result.completion_guard_plant_invalid_sample_count; ...
    result.completion_guard_data_invalid_sample_count; ...
    result.completion_guard_link_invalid_sample_count];
result.completion_guard_passed = all(guardCounts == 0);

if ~result.completion_guard_passed
    result.completion_failure_reason = guardFailureReason(result);
    return;
end
if strictCompleted
    result.completion_status = "COMPLETED_IN_SCORING_WINDOW";
    result.completion_path_completed = true;
    result.completion_failure_reason = "NONE";
elseif result.completion_truth_path_end_at_confirmation
    result.completion_status = "COMPLETED_AT_NEXT_CONTROLLER_TICK";
    result.completion_path_completed = true;
    result.completion_failure_reason = "NONE";
else
    result.completion_failure_reason = ...
        "TRUTH_INCOMPLETE_AFTER_ONE_CONTROLLER_TICK";
end
end

function result = defaultResult(policy, anchorTime)
result.completion_policy_id = string(policy.completionPolicyId);
result.completion_status = "INCOMPLETE";
result.completion_failure_reason = "UNCLASSIFIED";
result.completion_available = false;
result.completion_path_completed = false;
result.completion_truth_path_end_at_anchor = false;
result.completion_truth_path_end_at_confirmation = false;
result.completion_grace_used = false;
result.completion_guard_evaluated = false;
result.completion_guard_passed = false;
result.completion_anchor_time_s = anchorTime;
result.completion_confirmation_time_s = NaN;
result.completion_confirmation_delay_s = NaN;
result.completion_confirmation_tick_count = 0;
result.completion_measured_sstar_at_anchor_m = NaN;
result.completion_truth_sstar_at_anchor_m = NaN;
result.completion_truth_sstar_at_confirmation_m = NaN;
result.completion_guard_solver_failure_count = NaN;
result.completion_guard_fallback_count = NaN;
result.completion_guard_controller_fault_count = NaN;
result.completion_guard_constraint_violation_count = NaN;
result.completion_guard_plant_invalid_sample_count = NaN;
result.completion_guard_data_invalid_sample_count = NaN;
result.completion_guard_link_invalid_sample_count = NaN;
end

function reason = guardFailureReason(result)
if result.completion_guard_data_invalid_sample_count > 0
    reason = "NONFINITE_OR_MISSING_CONFIRMATION_DATA";
elseif result.completion_guard_plant_invalid_sample_count > 0
    reason = "PLANT_INVALID_DURING_CONFIRMATION";
elseif result.completion_guard_link_invalid_sample_count > 0
    reason = "SENSOR_OR_REFERENCE_INVALID_DURING_CONFIRMATION";
elseif result.completion_guard_controller_fault_count > 0
    reason = "CONTROLLER_FAULT_DURING_CONFIRMATION";
elseif result.completion_guard_solver_failure_count > 0
    reason = "SOLVER_FAILURE_DURING_CONFIRMATION";
elseif result.completion_guard_fallback_count > 0
    reason = "SOLVER_FALLBACK_DURING_CONFIRMATION";
elseif result.completion_guard_constraint_violation_count > 0
    reason = "CONSTRAINT_VIOLATION_DURING_CONFIRMATION";
else
    reason = "UNCLASSIFIED_CONFIRMATION_GUARD_FAILURE";
end
end

function mask = openClosedIntervalMask(time, firstTime, lastTime, tolerance)
if lastTime <= firstTime + tolerance
    mask = false(size(time));
else
    mask = time > firstTime + tolerance & ...
        time <= lastTime + tolerance;
end
end

function count = sumMask(values, window)
count = sum(logical(values(:)) & logical(window(:)));
end

function validateInputs(data, policy)
if ~isstruct(data) || ~isscalar(data)
    error('PFCS:EndpointCompletion:DataType', ...
        'data must be a scalar struct.');
end
if ~isstruct(policy) || ~isscalar(policy)
    error('PFCS:EndpointCompletion:PolicyType', ...
        'policy must be a scalar struct.');
end
dataFields = { ...
    'controller_time_s', 'truth_time_s', 'sensor_time_s', ...
    'applied_time_s', 'controller_path_end_time_s', ...
    'available_log_end_time_s', 'runner_path_end_reached', ...
    'strict_path_completed', 'truth_path_end_at_controller', ...
    'measured_sstar_m', 'truth_sstar_m', ...
    'controller_guard_solver_failure', ...
    'controller_guard_fallback', ...
    'controller_guard_controller_fault', ...
    'controller_guard_constraint_violation', ...
    'controller_guard_plant_invalid', ...
    'controller_guard_data_invalid', ...
    'controller_guard_link_invalid', ...
    'truth_guard_constraint_violation', ...
    'truth_guard_plant_invalid', 'truth_guard_data_invalid', ...
    'sensor_guard_data_invalid', 'sensor_guard_link_invalid', ...
    'applied_guard_data_invalid'};
requireFields(data, dataFields, 'data');
policyFields = { ...
    'completionPolicyId', 'completionMaxGraceControllerTicks', ...
    'completionRequireSafeGrace', 'controllerTsS', ...
    'timeComparisonToleranceS'};
requireFields(policy, policyFields, 'policy');

tController = validateTime(data.controller_time_s, 'controller_time_s');
tTruth = validateTime(data.truth_time_s, 'truth_time_s');
tSensor = validateTime(data.sensor_time_s, 'sensor_time_s');
tApplied = validateTime(data.applied_time_s, 'applied_time_s');
validateFiniteScalar(data.available_log_end_time_s, ...
    'available_log_end_time_s');
validateLogicalScalar(data.runner_path_end_reached, ...
    'runner_path_end_reached');
validateLogicalScalar(data.strict_path_completed, ...
    'strict_path_completed');
if logical(data.runner_path_end_reached)
    validateFiniteScalar(data.controller_path_end_time_s, ...
        'controller_path_end_time_s');
elseif ~(isnumeric(data.controller_path_end_time_s) && ...
        isreal(data.controller_path_end_time_s) && ...
        isscalar(data.controller_path_end_time_s) && ...
        isnan(data.controller_path_end_time_s))
    error('PFCS:EndpointCompletion:ScalarValue', ...
        ['controller_path_end_time_s must be finite when the runner ' ...
         'reported path end, and NaN otherwise.']);
end
expectedAvailableEnd = min([tController(end), tTruth(end), ...
    tSensor(end), tApplied(end)]);
if abs(double(data.available_log_end_time_s) - expectedAvailableEnd) > ...
        double(policy.timeComparisonToleranceS)
    error('PFCS:EndpointCompletion:AvailableEndMismatch', ...
        ['available_log_end_time_s must equal the minimum end time of ' ...
         'the supplied canonical streams.']);
end

validateLogicalVector(data.truth_path_end_at_controller, ...
    numel(tController), 'truth_path_end_at_controller');
validateNumericVector(data.measured_sstar_m, numel(tController), ...
    'measured_sstar_m');
validateNumericVector(data.truth_sstar_m, numel(tController), ...
    'truth_sstar_m');
controllerMasks = { ...
    'controller_guard_solver_failure', ...
    'controller_guard_fallback', ...
    'controller_guard_controller_fault', ...
    'controller_guard_constraint_violation', ...
    'controller_guard_plant_invalid', ...
    'controller_guard_data_invalid', ...
    'controller_guard_link_invalid'};
for i = 1:numel(controllerMasks)
    validateLogicalVector(data.(controllerMasks{i}), ...
        numel(tController), controllerMasks{i});
end
truthMasks = {'truth_guard_constraint_violation', ...
    'truth_guard_plant_invalid', 'truth_guard_data_invalid'};
for i = 1:numel(truthMasks)
    validateLogicalVector(data.(truthMasks{i}), numel(tTruth), ...
        truthMasks{i});
end
sensorMasks = {'sensor_guard_data_invalid', ...
    'sensor_guard_link_invalid'};
for i = 1:numel(sensorMasks)
    validateLogicalVector(data.(sensorMasks{i}), numel(tSensor), ...
        sensorMasks{i});
end
validateLogicalVector(data.applied_guard_data_invalid, numel(tApplied), ...
    'applied_guard_data_invalid');

policyId = string(policy.completionPolicyId);
if ~isscalar(policyId) || ismissing(policyId) || ...
        policyId ~= "PFCS_ENDPOINT_COMPLETION_POLICY_ONE_TICK_V1"
    error('PFCS:EndpointCompletion:PolicyValue', ...
        ['completionPolicyId must select the reviewed one-tick ' ...
         'endpoint policy.']);
end
if ~isnumeric(policy.completionMaxGraceControllerTicks) || ...
        ~isreal(policy.completionMaxGraceControllerTicks) || ...
        ~isscalar(policy.completionMaxGraceControllerTicks) || ...
        ~isfinite(policy.completionMaxGraceControllerTicks) || ...
        policy.completionMaxGraceControllerTicks ~= ...
        fix(policy.completionMaxGraceControllerTicks) || ...
        policy.completionMaxGraceControllerTicks ~= 1
    error('PFCS:EndpointCompletion:PolicyValue', ...
        'Exactly one controller grace tick is required.');
end
validateLogicalScalar(policy.completionRequireSafeGrace, ...
    'completionRequireSafeGrace');
if ~logical(policy.completionRequireSafeGrace)
    error('PFCS:EndpointCompletion:PolicyValue', ...
        'The endpoint confirmation guard cannot be disabled.');
end
validatePositiveScalar(policy.controllerTsS, 'controllerTsS');
validateNonnegativeScalar(policy.timeComparisonToleranceS, ...
    'timeComparisonToleranceS');
end

function time = validateTime(value, name)
if ~isnumeric(value) || ~isreal(value)
    error('PFCS:EndpointCompletion:TimeType', ...
        '%s must be real numeric.', name);
end
time = double(value(:));
if isempty(time) || any(~isfinite(time)) || any(diff(time) <= 0)
    error('PFCS:EndpointCompletion:TimeValue', ...
        '%s must be finite, nonempty, and strictly increasing.', name);
end
end

function validateNumericVector(value, expectedLength, name)
if ~isnumeric(value) || ~isreal(value) || ...
        numel(value) ~= expectedLength
    error('PFCS:EndpointCompletion:VectorValue', ...
        '%s must contain one real numeric value per time sample.', name);
end
end

function validateLogicalVector(value, expectedLength, name)
if numel(value) ~= expectedLength || ...
        ~(islogical(value) || (isnumeric(value) && isreal(value) && ...
        all(isfinite(value(:))) && all(ismember(value(:), [0, 1]))))
    error('PFCS:EndpointCompletion:MaskValue', ...
        '%s must be a finite logical mask matching its time vector.', name);
end
end

function validateLogicalScalar(value, name)
if ~isscalar(value) || ...
        ~(islogical(value) || (isnumeric(value) && isreal(value) && ...
        isfinite(value) && ismember(value, [0, 1])))
    error('PFCS:EndpointCompletion:LogicalValue', ...
        '%s must be a logical scalar.', name);
end
end

function validateFiniteScalar(value, name)
if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) || ...
        ~isfinite(value)
    error('PFCS:EndpointCompletion:ScalarValue', ...
        '%s must be a finite real scalar.', name);
end
end

function validatePositiveScalar(value, name)
validateFiniteScalar(value, name);
if value <= 0
    error('PFCS:EndpointCompletion:ScalarValue', ...
        '%s must be strictly positive.', name);
end
end

function validateNonnegativeScalar(value, name)
validateFiniteScalar(value, name);
if value < 0
    error('PFCS:EndpointCompletion:ScalarValue', ...
        '%s must be nonnegative.', name);
end
end

function requireFields(value, names, owner)
for i = 1:numel(names)
    if ~isfield(value, names{i})
        error('PFCS:EndpointCompletion:MissingField', ...
            '%s.%s is required.', owner, names{i});
    end
end
end
