function policy = pfcs_run_artifact_policy(run)
%PFCS_RUN_ARTIFACT_POLICY Validate and normalize immutable artifact labels.
%
% The Fixed-MPC runner writes the same policy at the run, run.policy and
% run.meta layers. This helper rejects conflicting copies. TUNING_SET
% records additionally require a pre-simulation run context and matching
% behavior hashes; they cannot be created by changing only an outer label.
% Historical diagnostic records with no configuration-provenance source
% remain readable. Once any configuration-provenance source is present, the
% complete policy/context/controller-summary chain is required and checked.

if ~isstruct(run) || ~isscalar(run)
    error('PFCS:ArtifactPolicy:RunType', ...
        'run must be a scalar struct.');
end
emptyStruct = struct();
runPolicy = emptyStruct;
runMeta = emptyStruct;
if isfield(run, 'policy')
    runPolicy = requireScalarStruct(run.policy, 'run.policy');
end
if isfield(run, 'meta')
    runMeta = requireScalarStruct(run.meta, 'run.meta');
end

statusValues = [textField(run, 'status', 'run'), ...
    textField(runPolicy, 'status', 'run.policy'), ...
    textField(runMeta, 'status', 'run.meta')];
policy.status = consistentText(statusValues, ...
    "EXPLORATORY_NOT_OFFICIAL", 'status');
if ~any(policy.status == ["EXPLORATORY_NOT_OFFICIAL", "TUNING_SET"])
    error('PFCS:ArtifactPolicy:Status', ...
        'Unsupported artifact status %s.', policy.status);
end

conclusionValues = [logicalField(run, 'conclusion_allowed', 'run'), ...
    logicalField(runPolicy, 'conclusion_allowed', 'run.policy'), ...
    logicalField(runMeta, 'conclusion_allowed', 'run.meta')];
policy.conclusion_allowed = consistentLogical(conclusionValues, false, ...
    'conclusion_allowed');
if policy.conclusion_allowed
    error('PFCS:ArtifactPolicy:ConclusionAllowed', ...
        'Fixed-MPC diagnostic/tuning artifacts must forbid conclusions.');
end

studyValues = [textField(run, 'study_purpose', 'run'), ...
    textField(runPolicy, 'study_purpose', 'run.policy'), ...
    textField(runMeta, 'study_purpose', 'run.meta')];
roleValues = [textField(run, 'dataset_role', 'run'), ...
    textField(runPolicy, 'dataset_role', 'run.policy'), ...
    textField(runMeta, 'dataset_role', 'run.meta')];

if policy.status == "TUNING_SET"
    requireAllPresent(statusValues, 'status');
    requireAllPresent(studyValues, 'study_purpose');
    requireAllPresent(roleValues, 'dataset_role');
    if any(isnan(conclusionValues))
        error('PFCS:ArtifactPolicy:IncompleteTuningLabels', ...
            ['TUNING_SET conclusion_allowed must be present at every ' ...
             'artifact layer.']);
    end
    policy.study_purpose = consistentText(studyValues, ...
        "FIXED_MPC_WEIGHT_TUNING", 'study_purpose');
    policy.dataset_role = consistentText(roleValues, ...
        "TUNING_SET", 'dataset_role');
    if policy.study_purpose ~= "FIXED_MPC_WEIGHT_TUNING" || ...
            policy.dataset_role ~= "TUNING_SET"
        error('PFCS:ArtifactPolicy:TuningLabels', ...
            ['TUNING_SET records require study_purpose=' ...
             'FIXED_MPC_WEIGHT_TUNING and dataset_role=TUNING_SET.']);
    end
    policy = tuningFields(policy, runPolicy, runMeta);
else
    policy.study_purpose = consistentText(studyValues, ...
        "DIAGNOSTIC_ONLY", 'study_purpose');
    policy.dataset_role = consistentText(roleValues, ...
        "DIAGNOSTIC_ONLY", 'dataset_role');
    policy = diagnosticFields(policy, runPolicy, runMeta);
end
end

function policy = diagnosticFields(policy, runPolicy, runMeta)
policy.tuning_set_id = "";
policy.candidate_id = "";
policy.tuning_phase = "DIAGNOSTIC";
policy.weight_status = "";
policy.controller_config_hash = "";
policy.weight_set_hash = "";
policy.nonweight_config_hash = "";
policy.solver_profile_hash = "";

% Do not use generic labels or the old controller-summary weights as the
% modernity trigger: immutable 2026-07-29 records legitimately contain
% those fields. Configuration-specific policy fields, context fields, and
% behavior fingerprints are the compatibility boundary.
hashNames = {'controller_config_hash', 'weight_set_hash', ...
    'nonweight_config_hash', 'solver_profile_hash'};
policyTriggerNames = [{'weight_status'}, hashNames];
modernSourcesPresent = any(isfield(runPolicy, policyTriggerNames));
if isfield(runMeta, 'run_context')
    contextCandidate = requireScalarStruct(runMeta.run_context, ...
        'run.meta.run_context');
    contextTriggerNames = {'weight_status', 'requested_weights', ...
        'requested_weight_set_hash', 'effective_weight_set_hash', ...
        'effective_controller_config_hash'};
    modernSourcesPresent = modernSourcesPresent || ...
        any(isfield(contextCandidate, contextTriggerNames));
end
if isfield(runMeta, 'controller_summary')
    summaryCandidate = requireScalarStruct(runMeta.controller_summary, ...
        'run.meta.controller_summary');
    summaryTriggerNames = [{'behavior_snapshot'}, hashNames];
    modernSourcesPresent = modernSourcesPresent || ...
        any(isfield(summaryCandidate, summaryTriggerNames));
end
if ~modernSourcesPresent
    return;
end

requiredPolicyFields = {'dataset_role', 'tuning_set_id', 'candidate_id', ...
    'tuning_phase', 'weight_status', 'controller_config_hash', ...
    'weight_set_hash', 'nonweight_config_hash', 'solver_profile_hash'};
if ~all(isfield(runPolicy, requiredPolicyFields))
    error('PFCS:ArtifactPolicy:IncompleteDiagnosticSources', ...
        ['A diagnostic record with configuration provenance requires the ' ...
         'complete run.policy source set.']);
end
if ~isfield(runMeta, 'run_context')
    error('PFCS:ArtifactPolicy:IncompleteDiagnosticSources', ...
        ['A diagnostic record with configuration provenance requires ' ...
         'run.meta.run_context.']);
end
context = requireScalarStruct(runMeta.run_context, ...
    'run.meta.run_context');
requiredContextFields = {'schema_version', 'status', 'dataset_role', ...
    'conclusion_allowed', 'study_purpose', 'tuning_set_id', ...
    'candidate_id', 'phase', 'weight_status', ...
    'weight_override_applied', 'requested_weights', ...
    'requested_weight_set_hash', 'effective_weight_set_hash', ...
    'effective_controller_config_hash'};
if ~all(isfield(context, requiredContextFields)) || ...
        string(context.schema_version) ~= "PFCS_RUN_CONTEXT_V1" || ...
        string(context.status) ~= policy.status || ...
        string(context.dataset_role) ~= policy.dataset_role || ...
        logical(context.conclusion_allowed) ~= ...
        policy.conclusion_allowed || ...
        string(context.study_purpose) ~= policy.study_purpose
    error('PFCS:ArtifactPolicy:DiagnosticContext', ...
        'The diagnostic run context is incomplete or inconsistently labelled.');
end

policy.tuning_set_id = matchingDiagnosticText(runPolicy, ...
    'tuning_set_id', context, 'tuning_set_id');
policy.candidate_id = matchingDiagnosticText(runPolicy, ...
    'candidate_id', context, 'candidate_id');
policy.tuning_phase = matchingDiagnosticText(runPolicy, ...
    'tuning_phase', context, 'phase');
policy.weight_status = matchingRequiredText(runPolicy, ...
    'weight_status', context, 'weight_status');
if strlength(policy.tuning_set_id) ~= 0 || ...
        strlength(policy.candidate_id) ~= 0 || ...
        policy.tuning_phase ~= "DIAGNOSTIC"
    error('PFCS:ArtifactPolicy:DiagnosticIdentity', ...
        'Diagnostic records require empty tuning IDs and phase DIAGNOSTIC.');
end
if ~validLogicalScalar(context.weight_override_applied) || ...
        logical(context.weight_override_applied)
    error('PFCS:ArtifactPolicy:DiagnosticOverride', ...
        'Diagnostic records must declare weight_override_applied=false.');
end
requestedWeights = requireScalarStruct(context.requested_weights, ...
    'run.meta.run_context.requested_weights');
if ~isempty(fieldnames(requestedWeights)) || ...
        strlength(string(context.requested_weight_set_hash)) ~= 0
    error('PFCS:ArtifactPolicy:DiagnosticRequest', ...
        'Diagnostic records must not declare requested tuning weights.');
end

if ~isfield(runMeta, 'controller_summary')
    error('PFCS:ArtifactPolicy:IncompleteDiagnosticSources', ...
        ['A diagnostic record with configuration provenance requires ' ...
         'run.meta.controller_summary.']);
end
summary = requireScalarStruct(runMeta.controller_summary, ...
    'run.meta.controller_summary');
requiredSummaryFields = [{'weight_status', 'weights', ...
    'behavior_snapshot'}, hashNames];
if ~all(isfield(summary, requiredSummaryFields))
    error('PFCS:ArtifactPolicy:IncompleteDiagnosticSources', ...
        'The diagnostic controller summary lacks provenance fields.');
end
summaryWeightStatus = textField(summary, 'weight_status', ...
    'run.meta.controller_summary');
if summaryWeightStatus ~= policy.weight_status
    error('PFCS:ArtifactPolicy:WeightStatusConflict', ...
        'controller_summary.weight_status conflicts with the run context.');
end

for i = 1:numel(hashNames)
    name = hashNames{i};
    value = matchingRequiredText(runPolicy, name, summary, name);
    validateHash(value, name);
    policy.(name) = value;
end
if string(context.effective_weight_set_hash) ~= ...
        policy.weight_set_hash || ...
        string(context.effective_controller_config_hash) ~= ...
        policy.controller_config_hash
    error('PFCS:ArtifactPolicy:DiagnosticContextHashConflict', ...
        'The diagnostic effective hashes disagree with run.policy.');
end

snapshot = requireScalarStruct(summary.behavior_snapshot, ...
    'run.meta.controller_summary.behavior_snapshot');
if ~all(isfield(snapshot, {'weight_set', 'nonweight_config'})) || ...
        ~isfield(snapshot.nonweight_config, 'solver_profile')
    error('PFCS:ArtifactPolicy:BehaviorSnapshotSchema', ...
        'The controller behavior snapshot is incomplete.');
end
if ~isequaln(orderfields(requireScalarStruct(summary.weights, ...
        'run.meta.controller_summary.weights')), ...
        orderfields(requireScalarStruct(snapshot.weight_set, ...
        'run.meta.controller_summary.behavior_snapshot.weight_set')))
    error('PFCS:ArtifactPolicy:WeightSnapshotConflict', ...
        'controller_summary.weights conflicts with the behavior snapshot.');
end
recomputed.weight_set_hash = canonicalSha256(snapshot.weight_set);
recomputed.nonweight_config_hash = canonicalSha256(snapshot.nonweight_config);
recomputed.solver_profile_hash = ...
    canonicalSha256(snapshot.nonweight_config.solver_profile);
recomputed.controller_config_hash = canonicalSha256(snapshot);
for i = 1:numel(hashNames)
    name = hashNames{i};
    if recomputed.(name) ~= policy.(name)
        error('PFCS:ArtifactPolicy:HashRecomputeMismatch', ...
            '%s does not match the stored behavior snapshot.', name);
    end
end
end

function policy = tuningFields(policy, runPolicy, runMeta)
if ~isfield(runMeta, 'run_context')
    error('PFCS:ArtifactPolicy:MissingRunContext', ...
        'A TUNING_SET run requires run.meta.run_context.');
end
context = requireScalarStruct(runMeta.run_context, ...
    'run.meta.run_context');
requiredContextFields = {'schema_version', 'status', 'dataset_role', ...
    'conclusion_allowed', 'study_purpose', 'requested_weights', ...
    'requested_weight_set_hash', 'effective_weight_set_hash', ...
    'effective_controller_config_hash'};
if ~all(isfield(context, requiredContextFields)) || ...
        string(context.schema_version) ~= "PFCS_RUN_CONTEXT_V1" || ...
        string(context.status) ~= policy.status || ...
        string(context.dataset_role) ~= policy.dataset_role || ...
        logical(context.conclusion_allowed) ~= ...
        policy.conclusion_allowed || ...
        string(context.study_purpose) ~= policy.study_purpose
    error('PFCS:ArtifactPolicy:RunContextLabels', ...
        'The pre-simulation run context is incomplete or inconsistently labelled.');
end
policy.tuning_set_id = matchingRequiredText(runPolicy, ...
    'tuning_set_id', context, 'tuning_set_id');
policy.candidate_id = matchingRequiredText(runPolicy, ...
    'candidate_id', context, 'candidate_id');
policy.tuning_phase = matchingRequiredText(runPolicy, ...
    'tuning_phase', context, 'phase');
policy.weight_status = matchingRequiredText(runPolicy, ...
    'weight_status', context, 'weight_status');
if ~any(policy.tuning_phase == ...
        ["NOMINAL_CANDIDATE", "POST_FREEZE_REPLAY"])
    error('PFCS:ArtifactPolicy:TuningPhase', ...
        'Unsupported TUNING_SET phase %s.', policy.tuning_phase);
end
if ~isfield(context, 'weight_override_applied') || ...
        ~isscalar(context.weight_override_applied) || ...
        ~(islogical(context.weight_override_applied) || ...
        (isnumeric(context.weight_override_applied) && ...
        isfinite(context.weight_override_applied) && ...
        any(context.weight_override_applied == [0, 1])))
    error('PFCS:ArtifactPolicy:OverrideFlag', ...
        'run.meta.run_context.weight_override_applied is required.');
end
overrideApplied = logical(context.weight_override_applied);
if policy.tuning_phase == "NOMINAL_CANDIDATE"
    phaseValid = policy.weight_status == "TUNING_CANDIDATE" && ...
        overrideApplied;
else
    phaseValid = policy.weight_status == "FROZEN_AFTER_TUNING_SET" && ...
        ~overrideApplied;
end
if ~phaseValid
    error('PFCS:ArtifactPolicy:PhaseWeightStatus', ...
        'TUNING_SET phase, weight status and override flag disagree.');
end

if ~isfield(runMeta, 'controller_summary')
    error('PFCS:ArtifactPolicy:MissingControllerSummary', ...
        'A TUNING_SET run requires run.meta.controller_summary.');
end
summary = requireScalarStruct(runMeta.controller_summary, ...
    'run.meta.controller_summary');
summaryWeightStatus = textField(summary, 'weight_status', ...
    'run.meta.controller_summary');
if summaryWeightStatus ~= policy.weight_status
    error('PFCS:ArtifactPolicy:WeightStatusConflict', ...
        'controller_summary.weight_status conflicts with the run context.');
end
hashNames = {'controller_config_hash', 'weight_set_hash', ...
    'nonweight_config_hash', 'solver_profile_hash'};
for i = 1:numel(hashNames)
    name = hashNames{i};
    value = matchingRequiredText(runPolicy, name, summary, name);
    validateHash(value, name);
    policy.(name) = value;
end

if string(context.requested_weight_set_hash) ~= ...
        policy.weight_set_hash || ...
        string(context.effective_weight_set_hash) ~= ...
        policy.weight_set_hash || ...
        string(context.effective_controller_config_hash) ~= ...
        policy.controller_config_hash
    error('PFCS:ArtifactPolicy:RunContextHashConflict', ...
        'The pre-simulation/effective run-context hashes disagree.');
end

requiredSummaryFields = {'behavior_snapshot', 'weights'};
if ~all(isfield(summary, requiredSummaryFields))
    error('PFCS:ArtifactPolicy:MissingBehaviorSnapshot', ...
        'TUNING_SET controller_summary lacks weights/behavior_snapshot.');
end
snapshot = requireScalarStruct(summary.behavior_snapshot, ...
    'run.meta.controller_summary.behavior_snapshot');
if ~all(isfield(snapshot, {'weight_set', 'nonweight_config'})) || ...
        ~isfield(snapshot.nonweight_config, 'solver_profile')
    error('PFCS:ArtifactPolicy:BehaviorSnapshotSchema', ...
        'The controller behavior snapshot is incomplete.');
end
if ~isequaln(orderfields(summary.weights), ...
        orderfields(snapshot.weight_set))
    error('PFCS:ArtifactPolicy:WeightSnapshotConflict', ...
        'controller_summary.weights conflicts with the behavior snapshot.');
end
requestedWeights = requireScalarStruct(context.requested_weights, ...
    'run.meta.run_context.requested_weights');
if ~isequaln(orderfields(requestedWeights), ...
        orderfields(snapshot.weight_set))
    error('PFCS:ArtifactPolicy:RequestedWeightConflict', ...
        'The requested weights conflict with the effective behavior snapshot.');
end
recomputed.weight_set_hash = canonicalSha256(snapshot.weight_set);
recomputed.nonweight_config_hash = ...
    canonicalSha256(snapshot.nonweight_config);
recomputed.solver_profile_hash = ...
    canonicalSha256(snapshot.nonweight_config.solver_profile);
recomputed.controller_config_hash = canonicalSha256(snapshot);
for i = 1:numel(hashNames)
    name = hashNames{i};
    if recomputed.(name) ~= policy.(name)
        error('PFCS:ArtifactPolicy:HashRecomputeMismatch', ...
            '%s does not match the stored behavior snapshot.', name);
    end
end
end

function value = matchingDiagnosticText(left, leftName, right, rightName)
if ~isfield(left, leftName) || ~isfield(right, rightName)
    error('PFCS:ArtifactPolicy:IncompleteDiagnosticSources', ...
        'Diagnostic source field %s is required at both layers.', leftName);
end
leftValue = textField(left, leftName, 'run.policy');
rightValue = textField(right, rightName, 'run.meta.run_context');
if leftValue ~= rightValue
    error('PFCS:ArtifactPolicy:DiagnosticFieldConflict', ...
        'Diagnostic field %s conflicts across source layers.', leftName);
end
value = leftValue;
end

function validateHash(value, name)
if strlength(value) ~= 64 || ...
        isempty(regexp(char(value), '^[0-9a-f]{64}$', 'once'))
    error('PFCS:ArtifactPolicy:HashFormat', ...
        '%s must be a lowercase hexadecimal SHA-256.', name);
end
end

function tf = validLogicalScalar(value)
tf = isscalar(value) && (islogical(value) || ...
    (isnumeric(value) && isfinite(value) && any(value == [0, 1])));
end

function value = matchingRequiredText(left, leftName, right, rightName)
leftValue = textField(left, leftName, 'run.policy');
rightValue = textField(right, rightName, 'run.meta');
if strlength(leftValue) == 0 || strlength(rightValue) == 0
    error('PFCS:ArtifactPolicy:MissingTuningField', ...
        'TUNING_SET field %s is required at both policy layers.', leftName);
end
if leftValue ~= rightValue
    error('PFCS:ArtifactPolicy:TuningFieldConflict', ...
        'TUNING_SET field %s conflicts across policy layers.', leftName);
end
value = leftValue;
end

function value = consistentText(values, defaultValue, label)
present = strlength(values) > 0;
if ~any(present)
    value = string(defaultValue);
    return;
end
uniqueValues = unique(values(present));
if numel(uniqueValues) ~= 1
    error('PFCS:ArtifactPolicy:TextConflict', ...
        '%s conflicts across run artifact layers.', label);
end
value = uniqueValues;
end

function value = consistentLogical(values, defaultValue, label)
present = ~isnan(values);
if ~any(present)
    value = logical(defaultValue);
    return;
end
uniqueValues = unique(values(present));
if numel(uniqueValues) ~= 1
    error('PFCS:ArtifactPolicy:LogicalConflict', ...
        '%s conflicts across run artifact layers.', label);
end
value = logical(uniqueValues);
end

function requireAllPresent(values, label)
if any(strlength(values) == 0)
    error('PFCS:ArtifactPolicy:IncompleteTuningLabels', ...
        'TUNING_SET %s must be present at every artifact layer.', label);
end
end

function value = textField(owner, name, ownerLabel)
value = "";
if ~isfield(owner, name)
    return;
end
raw = owner.(name);
if ~(ischar(raw) && isrow(raw)) && ...
        ~(isstring(raw) && isscalar(raw))
    error('PFCS:ArtifactPolicy:TextType', ...
        '%s.%s must be a text scalar.', ownerLabel, name);
end
value = string(raw);
if ismissing(value)
    value = "";
end
end

function value = logicalField(owner, name, ownerLabel)
value = NaN;
if ~isfield(owner, name)
    return;
end
raw = owner.(name);
if ~isscalar(raw) || ...
        ~(islogical(raw) || (isnumeric(raw) && isfinite(raw) && ...
        any(raw == [0, 1])))
    error('PFCS:ArtifactPolicy:LogicalType', ...
        '%s.%s must be a logical scalar.', ownerLabel, name);
end
value = double(logical(raw));
end

function value = requireScalarStruct(value, label)
if ~isstruct(value) || ~isscalar(value)
    error('PFCS:ArtifactPolicy:StructType', ...
        '%s must be a scalar struct.', label);
end
end

function digestText = canonicalSha256(value)
canonical = canonicalizeValue(value);
text = jsonencode(canonical);
bytes = unicode2native(text, 'UTF-8');
messageDigest = java.security.MessageDigest.getInstance('SHA-256');
messageDigest.update(int8(bytes));
digest = typecast(messageDigest.digest(), 'uint8');
digestText = lower(string(reshape(dec2hex(digest, 2).', 1, [])));
end

function value = canonicalizeValue(value)
if isstruct(value)
    names = sort(fieldnames(value));
    value = orderfields(value, names);
    for elementIndex = 1:numel(value)
        for fieldIndex = 1:numel(names)
            name = names{fieldIndex};
            value(elementIndex).(name) = ...
                canonicalizeValue(value(elementIndex).(name));
        end
    end
elseif iscell(value)
    for elementIndex = 1:numel(value)
        value{elementIndex} = canonicalizeValue(value{elementIndex});
    end
end
end
