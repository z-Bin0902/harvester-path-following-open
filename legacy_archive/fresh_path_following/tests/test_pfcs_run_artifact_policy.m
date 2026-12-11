function tests = test_pfcs_run_artifact_policy
%TEST_PFCS_RUN_ARTIFACT_POLICY Fail-closed label propagation tests.
tests = functiontests(localfunctions);
end

function setupOnce(testCase)
projectRoot = fileparts(fileparts(mfilename('fullpath')));
sourceDirectory = fullfile(projectRoot, 'src');
addpath(sourceDirectory);
testCase.TestData.SourceDirectory = sourceDirectory;
end

function teardownOnce(testCase)
rmpath(testCase.TestData.SourceDirectory);
end

function testLegacyDiagnosticLabelsRemainCompatible(testCase)
run.status = "EXPLORATORY_NOT_OFFICIAL";
run.conclusion_allowed = false;
run.study_purpose = "DIAGNOSTIC_ONLY";
run.policy = struct('status', run.status, ...
    'conclusion_allowed', false, 'study_purpose', run.study_purpose);
run.meta = run.policy;
% These fields existed before configuration fingerprints and must not, by
% themselves, make an immutable diagnostic record look modern.
run.meta.controller_summary.weight_status = "PROPOSED_INITIAL";
run.meta.controller_summary.weights = struct('qEy', 25);

policy = pfcs_run_artifact_policy(run);
verifyEqual(testCase, policy.status, "EXPLORATORY_NOT_OFFICIAL");
verifyEqual(testCase, policy.dataset_role, "DIAGNOSTIC_ONLY");
verifyFalse(testCase, policy.conclusion_allowed);
end

function testCompleteModernDiagnosticSourcesAreAccepted(testCase)
run = validDiagnosticRun();
policy = pfcs_run_artifact_policy(run);

verifyEqual(testCase, policy.status, "EXPLORATORY_NOT_OFFICIAL");
verifyEqual(testCase, policy.dataset_role, "DIAGNOSTIC_ONLY");
verifyEqual(testCase, policy.tuning_phase, "DIAGNOSTIC");
verifyEqual(testCase, policy.weight_status, ...
    string(run.meta.run_context.weight_status));
verifyEqual(testCase, policy.controller_config_hash, ...
    string(run.meta.controller_summary.controller_config_hash));
verifyEqual(testCase, policy.weight_set_hash, ...
    string(run.meta.controller_summary.weight_set_hash));
end

function testPartialModernDiagnosticPolicyFailsClosed(testCase)
run = validDiagnosticRun();
run.policy = rmfield(run.policy, 'solver_profile_hash');

verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:IncompleteDiagnosticSources');
end

function testDiagnosticContextHashConflictIsRejected(testCase)
run = validDiagnosticRun();
run.meta.run_context.effective_weight_set_hash = ...
    string(repmat('0', 1, 64));

verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:DiagnosticContextHashConflict');
end

function testDiagnosticCoherentFakeHashFailsRecomputation(testCase)
run = validDiagnosticRun();
fake = string(repmat('0', 1, 64));
run.policy.weight_set_hash = fake;
run.meta.controller_summary.weight_set_hash = fake;
run.meta.run_context.effective_weight_set_hash = fake;

verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:HashRecomputeMismatch');
end

function testDiagnosticMissingBehaviorSnapshotFailsClosed(testCase)
run = validDiagnosticRun();
run.meta.controller_summary = rmfield( ...
    run.meta.controller_summary, 'behavior_snapshot');

verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:IncompleteDiagnosticSources');
end

function testCompleteTuningPolicyIsAccepted(testCase)
run = validTuningRun();
policy = pfcs_run_artifact_policy(run);

verifyEqual(testCase, policy.status, "TUNING_SET");
verifyEqual(testCase, policy.dataset_role, "TUNING_SET");
verifyEqual(testCase, policy.study_purpose, ...
    "FIXED_MPC_WEIGHT_TUNING");
verifyEqual(testCase, policy.tuning_set_id, "TSET-UNIT");
verifyEqual(testCase, policy.candidate_id, "W00");
verifyEqual(testCase, policy.tuning_phase, "NOMINAL_CANDIDATE");
end

function testChangingOnlyOuterStatusIsRejected(testCase)
run = validTuningRun();
run.status = "EXPLORATORY_NOT_OFFICIAL";
verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:TextConflict');
end

function testMissingPreSimulationContextIsRejected(testCase)
run = validTuningRun();
run.meta = rmfield(run.meta, 'run_context');
verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:MissingRunContext');
end

function testHashMismatchIsRejected(testCase)
run = validTuningRun();
run.policy.controller_config_hash = string(repmat('0', 1, 64));
verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:TuningFieldConflict');
end

function testCoherentFakeHashIsRejectedByRecomputation(testCase)
run = validTuningRun();
fake = string(repmat('0', 1, 64));
run.policy.weight_set_hash = fake;
run.meta.controller_summary.weight_set_hash = fake;
run.meta.run_context.requested_weight_set_hash = fake;
run.meta.run_context.effective_weight_set_hash = fake;
verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:HashRecomputeMismatch');
end

function testPhaseWeightStatusMismatchIsRejected(testCase)
run = validTuningRun();
run.policy.weight_status = "FROZEN_AFTER_TUNING_SET";
run.meta.run_context.weight_status = "FROZEN_AFTER_TUNING_SET";
run.meta.controller_summary.weight_status = ...
    "FROZEN_AFTER_TUNING_SET";
verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:PhaseWeightStatus');
end

function testConclusionTrueIsRejected(testCase)
run = validTuningRun();
run.conclusion_allowed = true;
run.policy.conclusion_allowed = true;
run.meta.conclusion_allowed = true;
verifyError(testCase, @() pfcs_run_artifact_policy(run), ...
    'PFCS:ArtifactPolicy:ConclusionAllowed');
end

function run = validTuningRun()
fingerprint = pfcs_controller_config_fingerprint(controller_config());
run.status = "TUNING_SET";
run.dataset_role = "TUNING_SET";
run.conclusion_allowed = false;
run.study_purpose = "FIXED_MPC_WEIGHT_TUNING";
run.policy.status = run.status;
run.policy.dataset_role = run.dataset_role;
run.policy.conclusion_allowed = false;
run.policy.study_purpose = run.study_purpose;
run.policy.tuning_set_id = "TSET-UNIT";
run.policy.candidate_id = "W00";
run.policy.tuning_phase = "NOMINAL_CANDIDATE";
run.policy.weight_status = "TUNING_CANDIDATE";
run.meta.status = run.status;
run.meta.dataset_role = run.dataset_role;
run.meta.conclusion_allowed = false;
run.meta.study_purpose = run.study_purpose;
run.meta.run_context.schema_version = "PFCS_RUN_CONTEXT_V1";
run.meta.run_context.status = run.status;
run.meta.run_context.dataset_role = run.dataset_role;
run.meta.run_context.conclusion_allowed = false;
run.meta.run_context.study_purpose = run.study_purpose;
run.meta.run_context.tuning_set_id = run.policy.tuning_set_id;
run.meta.run_context.candidate_id = run.policy.candidate_id;
run.meta.run_context.phase = run.policy.tuning_phase;
run.meta.run_context.weight_status = run.policy.weight_status;
run.meta.run_context.weight_override_applied = true;
run.meta.run_context.requested_weights = ...
    fingerprint.behavior_snapshot.weight_set;
run.meta.run_context.requested_weight_set_hash = ...
    fingerprint.weight_set_hash;
run.meta.run_context.effective_weight_set_hash = ...
    fingerprint.weight_set_hash;
run.meta.run_context.effective_controller_config_hash = ...
    fingerprint.controller_config_hash;
run.meta.controller_summary.weight_status = run.policy.weight_status;
run.meta.controller_summary.behavior_snapshot = ...
    fingerprint.behavior_snapshot;
run.meta.controller_summary.weights = ...
    fingerprint.behavior_snapshot.weight_set;
names = {'controller_config_hash', 'weight_set_hash', ...
    'nonweight_config_hash', 'solver_profile_hash'};
for i = 1:numel(names)
    name = names{i};
    run.policy.(name) = fingerprint.(name);
    run.meta.controller_summary.(name) = fingerprint.(name);
end
end

function run = validDiagnosticRun()
ccfg = controller_config();
fingerprint = pfcs_controller_config_fingerprint(ccfg);
run.status = "EXPLORATORY_NOT_OFFICIAL";
run.dataset_role = "DIAGNOSTIC_ONLY";
run.conclusion_allowed = false;
run.study_purpose = "DIAGNOSTIC_ONLY";
run.policy.status = run.status;
run.policy.dataset_role = run.dataset_role;
run.policy.conclusion_allowed = false;
run.policy.study_purpose = run.study_purpose;
run.policy.tuning_set_id = "";
run.policy.candidate_id = "";
run.policy.tuning_phase = "DIAGNOSTIC";
run.policy.weight_status = string(ccfg.meta.weight_status);
run.meta.status = run.status;
run.meta.dataset_role = run.dataset_role;
run.meta.conclusion_allowed = false;
run.meta.study_purpose = run.study_purpose;
run.meta.run_context.schema_version = "PFCS_RUN_CONTEXT_V1";
run.meta.run_context.status = run.status;
run.meta.run_context.dataset_role = run.dataset_role;
run.meta.run_context.conclusion_allowed = false;
run.meta.run_context.study_purpose = run.study_purpose;
run.meta.run_context.tuning_set_id = "";
run.meta.run_context.candidate_id = "";
run.meta.run_context.phase = "DIAGNOSTIC";
run.meta.run_context.weight_status = run.policy.weight_status;
run.meta.run_context.weight_override_applied = false;
run.meta.run_context.requested_weights = struct();
run.meta.run_context.requested_weight_set_hash = "";
run.meta.run_context.effective_weight_set_hash = ...
    fingerprint.weight_set_hash;
run.meta.run_context.effective_controller_config_hash = ...
    fingerprint.controller_config_hash;
run.meta.controller_summary.weight_status = run.policy.weight_status;
run.meta.controller_summary.behavior_snapshot = ...
    fingerprint.behavior_snapshot;
run.meta.controller_summary.weights = ...
    fingerprint.behavior_snapshot.weight_set;
names = {'controller_config_hash', 'weight_set_hash', ...
    'nonweight_config_hash', 'solver_profile_hash'};
for i = 1:numel(names)
    name = names{i};
    run.policy.(name) = fingerprint.(name);
    run.meta.controller_summary.(name) = fingerprint.(name);
end
end
