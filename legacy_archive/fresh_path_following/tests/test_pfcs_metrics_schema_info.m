function tests = test_pfcs_metrics_schema_info
%TEST_PFCS_METRICS_SCHEMA_INFO Fail-closed metrics-shape tests.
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

function testLegacyV2288IsReadOnlyCompatible(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V2", false);
info = pfcs_metrics_schema_info(metrics);

verifyEqual(testCase, info.classification, "LEGACY_V2_288");
verifyEqual(testCase, info.field_count, 288);
verifyTrue(testCase, info.is_legacy_read_only);
verifyTrue(testCase, info.read_compatible);
verifyFalse(testCase, info.write_allowed);
end

function testTransitionalV2299IsReadOnlyCompatible(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V2", true);
info = pfcs_metrics_schema_info(metrics);

verifyEqual(testCase, info.classification, "TRANSITIONAL_V2_299");
verifyEqual(testCase, info.field_count, 299);
verifyTrue(testCase, info.is_transitional_read_only);
verifyTrue(testCase, info.read_compatible);
verifyFalse(testCase, info.write_allowed);
end

function testCurrentV3299IsTheOnlyWritableShape(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V3", true);
info = pfcs_metrics_schema_info(metrics);

verifyEqual(testCase, info.classification, "CURRENT_V3_299");
verifyEqual(testCase, info.field_count, 299);
verifyTrue(testCase, info.is_current);
verifyTrue(testCase, info.read_compatible);
verifyTrue(testCase, info.write_allowed);
end

function testSourceFieldContractIsExact(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V3", true);
info = pfcs_metrics_schema_info(metrics);
expected = sort([ ...
    "candidate_id"; "controller_config_hash"; "dataset_role"; ...
    "nonweight_config_hash"; "run_request"; "solver_profile_hash"; ...
    "study_purpose"; "tuning_phase"; "tuning_set_id"; ...
    "weight_set_hash"; "weight_status"]);

verifyEqual(testCase, sort(info.source_field_names), expected);
verifyEqual(testCase, info.source_field_count, 11);
end

function testPartialSourceSetFailsClosed(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V2", true);
metrics = rmfield(metrics, 'run_request');
metrics.replacement_field = 1;

verifyError(testCase, @() pfcs_metrics_schema_info(metrics), ...
    'PFCS:MetricsSchema:PartialSourceFields');
end

function testWrongLegacyFieldCountFailsClosed(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V2", false);
metrics.unexpected_field = 1;

verifyError(testCase, @() pfcs_metrics_schema_info(metrics), ...
    'PFCS:MetricsSchema:UnsupportedShape');
end

function testV3WithoutProvenanceFailsClosed(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V3", false);

verifyError(testCase, @() pfcs_metrics_schema_info(metrics), ...
    'PFCS:MetricsSchema:UnsupportedShape');
end

function testUnsupportedVersionFailsClosed(testCase)
metrics = syntheticMetrics("PFCS_METRICS_V4", true);

verifyError(testCase, @() pfcs_metrics_schema_info(metrics), ...
    'PFCS:MetricsSchema:UnsupportedShape');
end

function testMissingVersionFailsClosed(testCase)
metrics = rmfield(syntheticMetrics("PFCS_METRICS_V2", false), ...
    'schema_version');

verifyError(testCase, @() pfcs_metrics_schema_info(metrics), ...
    'PFCS:MetricsSchema:MissingVersion');
end

function metrics = syntheticMetrics(schemaVersion, includeSourceFields)
metrics.schema_version = schemaVersion;
for i = 1:287
    metrics.(sprintf('common_field_%03d', i)) = i;
end
if ~includeSourceFields
    return;
end
names = { ...
    'candidate_id', 'controller_config_hash', 'dataset_role', ...
    'nonweight_config_hash', 'run_request', 'solver_profile_hash', ...
    'study_purpose', 'tuning_phase', 'tuning_set_id', ...
    'weight_set_hash', 'weight_status'};
for i = 1:numel(names)
    metrics.(names{i}) = "source";
end
end
