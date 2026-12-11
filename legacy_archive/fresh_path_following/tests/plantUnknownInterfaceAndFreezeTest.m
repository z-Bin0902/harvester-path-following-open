classdef plantUnknownInterfaceAndFreezeTest < matlab.unittest.TestCase
    %PLANTUNKNOWNINTERFACEANDFREEZETEST PU boundary and freeze-candidate tests.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function testSchemaMatchesPublicSemantics(testCase)
            schema = plant_unknown_public_interface_schema();

            testCase.verifyEqual(schema.inputs.names, ...
                ["delta_cmd"; "vx_ref"; "ext_force_b"; ...
                 "ext_moment_b"; "wind_xyz"]);
            testCase.verifyEqual(schema.inputs.widths, [1; 1; 3; 3; 3]);
            testCase.verifyEqual(schema.outputs.widths, ...
                [3; 3; 3; 3; 1; 1; 1; 4; 4; 4; 4; 1]);
            testCase.verifyEqual(schema.truth43.width, 43);
            testCase.verifyEqual(schema.wheels.vdb_to_truth43, [2; 1; 4; 3]);
            testCase.verifyEqual(schema.frames.sae_to_g01, ...
                diag([1, -1, -1]));
            testCase.verifyEqual(schema.frames.top_level_state_reference, ...
                "BODY_CG");
            testCase.verifyEqual(schema.truth43.state_reference_point, ...
                "TOTAL_VEHICLE_CG");
            testCase.verifyFalse(schema.closed_loop_authorized);
        end

        function testAdapterMapsWheelOrderAndSensorFields(testCase)
            PU = plant_unknown_params();
            load = plant_unknown_load_schedule(0, PU);
            sample = representativeSample();

            [truth43, puOnly] = plant_unknown_vdb_truth_adapter( ...
                sample, load, PU);

            body = plant_unknown_body_mass_properties(load, PU);
            rho = [load.cg_from_rear_m - body.cg_from_rear_m; 0; ...
                load.cg_height_m - body.cg_height_m];
            testCase.verifyGreaterThan(abs(rho(3)), 1e-12);
            rotation = independentEulerZyxDcm(sample.euler);
            expectedPosition = sample.xe + rotation * rho;
            expectedVelocity = sample.vb + cross(sample.pqr, rho);
            aBody = [sample.ax; sample.ay; 0];
            expectedAcceleration = aBody + ...
                cross(sample.angular_acceleration_body_rad_s2, rho) + ...
                cross(sample.pqr, cross(sample.pqr, rho));
            testCase.verifyEqual(truth43(1:8), ...
                [expectedPosition(1:2); 0.3; expectedVelocity(1:2); ...
                0.6; 0.07; 0.08], AbsTol=1e-12);
            testCase.verifyEqual(truth43(9:12), [20; 10; 40; 30], ...
                AbsTol=1e-12);
            testCase.verifyEqual(truth43(17:20), [200; 100; 400; 300], ...
                AbsTol=1e-12);
            testCase.verifyEqual(truth43(21:24), [2; 1; 4; 3], ...
                AbsTol=1e-12);
            testCase.verifyEqual(truth43(25:28), [6; 5; 8; 7], ...
                AbsTol=1e-12);
            testCase.verifyEqual(truth43(29:31), ...
                [expectedAcceleration(1:2); 1], ...
                AbsTol=1e-12);
            testCase.verifyEqual(truth43(40), load.cg_from_rear_m, ...
                AbsTol=1e-12);
            testCase.verifyTrue(all(isfinite(truth43( ...
                plant_unknown_public_interface_schema().truth43. ...
                sensor_read_indices))));
            testCase.verifyTrue(all(isnan(truth43([13:16, 32:35, 37]))));
            testCase.verifyTrue(puOnly.truth_only);
            testCase.verifyFalse(puOnly.controller_visible);
            testCase.verifyEqual(puOnly.total_cg_offset_body_g01_m, ...
                rho, AbsTol=1e-12);
        end

        function testAdapterRejectsMissingAcceleration(testCase)
            PU = plant_unknown_params();
            load = plant_unknown_load_schedule(0, PU);
            sample = rmfield(representativeSample(), 'ax');

            testCase.verifyError(@() plant_unknown_vdb_truth_adapter( ...
                sample, load, PU), ...
                'PFCS:PlantUnknownTruthAdapter:SampleField');
        end

        function testIsolationAuditPassesAndKeepsPuClosed(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));

            report = plant_unknown_isolation_audit(root);

            testCase.verifyTrue(report.pass);
            testCase.verifyEqual(report.schema_version, ...
                "PFCS_PLANT_UNKNOWN_ISOLATION_AUDIT_V3");
            testCase.verifyEqual(report.scope, ...
                "STRUCTURAL_DEPENDENCY_AND_MODEL_WIRING_ONLY");
            testCase.verifyEqual(report.checks_passed, report.checks_total);
            testCase.verifyEqual(report.g12a_status, "NOT_STARTED");
            testCase.verifyFalse(report.closed_loop_authorized);
            testCase.verifyFalse( ...
                report.signal_level_closed_loop_truth_isolation_proven);
            testCase.verifyTrue(report.known_runner.known_plant_function_locked);
            testCase.verifyFalse(report.known_runner.closed_loop_adapter_present);
            testCase.verifyTrue(report.model_interface.saved_widths_match);
            testCase.verifyTrue(report.model_interface.compiled_widths_match);
            testCase.verifyTrue( ...
                report.model_interface.recursive_metadata_clean);
            testCase.verifyTrue( ...
                report.model_interface.wheel_order_wiring_ok);
            testCase.verifyTrue( ...
                report.model_interface.body_matrix_wiring_ok);
            testCase.verifyTrue( ...
                report.model_interface.normal_force_sign_wiring_ok);
            testCase.verifyTrue( ...
                report.model_interface.frame_transform_wiring_ok);
            testCase.verifyTrue( ...
                report.model_interface.ackermann_equations_ok);
            testCase.verifyTrue( ...
                report.model_interface.speed_antiwindup_wiring_ok);
            testCase.verifyTrue( ...
                report.model_interface.body_geometry_first_moment_ok);
        end

        function testFreezeManifestIsCandidateOnly(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));

            manifest = plant_unknown_freeze_manifest(root);
            verified = plant_unknown_freeze_manifest(root, manifest);

            hashes = string({manifest.files.sha256}).';
            paths = string({manifest.files.relative_path}).';
            testCase.verifyEqual(manifest.schema_version, ...
                "PFCS_PLANT_UNKNOWN_FREEZE_CANDIDATE_V3");
            testCase.verifyEqual(manifest.lifecycle_state, ...
                "CANDIDATE_NOT_FROZEN");
            testCase.verifyFalse(manifest.formal_freeze_authorized);
            testCase.verifyGreaterThan(manifest.file_count, 20);
            testCase.verifyTrue(all(strlength(hashes) == 64));
            testCase.verifyTrue(any(paths == ...
                "models/PlantUnknownVDB14DOF.slx"));
            testCase.verifyTrue(any(paths == ...
                "src/plant_unknown_openloop_acceptance_config.m"));
            testCase.verifyTrue(any(paths == ...
                "src/plant_unknown_openloop_acceptance_checks.m"));
            testCase.verifyTrue(any(paths == ...
                "src/plant_unknown_openloop_acceptance_fingerprint.m"));
            testCase.verifyTrue(any(paths == ...
                "src/plant_unknown_causal_truth_sample.m"));
            testCase.verifyTrue(any(paths == ...
                "run_plant_unknown_openloop_acceptance.m"));
            testCase.verifyTrue(any(paths == ...
                "tests/plantUnknownOpenloopAcceptanceTest.m"));
            testCase.verifyEqual(strlength(manifest.content_tree_sha256), 64);
            testCase.verifyFalse(manifest.verification.performed);
            testCase.verifyTrue(verified.verification.performed);
            testCase.verifyTrue( ...
                verified.verification.baseline_integrity_valid);
            testCase.verifyEqual(verified.verification.status, "MATCH");
            testCase.verifyTrue(verified.verification.matches);
            testCase.verifyEmpty(verified.verification.added_paths);
            testCase.verifyEmpty(verified.verification.removed_paths);
            testCase.verifyEmpty(verified.verification.changed_paths);
        end

        function testFreezeManifestRejectsTamperedBaseline(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            baseline = plant_unknown_freeze_manifest(root);
            baseline.files(1).bytes = baseline.files(1).bytes + 1;

            verified = plant_unknown_freeze_manifest(root, baseline);

            testCase.verifyTrue(verified.verification.performed);
            testCase.verifyFalse( ...
                verified.verification.baseline_integrity_valid);
            testCase.verifyFalse(verified.verification.matches);
            testCase.verifyEqual(verified.verification.status, ...
                "INVALID_BASELINE");
            testCase.verifyNotEmpty(verified.verification.error);
        end
    end
end

function sample = representativeSample()
sample.xe = [1; 2; 3];
sample.euler = [0.1; 0.2; 0.3];
sample.vb = [4; 5; 0];
sample.pqr = [0.4; 0.5; 0.6];
sample.delta_virtual = 0.07;
sample.delta_dot = 0.08;
sample.omega_wheels = [10; 20; 30; 40];
sample.fx_wheels = [1; 2; 3; 4];
sample.fy_wheels = [5; 6; 7; 8];
sample.fz_wheels = [100; 200; 300; 400];
sample.ax = 0.9;
sample.ay = 1.0;
sample.angular_acceleration_body_rad_s2 = [0.01; 0.02; 0.03];
PU = plant_unknown_params();
load = plant_unknown_load_schedule(0, PU);
body = plant_unknown_body_mass_properties(load, PU);
sample.state_reference_point = "BODY_CG";
sample.state_reference_x_from_rear_m = body.cg_from_rear_m;
sample.state_reference_height_m = body.cg_height_m;
sample.valid = true;
sample.delta_rl = 0.11;
sample.delta_rr = 0.12;
sample.axl_trq_front = 25;
end

function rotation = independentEulerZyxDcm(euler)
phi = euler(1);
theta = euler(2);
psi = euler(3);
rotation = [cos(psi), -sin(psi), 0; ...
    sin(psi), cos(psi), 0; 0, 0, 1] * ...
    [cos(theta), 0, sin(theta); 0, 1, 0; ...
    -sin(theta), 0, cos(theta)] * ...
    [1, 0, 0; 0, cos(phi), -sin(phi); ...
    0, sin(phi), cos(phi)];
end
