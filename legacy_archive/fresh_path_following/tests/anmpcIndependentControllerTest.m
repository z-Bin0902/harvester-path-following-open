classdef anmpcIndependentControllerTest < matlab.unittest.TestCase
    %ANMPCINDEPENDENTCONTROLLERTEST Independent stack and parameter policy.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function dependencyClosureContainsNoFixedController(testCase)
            srcDir = fullfile(fileparts(fileparts(mfilename('fullpath'))), ...
                'src');
            forbidden = forbiddenRuntimeDependencies(srcDir);

            testCase.verifyEmpty(forbidden, strjoin(forbidden, newline));
        end

        function nominalConfigurationIsNumericallyEquivalent(testCase)
            fixedConfig = controller_config();
            adaptiveConfig = anmpc_config();
            fixedNominal = fixed_baseline_nominal_model();
            adaptiveNominal = anmpc_nominal_model();

            testCase.verifyEqual(numericalConfig(fixedConfig), ...
                numericalConfig(adaptiveConfig));
            testCase.verifyEqual(adaptiveNominal.modelGain, ...
                fixedNominal.modelGain, AbsTol=0);
            testCase.verifyEqual(adaptiveNominal.lc, fixedNominal.lc, ...
                AbsTol=0);
            testCase.verifyEqual(adaptiveNominal.steerWn, ...
                fixedNominal.steerWn, AbsTol=0);
            testCase.verifyEqual(adaptiveNominal.steerZeta, ...
                fixedNominal.steerZeta, AbsTol=0);
        end

        function plantT0SnapshotsMatchWithoutSharedImplementation(testCase)
            PFCS = init_pfcs18_params();
            PFCS.plant.Calpha0 = 1.10*PFCS.plant.Calpha0;
            [fixedNominal, fixedAudit] = ...
                fixed_mpc_initial_parameter_snapshot(PFCS);
            [adaptiveNominal, adaptiveAudit] = anmpc_nominal_model(PFCS);

            testCase.verifyEqual(adaptiveNominal.modelGain, ...
                fixedNominal.modelGain, AbsTol=0);
            testCase.verifyEqual(adaptiveAudit.parameter_snapshot, ...
                fixedAudit.parameter_snapshot);
            testCase.verifyEqual(adaptiveAudit.sha256, fixedAudit.sha256);
            testCase.verifyEqual(adaptiveAudit.policy, ...
                "COPY_PLANT_T0_THEN_MHE_UPDATE");
            testCase.verifyFalse( ...
                adaptiveAudit.runtime_plant_parameter_reads_allowed);
            testCase.verifyFalse(adaptiveAudit.runtime_truth_reads_allowed);
            testCase.verifyTrue( ...
                adaptiveAudit.runtime_parameter_updates_allowed);
            testCase.verifyEqual( ...
                adaptiveAudit.runtime_parameter_update_source, ...
                "MHE_OUTPUT_ONLY");
        end

        function nominalCoreTickMatchesFixedCore(testCase)
            fixedConfig = controller_config();
            adaptiveConfig = anmpc_config();
            fixedNominal = fixed_baseline_nominal_model();
            adaptiveNominal = anmpc_nominal_model();
            feedback = feedbackFixture(fixedConfig);
            controller_terminal_weight("reset");
            anmpc_terminal_weight("reset");

            [uFixed, outFixed, memFixed] = controller_core_step( ...
                feedback, fixedNominal.modelGain, [], fixedNominal, ...
                fixedConfig);
            [uAdaptive, outAdaptive, memAdaptive] = anmpc_core_step( ...
                feedback, adaptiveNominal.modelGain, [], adaptiveNominal, ...
                adaptiveConfig);

            testCase.verifyEqual(uAdaptive, uFixed, AbsTol=1e-12);
            testCase.verifyEqual(outAdaptive.status, outFixed.status);
            testCase.verifyEqual(outAdaptive.exitflag, outFixed.exitflag);
            testCase.verifyEqual(outAdaptive.cost, outFixed.cost, ...
                AbsTol=1e-8);
            testCase.verifyEqual(memAdaptive.plan, memFixed.plan, ...
                AbsTol=1e-12);
            testCase.verifyEqual(memAdaptive.z0, memFixed.z0, ...
                AbsTol=1e-10);
        end

        function finiteMheParametersEnterPredictionModelDirectly(testCase)
            mcfg = mhe_config();
            nominal = anmpc_nominal_model();
            config = anmpc_config();
            candidate = mcfg.theta0 + ...
                abs(mcfg.theta0).*[0.20; -0.10; 0.15; -0.05];
            estimate = estimateVector(mcfg, true, candidate, "M4");

            [applied, nextTheta, hasEstimate, info] = ...
                anmpc_parameter_input(estimate, mcfg, nominal.modelGain, ...
                false, nominal.modelGain);
            [Anominal, ~, wNominal] = anmpc_linearize( ...
                [0.1; 0.05; 0.2; -0.1; 0.08], 0.1, 0.04, ...
                nominal.modelGain, 1.25, nominal, config);
            [Aupdated, ~, wUpdated] = anmpc_linearize( ...
                [0.1; 0.05; 0.2; -0.1; 0.08], 0.1, 0.04, ...
                applied, 1.25, nominal, config);

            testCase.verifyEqual(applied, candidate, AbsTol=0);
            testCase.verifyEqual(nextTheta, candidate, AbsTol=0);
            testCase.verifyTrue(hasEstimate);
            testCase.verifyEqual(info.source, "CURRENT_MHE");
            testCase.verifyGreaterThan(norm(Aupdated-Anominal, 'fro'), 1e-6);
            testCase.verifyGreaterThan(norm(wUpdated-wNominal), 1e-8);
        end

        function invalidCurrentEstimateHoldsLastFiniteEstimate(testCase)
            mcfg = mhe_config();
            nominal = anmpc_nominal_model();
            previous = mcfg.theta0 + ...
                abs(mcfg.theta0).*[0.10; 0.05; -0.10; -0.05];
            invalid = estimateVector(mcfg, false, nan(4, 1), "M4");

            [applied, nextTheta, hasEstimate, info] = ...
                anmpc_parameter_input(invalid, mcfg, previous, true, ...
                nominal.modelGain);

            testCase.verifyEqual(applied, previous, AbsTol=0);
            testCase.verifyEqual(nextTheta, previous, AbsTol=0);
            testCase.verifyTrue(hasEstimate);
            testCase.verifyEqual(info.source, "LAST_FINITE_MHE");
        end

        function noEstimateYetUsesIndependentNominal(testCase)
            mcfg = mhe_config();
            nominal = anmpc_nominal_model();
            invalid = estimateVector(mcfg, false, nan(4, 1), "M4");

            [applied, nextTheta, hasEstimate, info] = ...
                anmpc_parameter_input(invalid, mcfg, nominal.modelGain, ...
                false, nominal.modelGain);

            testCase.verifyEqual(applied, nominal.modelGain, AbsTol=0);
            testCase.verifyEqual(nextTheta, nominal.modelGain, AbsTol=0);
            testCase.verifyFalse(hasEstimate);
            testCase.verifyEqual(info.source, "NOMINAL_THETA0");
        end

        function mheAcceptanceBoundsDoNotRequireEqualInitialSnapshot(testCase)
            mcfg = mhe_config();
            PFCS = init_pfcs18_params();
            PFCS.plant.Calpha0 = 1.10*PFCS.plant.Calpha0;
            nominal = anmpc_nominal_model(PFCS);
            estimate = estimateVector(mcfg, true, mcfg.theta0, "M4");

            [applied, ~, hasEstimate, info] = ...
                anmpc_parameter_input(estimate, mcfg, nominal.modelGain, ...
                false, nominal.modelGain);

            testCase.verifyNotEqual(nominal.modelGain, mcfg.theta0);
            testCase.verifyEqual(applied, mcfg.theta0, AbsTol=0);
            testCase.verifyTrue(hasEstimate);
            testCase.verifyEqual(info.anmpcInitialTheta, ...
                nominal.modelGain, AbsTol=0);
            testCase.verifyEqual(info.mheReferenceTheta, ...
                mcfg.theta0, AbsTol=0);
        end

        function scenarioHarnessWiresMheEstimateIntoAnmpc(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            source = fileread(fullfile(root, 'src', ...
                'fixed_mpc_scenario_runner.m'));

            testCase.verifySubstring(source, ...
                "'FunctionName', 'anmpc_sfun'");
            testCase.verifySubstring(source, ...
                "add_line(controller, 'MHE/1', 'MPC/2'");
            testCase.verifySubstring(source, ...
                "add_block( ...");
        end
    end
end

function forbidden = forbiddenRuntimeDependencies(srcDir)
entries = { ...
    'anmpc_sfun.m', 'anmpc_config.m', 'anmpc_nominal_model.m', ...
    'anmpc_core_step.m', 'anmpc_preprocess.m', 'anmpc_nl_dynamics.m', ...
    'anmpc_linearize.m', 'anmpc_discretize.m', 'anmpc_qp.m', ...
    'anmpc_warm_start.m', 'anmpc_terminal_weight.m', ...
    'anmpc_qp_snapshot_log.m', 'anmpc_parameter_input.m'};
closure = strings(0, 1);
for k = 1:numel(entries)
    files = matlab.codetools.requiredFilesAndProducts( ...
        fullfile(srcDir, entries{k}));
    closure = [closure; string(files(:))]; %#ok<AGROW>
end
closure = unique(closure);
[~, names] = cellfun(@fileparts, cellstr(closure), ...
    'UniformOutput', false);
names = string(names);
forbidden = closure(startsWith(names, "controller_") | ...
    startsWith(names, "fixed_mpc_"));
end

function selected = numericalConfig(config)
fields = {'Ts','Np','Nc','moveBlocks','uMax','rateMax','deltaSoftMax', ...
    'eySoftMax','kappaSwitch','lookaheadTime','qEy','qEpsi','qVy','qR', ...
    'qDelta','qDeltaDot','rDu','rTerminalInput','slackWeight', ...
    'solver','solverAlgorithm','solverMaxIterations', ...
    'solverOptimalityTolerance','solverConstraintTolerance', ...
    'warmStartRuleId','coldStartRuleId','iterationLimitPolicyId', ...
    'fallbackRuleId','failMax','vxFloor','rtiSubsteps', ...
    'terminalSpeedQuantum','budgetSeconds','runtimeProfileId', ...
    'latencyCompEnabled'};
selected = struct();
for k = 1:numel(fields)
    selected.(fields{k}) = config.(fields{k});
end
selected.solverOptions = struct( ...
    'Algorithm', string(config.solverOptions.Algorithm), ...
    'MaxIterations', config.solverOptions.MaxIterations, ...
    'OptimalityTolerance', config.solverOptions.OptimalityTolerance, ...
    'ConstraintTolerance', config.solverOptions.ConstraintTolerance, ...
    'StepTolerance', config.solverOptions.StepTolerance, ...
    'ObjectiveLimit', config.solverOptions.ObjectiveLimit);
end

function feedback = feedbackFixture(config)
feedback.e_y = 0.12;
feedback.e_psi = 0.03;
feedback.vy = 0.05;
feedback.r = -0.02;
feedback.delta = 0.04;
feedback.deltaDot = 0.01;
feedback.vx = 1.25;
feedback.kappaPrev = zeros(1, config.Np+1);
feedback.enable = true;
end

function vector = estimateVector(mcfg, valid, theta, mode)
schema = mhe_output_schema("schema", mcfg.stateCount);
vector = nan(schema.estimateWidth, 1);
vector(schema.estimate.schemaCode) = schema.schema_code;
vector(schema.estimate.valid) = double(valid);
vector(schema.estimate.xHat) = zeros(mcfg.stateCount, 1);
vector(schema.estimate.theta) = theta(:);
vector(schema.estimate.publishedMode) = ...
    mhe_output_schema("mode_code", mode);
end
