classdef fixedMpcInitialParameterSnapshotTest < matlab.unittest.TestCase
    %FIXEDMPCINITIALPARAMETERSNAPSHOTTEST Plant-t0 copy and runtime freeze.

    methods (TestClassSetup)
        function addProjectPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function snapshotMatchesInitialPlantMassAndGeometry(testCase)
            PFCS = initializedPlantFixture("full", 1.10);
            expected = expectedPhysicalModel(PFCS);

            nominal = fixed_mpc_initial_parameter_snapshot(PFCS);

            testCase.verifyEqual(nominal.m, expected.m, AbsTol=1e-12);
            testCase.verifyEqual(nominal.Iz, expected.Iz, AbsTol=1e-9);
            testCase.verifyEqual(nominal.lf, expected.lf, AbsTol=1e-12);
            testCase.verifyEqual(nominal.lr, expected.lr, AbsTol=1e-12);
            testCase.verifyEqual(nominal.lc, expected.lc, AbsTol=1e-12);
        end

        function snapshotMatchesInitialPlantCorneringStiffness(testCase)
            PFCS = initializedPlantFixture("full", 1.10);
            expected = expectedPhysicalModel(PFCS);

            nominal = fixed_mpc_initial_parameter_snapshot(PFCS);

            testCase.verifyEqual(nominal.Cf, expected.Cf, AbsTol=1e-9);
            testCase.verifyEqual(nominal.Cr, expected.Cr, AbsTol=1e-9);
            testCase.verifyEqual(nominal.modelGain, expected.modelGain, ...
                AbsTol=1e-12);
        end

        function scenarioStiffnessScaleChangesInitialSnapshot(testCase)
            nominalPFCS = initializedPlantFixture("empty", 1.00);
            changedPFCS = initializedPlantFixture("empty", 1.10);
            nominal = fixed_mpc_initial_parameter_snapshot(nominalPFCS);

            changed = fixed_mpc_initial_parameter_snapshot(changedPFCS);

            testCase.verifyEqual(changed.Cf, 1.10*nominal.Cf, ...
                AbsTol=1e-9);
            testCase.verifyEqual(changed.Cr, 1.10*nominal.Cr, ...
                AbsTol=1e-9);
            testCase.verifyNotEqual(changed.initial_parameter_snapshot_sha256, ...
                nominal.initial_parameter_snapshot_sha256);
        end

        function snapshotIsDetachedFromLaterPlantMutation(testCase)
            PFCS = initializedPlantFixture("full", 1.10);
            [nominal, audit] = fixed_mpc_initial_parameter_snapshot(PFCS);
            frozenNominal = nominal;
            frozenAudit = audit;

            PFCS.plant.Calpha0 = 0.5*PFCS.plant.Calpha0;
            PFCS.plant.massModel.payload = 0;

            testCase.verifyEqual(nominal, frozenNominal);
            testCase.verifyEqual(audit, frozenAudit);
        end

        function policyForbidsRuntimePlantTruthAndParameterUpdates(testCase)
            PFCS = initializedPlantFixture("empty", 1.00);

            [nominal, audit] = fixed_mpc_initial_parameter_snapshot(PFCS);

            testCase.verifyEqual(audit.policy, ...
                "COPY_PLANT_T0_THEN_FREEZE");
            testCase.verifyFalse(audit.runtime_plant_parameter_reads_allowed);
            testCase.verifyFalse(audit.runtime_truth_reads_allowed);
            testCase.verifyFalse(audit.runtime_parameter_updates_allowed);
            testCase.verifyFalse(nominal.runtime_plant_parameter_reads_allowed);
            testCase.verifyFalse(nominal.runtime_truth_reads_allowed);
            testCase.verifyFalse(nominal.runtime_parameter_updates_allowed);
        end

        function fixedRuntimeDependencyClosureContainsNoPlantTruth(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            forbidden = fixedRuntimeForbiddenDependencies( ...
                fullfile(root, 'src'));

            testCase.verifyEmpty(forbidden, strjoin(forbidden, newline));
        end

        function controllerReceivesOneNontunableSnapshot(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            source = fileread(fullfile(root, 'src', 'controller_sfun.m'));

            testCase.verifySubstring(source, 'block.NumInputPorts = 1;');
            testCase.verifySubstring(source, 'block.NumDialogPrms = 5;');
            testCase.verifySubstring(source, ...
                "block.DialogPrmsTunable = repmat({'Nontunable'}, 1, 5);");
            testCase.verifySubstring(source, ...
                'nom = block.DialogPrm(5).Data;');
        end

        function implicitDefaultInputFailsClosed(testCase)
            testCase.verifyError( ...
                @() fixed_mpc_initial_parameter_snapshot(), ...
                'PFCS:FixedMpcInitialSnapshot:Input');
        end
    end
end

function PFCS = initializedPlantFixture(loadId, stiffnessScale)
PFCS = init_pfcs18_params();
if loadId == "full"
    payload = max(PFCS.plant.massModel.payload(:));
else
    payload = min(PFCS.plant.massModel.payload(:));
end
PFCS.plant.massModel.time = 0;
PFCS.plant.massModel.payload = payload;
PFCS.plant.Calpha0 = stiffnessScale*expandFour(PFCS.plant.Calpha0);
props = pfcs_mass_properties(PFCS.plant.massModel, 0);
PFCS.plant.m = props.m;
PFCS.plant.Iz = props.Iz;
PFCS.plant.lf = props.lf;
PFCS.plant.lr = props.lr;
end

function expected = expectedPhysicalModel(PFCS)
p = PFCS.plant;
props = pfcs_mass_properties(p.massModel, 0);
frontLoad = props.m*p.g*props.lr/(props.lf+props.lr)/2;
rearLoad = props.m*p.g*props.lf/(props.lf+props.lr)/2;
frontWheel = p.Calpha0(1)*(frontLoad/p.Fz0(1))^p.loadExponent;
rearWheel = p.Calpha0(3)*(rearLoad/p.Fz0(3))^p.loadExponent;
refCfg = reference_config();
expected = struct( ...
    'm', props.m, 'Iz', props.Iz, 'lf', props.lf, 'lr', props.lr, ...
    'Cf', 2*frontWheel, 'Cr', 2*rearWheel, ...
    'lc', refCfg.controlPointX-props.lr);
expected.modelGain = [expected.Cf/expected.m; expected.Cr/expected.m; ...
    expected.lf*expected.Cf/expected.Iz; ...
    expected.lr*expected.Cr/expected.Iz];
end

function forbidden = fixedRuntimeForbiddenDependencies(srcDir)
entries = {'controller_sfun.m', 'controller_core_step.m', ...
    'controller_preprocess.m', 'controller_linearize.m', ...
    'controller_nl_dynamics.m', 'controller_qp.m', ...
    'controller_warm_start.m', 'controller_terminal_weight.m'};
closure = strings(0, 1);
for entryIndex = 1:numel(entries)
    files = matlab.codetools.requiredFilesAndProducts( ...
        fullfile(srcDir, entries{entryIndex}));
    closure = [closure; string(files(:))]; %#ok<AGROW>
end
closure = unique(closure);
[~, names] = cellfun(@fileparts, cellstr(closure), ...
    'UniformOutput', false);
names = lower(string(names));
forbidden = closure(startsWith(names, "plant_") | ...
    contains(names, "truth") | names == "pfcs_mass_properties" | ...
    names == "fixed_baseline_nominal_model" | ...
    names == "fixed_mpc_initial_parameter_snapshot");
end

function values = expandFour(raw)
if isscalar(raw)
    values = repmat(double(raw), 4, 1);
else
    values = double(raw(:));
end
end
