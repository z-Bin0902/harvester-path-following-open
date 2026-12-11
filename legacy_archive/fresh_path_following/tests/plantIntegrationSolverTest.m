classdef plantIntegrationSolverTest < matlab.unittest.TestCase
    % Saved-data validation of unchanged physical envelopes and solver change.
    properties (TestParameter)
        scenario = {'fixed_0.80','fixed_1.25','fixed_2.00', ...
            'mhe_0.80','mhe_1.25','mhe_2.00'};
    end
    methods (Test)
        function completedPrecheckRespectsPhysicalBounds(testCase,scenario)
            r = loadRun('run_20260910_173222_293',scenario);
            testCase.verifyEqual(r.execution_status,"COMPLETED");
            testCase.verifyEqual(r.termination.simulation_final_time_s,8,AbsTol=1e-9);
            testCase.verifyEmpty(fieldnames(r.error));
            testCase.verifyFalse(r.termination.plant_invalid_observed);
            testCase.verifyFalse(r.termination.controller_fault_observed);
            testCase.verifyFalse(r.termination.reference_invalid_observed);
            testCase.verifyLessThanOrEqual(max(abs(r.logs.truth.values(:,7))),33*pi/180+1e-10);
            testCase.verifyLessThanOrEqual(max(abs(r.logs.truth.values(:,8))),16*pi/180+1e-10);
        end
        function commonPrefixAgreesWithOriginalSolver(testCase)
            old = loadRun('run_20260910_172043_421','fixed_0.80');
            fresh = loadRun('run_20260910_173222_293','fixed_0.80');
            errors = comparePrefix(old,fresh);
            testCase.verifyLessThan(max(errors(1:2)),2e-3);
            testCase.verifyLessThan(max(errors([3 7])),2e-4);
        end
    end
end

function r = loadRun(directory,scenario)
root = fileparts(fileparts(mfilename('fullpath')));
d = load(fullfile(root,'results','prediction_integration_precheck', ...
    directory,[scenario '.mat']),'run');
r = d.run;
end

function errors = comparePrefix(old,fresh)
time = (0:0.01:2.2).';
[t1,ia] = unique(old.logs.truth.t,'last');
[t2,ib] = unique(fresh.logs.truth.t,'last');
y1 = interp1(t1,old.logs.truth.values(ia,1:8),time);
y2 = interp1(t2,fresh.logs.truth.values(ib,1:8),time);
errors = max(abs(y1-y2),[],1);
end
