classdef mheRealtimeAssessmentTest < matlab.unittest.TestCase
    properties
        Evidence
    end
    methods (TestClassSetup)
        function prepare(tc)
            root=fileparts(fileparts(mfilename('fullpath')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'tests')));
            tc.Evidence=runMheRealtimeAssessment("smoke");
            tc.assertEmpty(tc.Evidence.error);
        end
    end
    methods (Test)
        function savedEstimatesAndCommandsMatch(tc)
            s=tc.Evidence.passes{1}.summary;
            tc.verifyLessThanOrEqual(s.difference.estimate,1e-9);
            tc.verifyLessThanOrEqual(s.difference.command,1e-10);
            tc.verifyEqual(s.difference.solver_status,0,AbsTol=1e-12);
        end
        function parametersAreDirectAndTimingIncludesBothChains(tc)
            s=tc.Evidence.passes{1}.summary;
            tc.verifyLessThanOrEqual(s.direct_parameter_difference,1e-12);
            tc.verifyTrue(s.timer_covers_children);
            tc.verifyEqual(s.ticks,12);
        end
        function runtimeSourcesRemainUnchanged(tc)
            tc.verifyTrue(tc.Evidence.sources_unchanged);
            tc.verifyTrue(tc.Evidence.numerical_passed);
        end
    end
end
