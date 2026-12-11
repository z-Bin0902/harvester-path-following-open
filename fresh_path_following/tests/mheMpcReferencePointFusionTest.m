classdef mheMpcReferencePointFusionTest < matlab.unittest.TestCase
    %MHEMPCREFERENCEPOINTFUSIONTEST MHE structural-to-control-point mapping.

    methods (TestClassSetup)
        function addSourcePath(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function canonicalStructuralPointMapsToDeclaredControlPoint(testCase)
            sensor = enabledSensor();
            estimate = validEstimate([1.4; 0; 0; 1.25; -0.1; 0.02]);
            geometry = struct('mheReferenceX', 1.4, 'mheReferenceY', 0.0, ...
                'controlPointX', 4.0, 'controlPointY', 0.0);

            [fused, source] = mhe_mpc_measurement_fusion( ...
                sensor, estimate, 6, geometry);

            testCase.verifyEqual(fused(2:7), ...
                [4.0; 0.0; 0.0; 1.25; -0.1; 0.02], AbsTol=1e-12);
            testCase.verifyEqual(source, "MHE");
        end

        function arbitraryRigidOffsetRotatesWithHeading(testCase)
            sensor = enabledSensor();
            estimate = validEstimate([10; 5; pi / 2; 1.0; 0.2; -0.1]);
            geometry = struct('mheReferenceX', 1.4, 'mheReferenceY', 0.2, ...
                'controlPointX', 4.0, 'controlPointY', -0.1);

            fused = mhe_mpc_measurement_fusion(sensor, estimate, 6, geometry);

            testCase.verifyEqual(fused(2:3), [10.3; 7.6], AbsTol=1e-12);
            testCase.verifyEqual(fused(4:7), estimate(5:8), AbsTol=0);
        end

        function invalidEstimateLeavesSensorVectorBitExact(testCase)
            sensor = enabledSensor();
            estimate = validEstimate(zeros(6, 1));
            estimate(2) = 0;
            estimate(3:8) = nan;

            [fused, source] = mhe_mpc_measurement_fusion(sensor, estimate, 6);

            testCase.verifyEqual(fused, sensor, AbsTol=0);
            testCase.verifyEqual(source, "SENSOR");
        end

        function invalidGeometryFailsClosedForValidEstimate(testCase)
            sensor = enabledSensor();
            estimate = validEstimate(zeros(6, 1));
            geometry = struct('mheReferenceX', 1.4, 'mheReferenceY', 0.0, ...
                'controlPointX', nan, 'controlPointY', 0.0);

            testCase.verifyError(@() mhe_mpc_measurement_fusion( ...
                sensor, estimate, 6, geometry), 'PFCS:MheMpcFusion:Geometry');
        end
    end
end

function sensor = enabledSensor()
sensor = zeros(12, 1);
sensor(1) = 1;
end

function estimate = validEstimate(xHat)
schema = mhe_output_schema("schema", 6);
estimate = nan(schema.estimateWidth, 1);
estimate(schema.estimate.schemaCode) = schema.schema_code;
estimate(schema.estimate.valid) = 1;
estimate(schema.estimate.xHat) = xHat;
estimate(schema.estimate.theta) = 0;
estimate(schema.estimate.publishedMode) = 0;
end
