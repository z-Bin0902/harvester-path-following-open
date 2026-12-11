classdef mheMpcMeasurementFusionTest < matlab.unittest.TestCase
    %MHEMPCMEASUREMENTFUSIONTEST Public state hand-off tests for MHE-MPC.

    methods (TestClassSetup)
        function addSourcePath(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
        end
    end

    methods (Test)
        function validEstimateSuppliesMpcState(testCase)
            sensor = (1:12).';
            sensor(1) = 1;
            estimate = validEstimate([10; 20; 0.3; 1.4; -0.2; 0.1]);
            [fused, source] = mhe_mpc_measurement_fusion(sensor, estimate, 6);
            refCfg = reference_config();
            scfg = sensor_config("SENS-NOISY-SYNC");
            offset = refCfg.controlPointX - scfg.xRef;
            expected = [10 + offset * cos(0.3); ...
                20 + offset * sin(0.3); 0.3; 1.4; -0.2; 0.1];
            testCase.verifyEqual(fused(2:7), expected, AbsTol=1e-12);
            testCase.verifyEqual(fused([1, 8:12]), sensor([1, 8:12]), AbsTol=0);
            testCase.verifyEqual(source, "MHE");
        end

        function invalidEstimateKeepsSynchronisedSensor(testCase)
            sensor = (1:12).';
            sensor(1) = 1;
            estimate = validEstimate(zeros(6, 1));
            estimate(2) = 0;
            estimate(3:8) = nan;
            [fused, source] = mhe_mpc_measurement_fusion(sensor, estimate, 6);
            testCase.verifyEqual(fused, sensor, AbsTol=0);
            testCase.verifyEqual(source, "SENSOR");
        end

        function unknownSchemaFailsClosed(testCase)
            sensor = (1:12).';
            estimate = validEstimate(zeros(6, 1));
            estimate(1) = 99;
            testCase.verifyError(@() mhe_mpc_measurement_fusion( ...
                sensor, estimate, 6), 'PFCS:MheMpcFusion:SchemaCode');
        end
    end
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
