classdef referenceCompoundOmegaPathTest < matlab.unittest.TestCase
    %REFERENCECOMPOUNDOMEGAPATHTEST Three-metre smooth double-omega path.

    properties (SetAccess = private)
        Path
        Config
    end

    methods (TestClassSetup)
        function buildApprovedPath(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root, 'src')));
            testCase.Config = reference_config();
            testCase.Path = reference_path_library("compound_omega", ...
                struct('length', 60, 'rowSpacing', 3, 'radius', 5.2));
        end
    end

    methods (Test)
        function geometryUsesThreeSixtyMetreRowsAtThreeMetres(testCase)
            path = testCase.Path;
            turnLength = path.omega.turn_length_m;
            stations = [30, 60+turnLength+30, ...
                120+2*turnLength+30];
            poses = evaluateStations(path, stations);

            testCase.verifyEqual(path.omega.line_length_m, 60, AbsTol=0);
            testCase.verifyEqual(path.omega.row_spacing_m, 3, AbsTol=0);
            testCase.verifyEqual(poses(:, 1), [30; 30; 30], ...
                AbsTol=2e-5);
            testCase.verifyEqual(poses(:, 2), [0; 3; 6], ...
                AbsTol=2e-5);
            wrappedHeading = wrapToPiLocal(poses(:, 3));
            testCase.verifyEqual(wrappedHeading([1, 3]), [0; 0], ...
                AbsTol=2e-8);
            testCase.verifyEqual(abs(wrappedHeading(2)), pi, ...
                AbsTol=2e-8);
        end

        function endpointsAndForwardTopologyMatchApprovedSketch(testCase)
            path = testCase.Path;

            testCase.verifyEqual(path.startPose, [0, 0, 0], AbsTol=0);
            testCase.verifyEqual(path.endPose(1:2), [60, 6], ...
                AbsTol=2e-5);
            testCase.verifyEqual(wrapToPiLocal(path.endPose(3)), 0, ...
                AbsTol=2e-8);
            testCase.verifyTrue(path.omega.forward_only);
            testCase.verifyFalse(polylineHasSelfIntersection(path));
        end

        function pathIsPositionHeadingAndCurvatureContinuous(testCase)
            report = reference_path_validate(testCase.Path, testCase.Config);

            testCase.verifyTrue(report.pass);
            testCase.verifyTrue(report.curvatureContinuous);
            testCase.verifyLessThanOrEqual(report.maxJoinKappaResidual, ...
                testCase.Config.tolJoinKappa);
            testCase.verifyLessThanOrEqual( ...
                max(abs(testCase.Path.samples.kappa)), ...
                1/5.2 + testCase.Config.tolKappaDomain);
        end

        function omegaTurnsAreMirrored(testCase)
            path = testCase.Path;
            turnLength = path.omega.turn_length_m;
            first = evaluateStations(path, 60 + linspace(0, turnLength, 81));
            second = evaluateStations(path, ...
                120 + turnLength + linspace(0, turnLength, 81));
            residual = mirroredTurnResidual(first, second);

            testCase.verifyLessThan(residual, 5e-5);
        end

        function sampledProjectionTracksEveryWorkingRow(testCase)
            path = testCase.Path;
            turnLength = path.omega.turn_length_m;
            stations = [20, 60+turnLength+20, ...
                120+2*turnLength+20];
            errors = projectedOffsets(path, stations, 0.4, testCase.Config);

            testCase.verifyEqual(errors, 0.4*ones(3, 1), AbsTol=2e-4);
        end
    end
end

function poses = evaluateStations(path, stations)
poses = zeros(numel(stations), 4);
for i = 1:numel(stations)
    q = reference_path_eval(path, stations(i));
    poses(i, :) = [q.X, q.Y, q.psi, q.kappa];
end
end

function values = wrapToPiLocal(values)
values = atan2(sin(values), cos(values));
end

function residual = mirroredTurnResidual(first, second)
firstLocal = [first(:, 1)-first(1, 1), first(:, 2)-first(1, 2)];
secondLocal = [second(:, 1)-second(1, 1), ...
    second(:, 2)-second(1, 2)];
mirrorError = [firstLocal(:, 1)+secondLocal(:, 1), ...
    firstLocal(:, 2)-secondLocal(:, 2)];
residual = max(vecnorm(mirrorError, 2, 2));
end

function errors = projectedOffsets(path, stations, offset, cfg)
errors = zeros(numel(stations), 1);
for i = 1:numel(stations)
    q = reference_path_eval(path, stations(i));
    pose = [q.X-offset*sin(q.psi), q.Y+offset*cos(q.psi), q.psi];
    out = reference_error(path, pose, 1.25, [], cfg);
    errors(i) = out.ey;
end
end

function intersected = polylineHasSelfIntersection(path)
stride = max(1, floor(0.10/path.omega.sample_step_max_m));
indices = unique([1:stride:numel(path.samples.s), numel(path.samples.s)]);
x = path.samples.X(indices);
y = path.samples.Y(indices);
intersected = false;
for i = 1:numel(x)-1
    for j = i+2:numel(x)-1
        if segmentsIntersect([x(i), y(i)], [x(i+1), y(i+1)], ...
                [x(j), y(j)], [x(j+1), y(j+1)])
            intersected = true;
            return;
        end
    end
end
end

function tf = segmentsIntersect(a, b, c, d)
tolerance = 1e-10;
o1 = cross2(b-a, c-a);
o2 = cross2(b-a, d-a);
o3 = cross2(d-c, a-c);
o4 = cross2(d-c, b-c);
tf = o1*o2 < -tolerance && o3*o4 < -tolerance;
end

function value = cross2(a, b)
value = a(1)*b(2)-a(2)*b(1);
end
