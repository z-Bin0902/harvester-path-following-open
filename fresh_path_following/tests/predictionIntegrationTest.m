classdef predictionIntegrationTest < matlab.unittest.TestCase
    % Three experiment speeds plus controller speed floor; all 16 MHE corners.
    properties (TestParameter)
        owner = struct('fixed','controller','adaptive','anmpc');
        speed = struct('floor',0.3,'low',0.8,'medium',1.25,'high',2.0);
    end
    methods (TestClassSetup)
        function paths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function initialSnapshotTerminalAndLinearAccuracy(testCase,owner,speed)
            [cfg,nom,theta] = inputs(owner);
            [residual,radius,matrixError] = localCheck(owner,cfg,nom,theta,speed);
            testCase.verifyLessThan(residual,1e-9);
            testCase.verifyLessThan(radius,1);
            testCase.verifyLessThan(matrixError,1e-4);
        end
        function parameterBoxLinearAccuracy(testCase,owner,speed)
            [cfg,nom,~,corners] = inputs(owner);
            errors = cornerLinearChecks(owner,cfg,nom,corners,speed);
            testCase.verifyLessThan(max(errors),1e-4);
        end
        function nonlinearStepRefinementAndLimits(testCase,owner,speed)
            [cfg,nom,theta,corners] = inputs(owner);
            [errors,angles,rates] = nonlinearChecks(owner,cfg,nom,[theta corners],speed);
            testCase.verifyLessThan(max(errors),1e-4);
            testCase.verifyLessThanOrEqual(max(angles),cfg.deltaSoftMax+1e-12);
            testCase.verifyLessThanOrEqual(max(rates),cfg.rateMax+1e-10);
        end
    end
end

function [cfg,nom,theta,corners] = inputs(owner)
config = str2func([owner '_config']); cfg = config();
root = fileparts(fileparts(mfilename('fullpath')));
d = load(fullfile(root,'results','fixed_mpc_path_speed_matrix', ...
    'run_20260910_164905_797','scenarios', ...
    'FIXED_MPC_STRAIGHT_L60_V0P80','raw_scenario_record.mat'),'record');
s = d.record.run.meta.controller_summary.initial_parameter_snapshot;
nom = struct('lf',s.lf_m,'lr',s.lr_m,'lc',s.cg_to_control_point_m);
theta = s.prediction_model_gain(:);
mcfg = mhe_config();
lo = mcfg.theta0+abs(mcfg.theta0).*mcfg.runtime.parameterLower;
hi = mcfg.theta0+abs(mcfg.theta0).*mcfg.runtime.parameterUpper;
bits = (dec2bin(0:15,4)-'0').';
corners = lo+(hi-lo).*bits;
end

function [residual,radius,matrixError] = localCheck(owner,cfg,nom,theta,speed)
discrete = str2func([owner '_prediction_linearize']);
linearize = str2func([owner '_linearize']);
terminal = str2func([owner '_terminal_weight']);
[A,B] = discrete(zeros(5,1),0,0,theta,speed,nom,cfg);
[Ac,Bc] = linearize(zeros(5,1),0,0,theta,speed,nom,cfg);
exact = expm([Ac Bc;zeros(1,6)]*cfg.Ts);
matrixError = norm([A B]-exact(1:5,:),inf);
Q = diag([cfg.qEy cfg.qEpsi cfg.qVy cfg.qR cfg.qDelta]);
R = cfg.rTerminalInput;
P = terminal(A,B,Q,R);
K = (R+B'*P*B)\(B'*P*A);
residual = norm(Q+A'*P*A-A'*P*B*K-P,inf)/max(1,norm(P,inf));
radius = max(abs(eig(A-B*K)));
end

function errors = cornerLinearChecks(owner,cfg,nom,corners,speed)
discrete = str2func([owner '_prediction_linearize']);
linearize = str2func([owner '_linearize']);
errors = zeros(1,size(corners,2));
for j = 1:size(corners,2)
    th = corners(:,j);
    [A,B] = discrete(zeros(5,1),0,0,th,speed,nom,cfg);
    [Ac,Bc] = linearize(zeros(5,1),0,0,th,speed,nom,cfg);
    exact = expm([Ac Bc;zeros(1,6)]*cfg.Ts);
    errors(j) = norm([A B]-exact(1:5,:),inf)/max(1,norm(exact(1:5,:),inf));
end
end

function [errors,angles,rates] = nonlinearChecks(owner,cfg,nom,parameters,speed)
step = str2func([owner '_prediction_step']);
fine = cfg; fine.rtiSubsteps = 400;
states = [0.4 0.2 -0.2;0.1 -0.08 0.05;0.1 -0.2 0.15; ...
    -0.1 0.2 -0.15;0.05 cfg.deltaSoftMax -cfg.deltaSoftMax];
commands = [0.1 -cfg.uMax cfg.uMax];
curvatures = [0 1/5.2 -1/5.2];
errors = []; angles = []; rates = [];
for j = 1:size(parameters,2)
    for k = 1:3
        x = states(:,k);
        actual = step(x,commands(k),curvatures(k),parameters(:,j),speed,nom,cfg);
        reference = step(x,commands(k),curvatures(k),parameters(:,j),speed,nom,fine);
        errors(end+1) = norm(actual-reference,inf); %#ok<AGROW>
        angles(end+1) = abs(actual(5)); %#ok<AGROW>
        rates(end+1) = abs(actual(5)-x(5))/cfg.Ts; %#ok<AGROW>
    end
end
end
