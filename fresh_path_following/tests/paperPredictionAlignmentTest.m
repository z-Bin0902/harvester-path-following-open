classdef paperPredictionAlignmentTest < matlab.unittest.TestCase
    % Paper equations and physical envelopes; no Plant closed-loop run.
    properties (TestParameter)
        owner = struct('fixed', 'controller', 'adaptive', 'anmpc');
        curvature = struct('straight',0,'left',1/5.2,'right',-1/5.2);
        rateCase = struct('positive', [0, 1, 16], ...
            'negative', [0, -1, -16], 'linear', [0, 0.01, 0.02*180/pi], ...
            'upperStop', [33*pi/180, 1, 0], ...
            'lowerStop', [-33*pi/180, -1, 0]);
    end
    methods (TestClassSetup)
        function paths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function vehicleEquationsMatchPaper(testCase, owner)
            [cfg,nom,rhs] = fixture(owner);
            x = [0.12;0.08;0.10;-0.12;0.07]; vx = 1.25; kap = 0.1;
            th = [-10;-8;-6;-7];
            af = atan2(x(3)+nom.lf*x(4),vx);
            ar = atan2(x(3)-nom.lr*x(4),vx)-x(5);
            vc = x(3)+nom.lc*x(4);
            expected = [vx*sin(x(2))+vc*cos(x(2)); ...
                x(4)-kap*(vx*cos(x(2))-vc*sin(x(2)))/max(0.1,1-kap*x(1)); ...
                th(1)*af+th(2)*ar*cos(x(5))-vx*x(4); ...
                th(3)*af-th(4)*ar*cos(x(5)); (0.08-x(5))/0.5];
            actual = rhs(x,0.08,kap,th,vx,nom,cfg);
            testCase.verifyEqual(actual,expected,AbsTol=1e-12);
        end
        function instantaneousRateAndStops(testCase, owner, rateCase)
            [cfg,nom,rhs] = fixture(owner);
            dx = rhs([0;0;0;0;rateCase(1)],rateCase(2),0, ...
                nom.modelGain,1.25,nom,cfg);
            testCase.verifyEqual(dx(5),rateCase(3)*pi/180,AbsTol=1e-12);
        end
        function rk4MatchesUnsaturatedAnalyticActuator(testCase, owner)
            [cfg,nom] = fixture(owner);
            step = str2func([owner '_prediction_step']);
            fine = cfg; fine.rtiSubsteps = 40;
            actual = step(zeros(5,1),0.02,0,nom.modelGain,1.25,nom,fine);
            expected = 0.02*(1-exp(-cfg.Ts/cfg.actuatorTau));
            testCase.verifyEqual(actual(5),expected,AbsTol=1e-11);
        end
        function sustainedReversalRespectsLimits(testCase, owner)
            [cfg,nom] = fixture(owner);
            commands = [repmat(cfg.uMax,40,1);repmat(-cfg.uMax,80,1)];
            states = rollout(owner,zeros(5,1),commands,nom,cfg);
            testCase.verifyLessThanOrEqual(max(abs(states(5,:))),cfg.deltaSoftMax+1e-12);
            testCase.verifyLessThanOrEqual(max(abs(diff(states(5,:))))/cfg.Ts,cfg.rateMax+1e-10);
        end
        function discreteLinearizationMatchesExpansionPoint(testCase, owner)
            [cfg,nom] = fixture(owner);
            linearize = str2func([owner '_prediction_linearize']);
            step = str2func([owner '_prediction_step']);
            x = [0.1;0.03;0.01;0.02;0.04]; u = 0.08;
            [A,B,w] = linearize(x,u,0.03,nom.modelGain,1.25,nom,cfg);
            testCase.verifySize(A,[5 5]);
            testCase.verifyEqual(A*x+B*u+w,step(x,u,0.03,nom.modelGain,1.25,nom,cfg),AbsTol=1e-12);
        end
        function coreHardConstraintsAndFiveStateShape(testCase, owner, curvature)
            [cfg,nom] = fixture(owner); cfg.captureQpSnapshots = true;
            core = str2func([owner '_core_step']);
            fb = feedback(cfg);
            fb.kappaPrev(:) = curvature;
            [u,out,mem] = core(fb,nom.modelGain,[],nom,cfg);
            sol = out.qpSnapshot;
            testCase.verifyEqual(out.exitflag,1);
            testCase.verifySize(sol.x0,[5 1]);
            testCase.verifySize(sol.Gu,[5*cfg.Np cfg.Nc]);
            testCase.verifyLessThanOrEqual(abs(u),cfg.rateMax*cfg.Ts+1e-8);
            testCase.verifyEqual(sol.slack(1:2),zeros(2,1),AbsTol=1e-10);
            testCase.verifyLessThanOrEqual(max(sol.Aineq*sol.z-sol.bineq),1e-8);
            testCase.verifyLessThanOrEqual(max(abs(diff([0;mem.plan]))),cfg.rateMax*cfg.Ts+1e-8);
        end
        function removedRateMeasurementCannotAffectControl(testCase, owner)
            [cfg,nom] = fixture(owner); core = str2func([owner '_core_step']);
            fb = feedback(cfg); fb.deltaDot = 0;
            uA = core(fb,nom.modelGain,[],nom,cfg);
            fb.deltaDot = 1e6;
            uB = core(fb,nom.modelGain,[],nom,cfg);
            testCase.verifyEqual(uA,uB,AbsTol=1e-12);
        end
        function numericalWeightsAndHorizonUnchanged(testCase, owner)
            [cfg,~] = fixture(owner);
            weights = [cfg.qEy cfg.qEpsi cfg.qVy cfg.qR cfg.qDelta ...
                cfg.qDeltaDot cfg.rDu cfg.rTerminalInput cfg.slackWeight];
            testCase.verifyEqual(weights,[25 30 0.5 4 1e-3 1e-3 12.5 50 1e5],AbsTol=0);
            testCase.verifyEqual([cfg.Ts cfg.Np cfg.Nc],[0.2 13 13],AbsTol=0);
        end
        function modelSettingsEnterEvidenceIdentity(testCase, owner)
            [cfg,~] = fixture(owner);
            baseline = pfcs_controller_config_fingerprint(cfg);
            cfg.actuatorTau = 0.6;
            changed = pfcs_controller_config_fingerprint(cfg);
            testCase.verifyNotEqual(changed.controller_config_hash,baseline.controller_config_hash);
            testCase.verifyEqual(changed.weight_set_hash,baseline.weight_set_hash);
            testCase.verifyEqual(baseline.behavior_snapshot.nonweight_config.qp_structure.state_dimension,5);
        end
    end
end

function [cfg,nom,rhs] = fixture(owner)
cfgFun = str2func([owner '_config']); cfg = cfgFun();
nom = struct('lf',1.55,'lr',1.4,'lc',2.6, ...
    'modelGain',[-10;-8;-6;-7]);
rhs = str2func([owner '_nl_dynamics']);
end

function fb = feedback(cfg)
fb = struct('e_y',0.05,'e_psi',0.01,'vy',0,'r',0,'delta',0, ...
    'vx',1.25,'kappaPrev',zeros(1,cfg.Np+1),'enable',true);
end

function states = rollout(owner,x,commands,nom,cfg)
step = str2func([owner '_prediction_step']);
states = zeros(5,numel(commands)+1); states(:,1) = x;
for k = 1:numel(commands)
    states(:,k+1) = step(states(:,k),commands(k),0,nom.modelGain,1.25,nom,cfg);
end
end
