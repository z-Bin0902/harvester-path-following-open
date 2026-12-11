classdef fusionClosedLoopTest < matlab.unittest.TestCase
    properties
        Context
    end
    properties (TestParameter)
        curvature=struct('straight',0,'bend',.12)
    end
    methods (TestClassSetup)
        function configure(t)
            root=fileparts(fileparts(mfilename('fullpath')));
            t.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
            t.Context=fusion_scenario_runner("configuration");
        end
    end
    methods (Test)
        function independentMpcMatchesSameConfiguration(t,curvature)
            c=t.Context; c.mpc.captureQpSnapshots=true;
            fb=feedback(curvature); theta=.98*c.nom.modelGain;
            m=memory(c); m.lastU=deg2rad(.3);
            [u,a,ma]=fusion_mpc_core_step(fb,theta,m,c.nom,c.mpc);
            [v,b,mb]=anmpc_core_step(fb,theta,m,c.nom,c.mpc);
            t.verifyEqual(a.exitflag,1); t.verifyEqual(b.exitflag,1);
            t.verifyEqual(u,v,'AbsTol',1e-10);
            t.verifyEqual(ma.plan,mb.plan,'AbsTol',1e-10);
            t.verifyEqual(qpVector(a.qpSnapshot),qpVector(b.qpSnapshot),'AbsTol',1e-10);
        end
        function initialAndCommittedPackRoundTrip(t)
            c=t.Context; m=fusion_runtime("init",c);
            packed=fusion_runtime("pack",c,m);
            t.verifyEqual(fusion_runtime("unpack",c,packed),m);
            [sync,e]=sample(c); next=fusion_runtime("step",c,m,0,sync,e);
            t.verifyEqual(fusion_runtime("unpack",c,fusion_runtime("pack",c,next)),next);
        end
        function repeatedEvaluationDoesNotCommitTwice(t)
            c=t.Context; c.policy=@(~).5; m=fusion_runtime("init",c); [sync,e]=sample(c);
            [a,u,~,traceA]=fusion_runtime("step",c,m,0,sync,e);
            [b,v,~,traceB]=fusion_runtime("step",c,m,0,sync,e);
            t.verifyEqual(a,b); t.verifyEqual(u,v,'AbsTol',1e-12);
            t.verifyEqual(traceA,traceB,'AbsTol',1e-12);
            t.verifyError(@() fusion_runtime("step",c,a,0,sync,e),'PFCS:Fusion:Tick');
        end
        function actualCommandWritebackAndMeasuredAngleRemainSeparate(t)
            c=t.Context; c.policy=@(~).5; m=fusion_runtime("init",c); [sync,e]=sample(c);
            [a,u,~,trace]=fusion_runtime("step",c,m,0,sync,e);
            [b,~,~,next]=fusion_runtime("step",c,a,.2,sync,e);
            t.verifyGreaterThan(abs(u-trace(4)),0);
            t.verifyEqual(a.mpc.lastU,u,'AbsTol',1e-12);
            t.verifyEqual(a.fusion.history,[u;0],'AbsTol',1e-12);
            t.verifyEqual(a.lastDelta,0,'AbsTol',1e-12);
            t.verifyEqual(next(12),u,'AbsTol',1e-12);
            t.verifyEqual(next(14),sync(8),'AbsTol',1e-12);
            t.verifyEqual(next(39:40),[u;0]/c.fusion.history_scale_rad,'AbsTol',1e-12);
            t.verifyEqual(b.fusion.history(2),u,'AbsTol',1e-12);
        end
        function zeroResidualEqualsReservedBaseline(t)
            c=t.Context; [sync,e]=sample(c);
            [~,u,~,trace]=fusion_runtime("step",c,fusion_runtime("init",c),0,sync,e);
            t.verifyEqual(u,trace(4),'AbsTol',1e-12);
            t.verifyEqual(c.mpc.uMax,deg2rad(31.2),'AbsTol',1e-12);
        end
        function validMheStateAndParametersDirect(t)
            c=t.Context; [~,e]=sample(c); e(3:6)=[.2;.03;.04;.05];
            e(7:10)=.98*c.nom.modelGain;
            [xi,theta,~,~,info]=fusion_mhe_feedback(e,zeros(4,1),ref(),1.25, ...
                c.nom.modelGain,false,c.mhe,c.nom);
            t.verifyEqual(xi,e(3:6),'AbsTol',1e-12);
            t.verifyEqual(theta,e(7:10),'AbsTol',1e-12);
            t.verifyTrue(info.state_estimate_used);
        end
        function invalidMheHoldsParametersAndUsesMeasurement(t)
            c=t.Context; [~,e]=sample(c); e(2)=0;
            previous=.98*c.nom.modelGain; measured=[.1;.02;.03;.04];
            [xi,theta,~,has,info]=fusion_mhe_feedback(e,measured,ref(),1.25, ...
                previous,true,c.mhe,c.nom);
            t.verifyEqual(xi,measured,'AbsTol',1e-12);
            t.verifyEqual(theta,previous,'AbsTol',1e-12);
            t.verifyTrue(has); t.verifyFalse(info.state_estimate_used);
            t.verifyEqual(info.source,"LAST_FINITE_MHE");
        end
        function noPriorMheUsesDeclaredNominal(t)
            c=t.Context; [~,e]=sample(c); e(2)=0;
            [~,theta,~,has]=fusion_mhe_feedback(e,zeros(4,1),ref(),1.25, ...
                c.nom.modelGain,false,c.mhe,c.nom);
            t.verifyEqual(theta,c.nom.modelGain,'AbsTol',1e-12); t.verifyFalse(has);
        end
        function wrongSchemaRejected(t)
            c=t.Context; [~,e]=sample(c); e(1)=0;
            t.verifyError(@() fusion_mhe_feedback(e,zeros(4,1),ref(),1.25, ...
                c.nom.modelGain,false,c.mhe,c.nom),'PFCS:Fusion:MheSchema');
        end
        function wrongReferenceRejected(t)
            c=t.Context; [~,e]=sample(c); e(12)=3;
            t.verifyError(@() fusion_mhe_feedback(e,zeros(4,1),ref(),1.25, ...
                c.nom.modelGain,false,c.mhe,c.nom),'PFCS:Fusion:ReferenceFrame');
        end
        function rejectedMheClosesResidualWithoutResettingTheta(t)
            c=t.Context; c.policy=@(~).5; [sync,e]=sample(c); e(2)=0;
            m=fusion_runtime("init",c); m.theta=.98*c.nom.modelGain; m.hasTheta=true;
            [a,u,~,trace]=fusion_runtime("step",c,m,0,sync,e);
            t.verifyEqual(u,trace(4),'AbsTol',1e-12);
            t.verifyEqual(a.theta,m.theta,'AbsTol',1e-12);
            t.verifyEqual(a.fusion.trust.alpha,0,'AbsTol',1e-12);
        end
        function failureShiftProjectsFromAppliedCommand(t)
            c=t.Context; c.mpc=failedSolver(c.mpc); m=memory(c);
            m.lastU=deg2rad(32); m.plan=-c.mpc.uMax*ones(c.mpc.Np,1);
            [u,out,next]=fusion_mpc_core_step(feedback(0),c.nom.modelGain,m,c.nom,c.mpc);
            t.verifyEqual(out.fallbackCode,1);
            t.verifyEqual(u,deg2rad(28.8),'AbsTol',1e-12);
            t.verifyLessThanOrEqual(max(abs(diff([m.lastU;next.plan]))),deg2rad(3.2)+1e-12);
        end
        function repeatedFailureRampsToZero(t)
            c=t.Context; c.mpc=failedSolver(c.mpc); m=memory(c);
            m.lastU=deg2rad(10); m.failCount=c.mpc.failMax;
            [u,out,~]=fusion_mpc_core_step(feedback(0),c.nom.modelGain,m,c.nom,c.mpc);
            t.verifyEqual(out.fallbackCode,2); t.verifyTrue(out.fault);
            t.verifyEqual(u,deg2rad(6.8),'AbsTol',1e-12);
        end
    end
end

function c=failedSolver(c)
% Test-only fault injection; production configuration is not changed.
c.solverMaxIterations=1;
c.solverOptions=optimoptions(c.solverOptions,'MaxIterations',1);
end
function m=memory(c)
all=fusion_runtime("init",c); m=all.mpc;
end
function fb=feedback(kappa)
fb=struct('e_y',.4,'e_psi',.02,'vy',.01,'r',.01,'delta',.005, ...
    'deltaDot',0,'vx',1.25,'kappaPrev',kappa*ones(1,14),'enable',true);
end
function [sync,e]=sample(c)
sync=[1;2;0;0;1.25;0;0;0;1.25;0;0;0];
e=zeros(15,1); e(1)=4101; e(2)=1; e(7:10)=c.nom.modelGain;
e(12)=2; e(14)=1; e(15)=1.25;
end
function r=ref()
r=struct('sStar',2,'refValid',1);
end
function x=qpVector(q)
x=[q.H(:);q.f;q.Aineq(:);q.bineq;q.lb;q.ub(1:end-1);q.Gu(:);q.c0;q.P(:);q.initialGuess];
end
