classdef mheParameterPriorRemovalTest < matlab.unittest.TestCase
    % Evaluation-only checks: no optimization, runtime step or simulation.
    methods (TestClassSetup)
        function paths(tc)
            root=fileparts(fileparts(mfilename('fullpath')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function missingModePreservesJointEvaluation(tc)
            [p,z]=problemFixture(); p.cfg.arrivalPenaltyMode="joint";
            expected=evaluate(p,z);
            legacy=p; legacy.cfg=rmfield(legacy.cfg,'arrivalPenaltyMode');
            tc.verifyEqual(evaluate(legacy,z),expected);
            legacy.cfg.arrivalPenaltyMode='joint';
            tc.verifyEqual(evaluate(legacy,z),expected);
            L=chol(p.prior.covariance,'lower');
            ra=L\(z(1:8)-p.prior.mean);
            Ja=[L\eye(8),zeros(8,numel(z)-8)];
            tc.verifyEqual(expected.residual(1:8),ra);
            tc.verifyEqual(expected.jacobian(1:8,:),Ja);
            tc.verifyEqual(expected.costParts(1),ra'*ra);
        end

        function invalidModesFailExplicitly(tc)
            [p,z]=problemFixture();
            modes={"", "unknown", ["joint","state_marginal"], ...
                strings(0,1), string(missing)};
            for i=1:numel(modes)
                p.cfg.arrivalPenaltyMode=modes{i};
                tc.verifyError(@()evaluate(p,z),'PFCS:JointMHE:ArrivalPenaltyMode');
            end
        end

        function stateMarginalMatchesIndependentQuadraticAndDerivative(tc)
            [p,z]=problemFixture(); out=evaluate(p,z);
            Pxx=p.prior.covariance(1:4,1:4);
            dx=z(1:4)-p.prior.mean(1:4);
            expectedCost=dx'*(Pxx\dx);
            expectedGradient=[2*(Pxx\dx);zeros(numel(z)-4,1)];
            Lx=chol(Pxx,'lower');
            expectedResidual=[Lx\dx;zeros(4,1)];
            expectedJacobian=zeros(8,numel(z));
            expectedJacobian(1:4,1:4)=Lx\eye(4);
            tc.verifyGreaterThan(norm(p.prior.covariance(1:4,5:8),'fro'),1e-6);
            tc.verifyEqual(out.costParts(1),expectedCost,AbsTol=1e-12);
            tc.verifyEqual(out.residual(1:8),expectedResidual,AbsTol=1e-12);
            tc.verifyEqual(out.jacobian(1:8,:),expectedJacobian,AbsTol=1e-12);
            tc.verifyEqual(2*out.jacobian(1:8,:)'*out.residual(1:8), ...
                expectedGradient,AbsTol=1e-12);
            % A coupled joint precision block would be a different penalty.
            precision=p.prior.covariance\eye(8);
            conditionalCost=dx'*precision(1:4,1:4)*dx;
            tc.verifyGreaterThan(abs(conditionalCost-expectedCost),1e-5);
            tc.verifyLessThanOrEqual(max(out.c),0);
        end

        function parameterChangesDoNotChangeArrivalPenalty(tc)
            [p,z]=problemFixture(); base=evaluate(p,z);
            changed=z; changed(5:8)=[-.9;.7;-.8;.6];
            out=evaluate(p,changed);
            tc.verifyEqual(out.costParts(1),base.costParts(1));
            tc.verifyEqual(out.residual(1:8),base.residual(1:8));
            tc.verifyEqual(out.jacobian(1:8,5:8),zeros(8,4));
        end

        function parameterPriorAndCrossBlocksDoNotChangeCandidate(tc)
            [p,z]=problemFixture(); base=evaluate(p,z);
            Pxx=p.prior.covariance(1:4,1:4);
            B=[.7,.1,0,0;0,-.5,.2,0;.1,0,.6,0;0,.1,0,-.8];
            p.prior.mean(5:8)=[-.8;.65;-.6;.5];
            p.prior.covariance=[Pxx,Pxx*B';B*Pxx, ...
                B*Pxx*B'+diag([.3;.4;.5;.6].^2)];
            tc.verifyGreaterThan(min(eig(p.prior.covariance)),0);
            tc.verifyEqual(evaluate(p,z),base);
        end

        function commonTermsAndEightRowLayoutArePreserved(tc)
            [p,z]=problemFixture(); candidate=evaluate(p,z);
            p.cfg.arrivalPenaltyMode="joint"; joint=evaluate(p,z);
            N=size(p.Y,2)-1;
            rowCount=8+4*(N+1)+2*N;
            tc.verifySize(candidate.residual,[rowCount,1]);
            tc.verifySize(candidate.jacobian,[rowCount,numel(z)]);
            tc.verifySize(candidate.costParts,[3,1]);
            tc.verifyEqual(candidate.residual(5:8),zeros(4,1));
            tc.verifyEqual(candidate.jacobian(5:8,:),zeros(4,numel(z)));
            tc.verifyEqual(candidate.X,joint.X);
            tc.verifyEqual(candidate.c,joint.c);
            tc.verifyEqual(candidate.constraintGradient,joint.constraintGradient);
            tc.verifyEqual(candidate.residual(9:end),joint.residual(9:end));
            tc.verifyEqual(candidate.jacobian(9:end,:),joint.jacobian(9:end,:));
            tc.verifyEqual(candidate.costParts(2:3),joint.costParts(2:3));
            tc.verifyEqual(candidate.cost,sum(candidate.costParts),AbsTol=1e-12);
            tc.verifyEqual(candidate.gradient, ...
                2*candidate.jacobian'*candidate.residual,AbsTol=1e-10);
        end

        function candidateResidualFiniteDifference(tc)
            [p,z]=problemFixture(); out=evaluate(p,z);
            fd=finiteJac(@(v)residual(p,v),z);
            tc.verifyEqual(out.jacobian,fd,AbsTol=2e-5);
        end

        function candidateConstraintFiniteDifference(tc)
            [p,z]=problemFixture(); out=evaluate(p,z);
            fd=finiteJac(@(v)constraint(p,v),z);
            tc.verifyEqual(out.constraintGradient',fd,AbsTol=2e-7);
        end

        function headingWrapPreservesCandidateCost(tc)
            [p,z]=problemFixture(); base=evaluate(p,z);
            p.Y(2,:)=p.Y(2,:)+2*pi;
            wrapped=evaluate(p,z);
            tc.verifyEqual(wrapped.costParts,base.costParts,AbsTol=1e-8);
            tc.verifyEqual(wrapped.jacobian,base.jacobian);
        end

        function defaultBoundsAndParameterMappingArePreserved(tc)
            cfg=configFixture();
            tc.verifyEqual(cfg.arrivalPenaltyMode,"joint");
            tc.verifyEqual(cfg.runtime.parameterLower,-ones(4,1));
            tc.verifyEqual(cfg.runtime.parameterUpper,.8*ones(4,1));
            tc.verifyLessThan(cfg.theta0,zeros(4,1));
            lower=cfg.theta0+abs(cfg.theta0).*cfg.runtime.parameterLower;
            upper=cfg.theta0+abs(cfg.theta0).*cfg.runtime.parameterUpper;
            tc.verifyEqual(lower,2*cfg.theta0,AbsTol=1e-12);
            tc.verifyEqual(upper,.2*cfg.theta0,AbsTol=1e-12);
            tc.verifyEqual(cfg.theta0+abs(cfg.theta0).*zeros(4,1),cfg.theta0);
        end

        function populatedRuntimePackRoundTripIsModeIndependent(tc)
            [p,z]=problemFixture(); out=evaluate(p,z);
            m=mhe_joint_runtime("init",p.cfg);
            m.count=4; m.lastTime=3*p.cfg.Tsync; m.ref=[1;.5;0;0];
            m.prior=p.prior; m.Y(:,1:4)=p.Y; m.U(:,1:3)=p.U;
            m.X(:,1:4)=out.X; m.W(:,1:3)=reshape(z(9:end),2,3);
            m.rho=z(5:8); m.ids=(1:4)';
            packed=mhe_joint_runtime("pack",p.cfg,m);
            restored=mhe_joint_runtime("unpack",p.cfg,packed);
            tc.verifyEqual(restored,m);
            tc.verifyEqual(mhe_joint_runtime("pack",p.cfg,restored),packed);
            p.cfg.arrivalPenaltyMode="joint";
            tc.verifyEqual(mhe_joint_runtime("pack",p.cfg,m),packed);
            tc.verifyEqual(mhe_joint_runtime("unpack",p.cfg,packed),m);
        end
    end
end

function cfg=configFixture()
nom=anmpc_nominal_model(init_pfcs18_params()); ac=anmpc_config();
cfg=mhe_joint_config(nom,ac,sensor_config("SENS-IDEAL-SYNC"));
end

function [p,z]=problemFixture()
cfg=configFixture(); cfg.arrivalPenaltyMode="state_marginal";
N=3; x0=[.1;.05;.02;-.03];
p.cfg=cfg; p.Y=repmat(x0,1,N+1);
p.U=[.05,-.04,.02;1.25,1.3,1.2;.1,.1,-.1];
z=[x0;.1;-.1;.08;-.08;.04;-.02;.02;.03;-.01;.02];
Lx=[.3,0,0,0;.02,.12,0,0;-.03,.01,.2,0;.01,-.02,.01,.15];
Pxx=Lx*Lx';
B=[.4,.1,0,0;0,-.3,.2,0;.1,0,.5,0;0,.1,0,-.4];
p.prior.mean=[x0-[.03;-.01;.01;-.02];.25;-.3;.15;-.2];
p.prior.covariance=[Pxx,Pxx*B';B*Pxx, ...
    B*Pxx*B'+diag([.18;.22;.2;.25].^2)];
p.prior.measurementsAbsorbed=2;
trajectory=evaluate(p,z);
p.Y=trajectory.X+[.003;-.001;.002;-.0005]*[1,-.5,.3,-.2];
end

function out=evaluate(p,z)
out=mhe_joint_solve("evaluate",p,z);
end

function r=residual(p,z)
out=evaluate(p,z); r=out.residual;
end

function c=constraint(p,z)
out=evaluate(p,z); c=out.c;
end

function J=finiteJac(fun,z)
J=zeros(numel(fun(z)),numel(z)); h=1e-6;
for i=1:numel(z)
    d=zeros(size(z)); d(i)=h;
    J(:,i)=(fun(z+d)-fun(z-d))/(2*h);
end
end
