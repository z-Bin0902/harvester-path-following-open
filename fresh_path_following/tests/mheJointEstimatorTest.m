classdef mheJointEstimatorTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function paths(tc)
            root=fileparts(fileparts(mfilename('fullpath')));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(root));
            tc.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src')));
        end
    end
    methods (Test)
        function valueOnlyMatchesSensitivityPath(tc)
            cfg=fixture(); x=[.1;.05;.02;-.03]; rho=[.1;-.1;.08;-.08];
            input=[.08;1.25;.1]; w=[.04;-.02];
            value=mhe_joint_model(x,rho,w,input,cfg);
            [withSensitivity,~]=mhe_joint_model(x,rho,w,input,cfg);
            tc.verifyEqual(value,withSensitivity,AbsTol=1e-12);
        end
        function valuePathAtStateAndParameterLimits(tc)
            cfg=fixture(); x=[.2;1.4;.3;-.2]; rho=[-.9;.7;-.8;.6];
            input=[-.5;2;-.15]; w=[.2;-.1];
            value=mhe_joint_model(x,rho,w,input,cfg);
            [withSensitivity,~]=mhe_joint_model(x,rho,w,input,cfg);
            tc.verifyEqual(value,withSensitivity,AbsTol=1e-12);
        end
        function valuePathUsesSpeedAndFrenetFloors(tc)
            cfg=fixture(); x=[.1;.05;.001;-.001]; rho=zeros(4,1);
            input=[.01;0;11]; w=zeros(2,1);
            value=mhe_joint_model(x,rho,w,input,cfg);
            [withSensitivity,~]=mhe_joint_model(x,rho,w,input,cfg);
            tc.verifyEqual(value,withSensitivity,AbsTol=1e-12);
        end
        function paperDynamicsUnchanged(tc)
            [cfg,nom,ac]=fixture(); x=[.1;.05;.02;-.03]; rho=[.1;-.1;.08;-.08];
            input=[.08;1.25;.1]; w=[.04;-.02];
            actual=mhe_joint_model(x,rho,w,input,cfg);
            expected=independentRk4(x,rho,w,input,cfg,nom,ac);
            tc.verifyEqual(actual,expected,AbsTol=1e-12);
        end
        function modelSensitivity(tc)
            cfg=fixture(); z=[.1;.05;.02;-.03;.1;-.1;.08;-.08;.04;-.02];
            [~,J]=mhe_joint_model(z(1:4),z(5:8),z(9:10),[.08;1.25;.1],cfg);
            fd=finiteJac(@(v)mhe_joint_model(v(1:4),v(5:8),v(9:10),[.08;1.25;.1],cfg),z);
            tc.verifyEqual(J,fd,AbsTol=2e-7);
        end
        function jointResidualSensitivityAndCost(tc)
            [problem,z]=problemFixture();
            out=mhe_joint_solve("evaluate",problem,z);
            fd=finiteJac(@(v)residual(problem,v),z);
            tc.verifyEqual(out.jacobian,fd,AbsTol=2e-5);
            tc.verifyEqual(out.cost,sum(out.costParts),AbsTol=1e-10);
            tc.verifyEqual(out.gradient,2*out.jacobian'*out.residual,AbsTol=1e-9);
        end
        function stateConstraintSensitivity(tc)
            [problem,z]=problemFixture();
            out=mhe_joint_solve("evaluate",problem,z);
            fd=finiteJac(@(v)constraint(problem,v),z);
            tc.verifyEqual(out.constraintGradient',fd,AbsTol=2e-7);
        end
        function headingResidualWrap(tc)
            [p,z]=problemFixture(); base=mhe_joint_solve("evaluate",p,z);
            p.Y(2,:)=p.Y(2,:)+2*pi; wrapped=mhe_joint_solve("evaluate",p,z);
            tc.verifyEqual(wrapped.cost,base.cost,AbsTol=1e-8);
        end
        function arrivalIsLeavingOnlyAndCoupled(tc)
            cfg=fixture(); p=mhe_joint_arrival("init",cfg);
            y=[.1;.03;.1;.02]; u=[.08;1.25;0];
            actual=mhe_joint_arrival("shift",cfg,p,y,u);
            expected=independentArrival(cfg,p,y,u);
            tc.verifyEqual(actual.mean,expected.mean,AbsTol=1e-12);
            tc.verifyEqual(actual.covariance,expected.covariance,AbsTol=1e-12);
            tc.verifyGreaterThan(norm(actual.covariance(1:4,5:8),'fro'),1e-6);
            tc.verifyEqual(actual.measurementsAbsorbed,1);
            tc.verifyGreaterThan(min(eig(actual.covariance)),0);
        end
        function syntheticParameterRecovery(tc)
            evidence=syntheticRecovery();
            tc.verifyTrue(evidence.usable);
            tc.verifyLessThan(evidence.rhoErrorInf,.02);
            tc.verifyLessThan(evidence.stateErrorInf,.002);
            tc.verifyLessThanOrEqual(evidence.violation,1e-6);
        end
        function packedStateRoundTrip(tc)
            cfg=fixture(); m=mhe_joint_runtime("init",cfg);
            v=mhe_joint_runtime("pack",cfg,m);
            actual=mhe_joint_runtime("unpack",cfg,v);
            tc.verifyEqual(actual,m);
        end
        function unsupportedHeldDataFailsClosed(tc)
            [~,nom,ac]=fixture(); sc=sensor_config("SENS-DELAYED");
            tc.verifyError(@()mhe_joint_config(nom,ac,sc),'PFCS:JointMHE:SensorProfile');
        end
    end
end

function [cfg,nom,ac]=fixture()
nom=anmpc_nominal_model(init_pfcs18_params()); ac=anmpc_config();
cfg=mhe_joint_config(nom,ac,sensor_config("SENS-IDEAL-SYNC"));
end
function [p,z]=problemFixture()
cfg=fixture(); N=3; p.cfg=cfg; p.prior=mhe_joint_arrival("init",cfg);
p.Y=repmat([.1;.05;.02;-.03],1,N+1);
p.U=[.05,-.04,.02;1.25,1.3,1.2;.1,.1,-.1];
z=[p.Y(:,1);.1;-.1;.08;-.08;.04;-.02;.02;.03;-.01;.02];
end
function r=residual(p,z)
o=mhe_joint_solve("evaluate",p,z); r=o.residual;
end
function r=constraint(p,z)
o=mhe_joint_solve("evaluate",p,z); r=o.c;
end
function J=finiteJac(fun,z)
J=zeros(numel(fun(z)),numel(z)); h=1e-6;
for i=1:numel(z)
    d=zeros(size(z)); d(i)=h; J(:,i)=(fun(z+d)-fun(z-d))/(2*h);
end
end
function x=independentRk4(x,rho,w,u,cfg,nom,ac)
h=cfg.Tsync/cfg.substeps; theta=cfg.theta0+abs(cfg.theta0).*rho;
for i=1:cfg.substeps
    a=rhs(x); b=rhs(x+h*a/2); c=rhs(x+h*b/2); d=rhs(x+h*c);
    x=x+h*(a+2*b+2*c+d)/6;
end
    function f=rhs(xi)
        f=anmpc_nl_dynamics([xi;u(1)],u(1),u(3),theta,u(2),nom,ac);
        f=f(1:4)+[0;0;w];
    end
end
function e=independentArrival(cfg,p,y,u)
H=[eye(4),zeros(4)]; R=diag(cfg.measurementStd.^2);
% Information-form measurement update, independent of runtime covariance form.
Pi=inv(p.covariance)+H'*(R\H);
P=inv(Pi); m=Pi\(p.covariance\p.mean+H'*(R\y));
[x,J]=mhe_joint_model(m(1:4),m(5:8),zeros(2,1),u,cfg);
F=[J(:,1:8);zeros(4),eye(4)]; G=[J(:,9:10);zeros(4,2)];
e.mean=[x;m(5:8)]; e.covariance=F*P*F'+G*diag(cfg.processStd.^2)*G';
end
function evidence=syntheticRecovery()
cfg=fixture(); N=cfg.Ne; rho=[.1;-.1;.08;-.08];
U=[.15*sin((1:N)*1.3);1.25+.2*cos(1:N);zeros(1,N)];
Y=zeros(4,N+1); Y(:,1)=[.1;.04;.02;-.01];
for i=1:N
    Y(:,i+1)=mhe_joint_model(Y(:,i),rho,zeros(2,1),U(:,i),cfg);
end
prior=mhe_joint_arrival("init",cfg);
prior.mean(1:4)=Y(:,1); prior.covariance(5:8,5:8)=1e8*eye(4);
out=mhe_joint_solve(Y,U,prior,cfg);
evidence=struct('usable',out.usable,'rhoErrorInf',norm(out.rho-rho,inf), ...
    'stateErrorInf',norm(out.x-Y(:,end),inf),'violation',out.violation);
disp(jsonencode(evidence));
end
