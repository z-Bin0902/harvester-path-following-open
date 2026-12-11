classdef LowPriorBaseline < matlab.mixin.Copyable
    properties
        chassis
        previous=0
        nominal
        mpc
        mhe
        physical
        prior
        actConfig
        actState
        sensor=[]
        states=[]
        inputs=[]
        curvatures=[]
        predicted=[]
        windowX=[]
        windowW=[]
        rho=zeros(4,1)
        state=[]
        memory=[]
        actRate=0
        lastDelta=0
        trackFit=[.85;0]
        trackRows=zeros(0,3)
        epsM=NaN
        valid=true
        solveMs=0
        fallback=0
        lastStation=NaN
        lastUForPrediction=NaN
        matlabReference=false
    end
    methods
        function self=LowPriorBaseline(chassis)
            self.chassis=string(chassis);
            if self.chassis=="dualtrack",return;end
            assert(self.chassis=="wheeled");
            self.nominal=anmpc_nominal_model(); self.mpc=anmpc_config();
            % Frozen high-speed controller settings; the physical plant never supplies parameter updates.
            self.nominal.modelGain=1.1*self.nominal.modelGain;
            self.nominal.actuator=struct('wn',2.217,'zeta',.565,'offset',0,'rate',self.mpc.rateMax);
            self.mpc.actuatorModel="second";self.mpc.referenceModel="steady_state_blend";
            self.mpc.referenceBlendSpeeds=[.8 2];self.mpc.qEy=6.25;self.mpc.qEpsi=7.5;self.mpc.rDu=200;
            self.mhe=mhe_joint_config(self.nominal,self.mpc,struct('profile',"SENS-IDEAL-SYNC",'xRef',1.4));
            self.prior=mhe_joint_arrival("init",self.mhe);
            a=self.nominal.actuator;a.Ts=.2;a.angleMax=self.mpc.deltaSoftMax;a.gateMetric="burst_hybrid";
            self.actConfig=mhe_actuator_identify("config",a);self.actState=mhe_actuator_identify("init",self.actConfig);
            c=self.mhe;
            self.physical=[.2;self.nominal.lf;self.nominal.lr;self.nominal.lc;c.vxFloor;c.denominatorFloor; ...
                c.theta0;c.measurementStd;c.processStd;c.stateUpper];
        end
        function observe(self,nav,a,uPrev,road)
            assert(abs(uPrev-self.previous)<1e-13,'adaptive_shared:baseHistory','MHE action history mismatch.');
            if ~isempty(self.predicted)
                self.epsM=norm(([nav(6);nav(5)]-self.predicted)./[.35;.45]);
            end
            if self.chassis=="dualtrack"
                if ~isempty(self.sensor)
                    b=.45;r0=self.sensor(6);
                    % A 10-interval regularized moving-horizon estimate of gain and persistent yaw bias.
                    self.trackRows(end+1,:)=[b*self.previous,b,nav(6)-(1-b)*r0];
                    self.trackRows=self.trackRows(max(1,end-9):end,:);
                    A=self.trackRows(:,1:2);y=self.trackRows(:,3);
                    reg=diag([.020,.035]);raw=(A'*A+reg)\(A'*y+reg*[.85;0]);
                    self.trackFit=max([.12;-.35],min([2.8;.35],raw));
                end
                self.sensor=nav;return
            end
            delta=-deg2rad(32)/1.05*(nav(8)-nav(7))/2;
            self.actRate=max(-self.mpc.rateMax,min(self.mpc.rateMax,(delta-self.lastDelta)/.2));
            if ~isempty(self.sensor)
                [self.actState,estimate]=mhe_actuator_identify("step",self.actConfig,self.actState,uPrev,delta);
                if estimate(2)>.5
                    self.nominal.actuator.wn=estimate(3);self.nominal.actuator.zeta=estimate(4);
                    self.nominal.actuator.offset=estimate(6);
                end
            end
            self.lastDelta=delta; y=[a.e;a.h;nav(5)-self.nominal.lc*nav(6);nav(6)];
            self.sensor=nav; input=[delta;nav(4)]; self.state=y;
            if ~isnan(self.lastStation)
                frac=reshape(([0;.5;.5;1]+(0:19))/20,[],1);
                ks=adaptive_shared.LowPriorBaseline.curvature(road,self.lastStation+(a.s-self.lastStation)*frac);
                self.curvatures=[self.curvatures,ks];
            end
            self.lastStation=a.s;
            self.states=[self.states,y];self.inputs=[self.inputs,input];
            shifted=size(self.states,2)>11;
            if shifted
                self.advanceArrival();
                self.states=self.states(:,2:end);self.inputs=self.inputs(:,2:end);self.curvatures=self.curvatures(:,2:end);
            end
            N=size(self.states,2)-1;self.solveMs=0;if N==0,return;end
            if shifted && size(self.windowX,2)==11
                seed=[self.windowX(:,2);self.rho;reshape([self.windowW(:,2:end),zeros(2,1)],[],1)];
            else
                seed=[self.states(:,1);self.rho;zeros(2*N,1)];
            end
            c=self.mhe;box=[c.stateLower,c.stateUpper;c.runtime.parameterLower,c.runtime.parameterUpper; ...
                repmat([-c.processBound,c.processBound],N,1)];
            clock=tic;
            if self.matlabReference
                % Independent original-SQP reference for the straight replay regression.
                assert(all(abs(self.curvatures(:))<1e-12),'adaptive_shared:reference','This replay uses zero reference curvature.');
                c.inputReconstruction="linear_measured";U=[self.inputs;zeros(1,N+1)];
                ref=mhe_joint_solve(self.states,U,self.prior,c,seed);z=ref.z;X=ref.X;ss=[ref.cost;ref.iterations;ref.violation];
            else
                [z,X,ss]=mhe_fast_solve(self.states,self.inputs,self.curvatures,self.prior.mean, ...
                    chol(self.prior.covariance,'lower')\eye(8),seed,self.physical,box,6);
            end
            self.solveMs=1000*toc(clock);self.valid=all(isfinite(z))&&isfinite(ss(1))&&ss(3)<=c.runtime.constraintTolerance;
            if self.valid
                self.rho=z(5:8);self.windowX=X;self.windowW=reshape(z(9:end),2,N);self.state=X(:,end);
            else
                self.windowX=[];self.windowW=[];
            end
        end
        function advanceArrival(self)
            % The only absorbed observation is the sample leaving the retained window.
            P=self.prior.covariance;m=self.prior.mean;R=diag(self.mhe.measurementStd.^2);
            H=[eye(4),zeros(4)];v=self.states(:,1)-H*m;v(2)=atan2(sin(v(2)),cos(v(2)));
            K=(P*H')/(H*P*H'+R);mp=m+K*v;T=eye(8)-K*H;Pp=T*P*T'+K*R*K';
            [x,J]=mhe_fast_solve('step',mp(1:4),mp(5:8),zeros(2,1),self.inputs(:,1:2),self.curvatures(:,1),self.physical);
            F=[J(:,1:8);zeros(4),eye(4)];G=[J(:,9:10);zeros(4,2)];
            P=F*Pp*F'+G*diag(self.mhe.processStd.^2)*G';
            self.prior.mean=[x;mp(5:8)];self.prior.covariance=(P+P')/2;
        end
        function [command,epsM,mheValid]=propose(self,a,limits)
            if self.chassis=="wheeled"
                y=self.state;
                fb=struct('e_y',y(1),'e_psi',y(2),'vy',y(3),'r',y(4),'delta',self.lastDelta, ...
                    'vx',a.v,'kappaPrev',a.k,'deltaDot',self.actRate,'enable',true);
                theta=self.mhe.theta0+abs(self.mhe.theta0).*self.rho;
                [command,out,self.memory]=anmpc_core_step(fb,theta,self.memory,self.nominal,self.mpc);
                self.fallback=out.fallbackCode;
            else
                [command,self.fallback]=self.trackMPC(a);
            end
            command=min(limits.command_max_rad,max(-limits.command_max_rad,min(self.previous+limits.command_increment_max_rad, ...
                max(self.previous-limits.command_increment_max_rad,command))));
            epsM=self.epsM;mheValid=self.valid;
        end
        function [command,fail]=trackMPC(self,a)
            n=13;dt=.2;b=.45;lever=2.3;g=self.trackFit(1);bias=self.trackFit(2);
            % Condense the differential-drive lateral MPC under both input bounds.
            A=[1,dt*a.v,dt*lever,dt;0,1,dt,0;0,0,1-b,0;0,0,0,.55];
            B=[0;0;b*g;0];x=[a.e;a.h;a.z(1);a.z(2)-lever*a.z(1)];
            D=eye(n)-diag(ones(n-1,1),-1);E=zeros(4,n);Q=diag([25,2,1,.1]);H=2*(D'*D);f=-2*D(1,:)'*self.previous;
            for j=1:n
                x=A*x+[0;-dt*a.v*a.k(j);b*bias;0];E=A*E;E(:,j)=E(:,j)+B;
                H=H+E'*Q*E;f=f+E'*Q*(x-[0;0;a.v*a.k(j);0]);
            end
            if isempty(self.memory),self.memory=struct('plan',zeros(n,1));end
            prev=[self.previous;zeros(n-1,1)];warm=ones(n,1)*self.previous;
            persistent options
            if isempty(options),options=optimoptions('quadprog','Algorithm','active-set','Display','off');end
            [u,~,flag]=quadprog((H+H')/2,f,[D;-D],[.105+prev;.105-prev],[],[],-1.05*ones(n,1),1.05*ones(n,1),warm,options);
            fail=double(flag~=1);if fail,command=self.previous;else,self.memory.plan=u;command=u(1);end
        end
        function commitApplied(self,u,a)
            self.lastUForPrediction=u;
            self.memory.plan(1)=u;
            if self.chassis=="wheeled"
                self.memory.lastU=u;
                if ~isempty(self.memory.z0),self.memory.z0(1)=u;end
                p=self.nominal.actuator;delta=self.lastDelta;rate=self.actRate;
                for j=1:10
                    acc=p.wn^2*(u+p.offset-delta)-2*p.zeta*p.wn*rate;
                    rate=max(-p.rate,min(p.rate,rate+.02*acc));delta=delta+.02*rate;
                end
                X=mhe_fast_solve('step',self.state,self.rho,zeros(2,1),[self.lastDelta,delta;a.v,a.v], ...
                    linspace(a.k(1),a.k(2),80)',self.physical);
                self.predicted=[X(4);X(3)+self.nominal.lc*X(4)];
            else
                r=.55*a.z(1)+.45*(self.trackFit(1)*u+self.trackFit(2));
                self.predicted=[r;2.3*r+.55*(a.z(2)-2.3*a.z(1))];
            end
            self.previous=u;
        end
    end
    methods(Static)
        function k=curvature(road,s)
            tab=road.samples;i=max(1,min(size(tab,1)-1,1+floor(s/road.spacing)));
            f=max(0,min(1,(s-tab(i,1))./(tab(i+1,1)-tab(i,1))));
            k=tab(i,5)+f.*(tab(i+1,5)-tab(i,5));k(s>tab(end,1))=0;
        end
    end
end
