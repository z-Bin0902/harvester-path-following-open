classdef FastBellman < handle
    % Causal sensor identification and discounted quadratic Bellman improvement.
    % The initial absolute steering policy has random coefficients. No plant or actor file.
    properties
        cfg; spec; cutoff; rule; enter; leave; leftTime=Inf; enabled=true
        K; P; GramAct; rhsAct; GramBody; rhsBody; count=0; version=0
        xold=[]; deltaOld=0; issuedU=0; last=0; log; features; gains; matrices; phase
    end
    methods
        function self=FastBellman(cfg,spec,job,segments,n)
            self.cfg=cfg; self.spec=spec; self.rule=string(job.rule); self.cutoff=job.budget;
            self.enter=segments(2,1); self.leave=segments(9,1);
            rs=RandStream('mt19937ar','Seed',job.chain_seed);
            self.K=spec.random_scale*randn(rs,1,20); self.P=zeros(20);
            self.phase=2*pi*rand(rs);
            self.GramAct=spec.ridge_act*eye(2); self.rhsAct=zeros(2,1);
            self.GramBody=diag(spec.ridge_body(:)); self.rhsBody=zeros(3,2);
            self.log=nan(n,15); self.features=nan(n,20); self.gains=zeros(0,31); self.matrices={};
        end
        function a=request(self,t,z,s,ey,valid,~,prev,~)
            k=round(t/self.cfg.Ts)+1;
            if k<=self.last, a=self.log(k,8); return; end
            assert(k==self.last+1); self.last=k;
            c=self.cfg; dt=c.Ts; v=z(3)*c.scale.vx_m_s;
            h=z(2)*c.scale.epsi_rad; delta=z(6)*c.scale.delta_rad;
            yaw=z(5)*c.scale.yaw_rate_rad_s;
            vy=z(4)*c.scale.vy_m_s+c.velocity_to_control_point_m*yaw;
            ks=[z(7);z(10:end)]*c.scale.kappa_m_inv;
            if valid && s>=self.leave && isinf(self.leftTime), self.leftTime=t; end
            if self.rule=="turn_in" && s>=self.enter || self.rule=="turn_out" && t>=self.leftTime+6
                self.enabled=false;
            end
            eligible=self.enabled && self.rule~="none" && t<=self.cutoff+1e-8;
            deltaPast=delta;
            if ~isempty(self.xold)
                deltaPast=self.xold(1);
                if eligible && valid && self.xold(3)>0 && min(v,self.xold(2))>.4
                    self.count=self.count+1;
                    f=[self.issuedU-deltaPast;deltaPast-self.deltaOld];
                    w=self.spec.forgetting;
                    self.GramAct=w*self.GramAct+f*f';
                    self.rhsAct=w*self.rhsAct+f*(delta-deltaPast);
                    b=[tan(delta);(delta-deltaPast)/dt;1];
                    self.GramBody=w*self.GramBody+b*b';
                    self.rhsBody=w*self.rhsBody+b*[yaw,vy]/v;
                    if mod(self.count,self.spec.stride)==0
                        self.improve(t,v);
                    end
                end
            end
            state=[ey;h;delta;deltaPast;prev;1;ks];
            self.features(k,:)=state';
            probe=0;
            if t<self.spec.probe_end
                probe=self.spec.probe_rad*sin(2*pi*t/2.6+self.phase);
            end
            if self.version==0
                % A bounded random absolute angle avoids a random-walk actuator prior.
                du=self.K*state+probe-prev;
            else
                du=-self.K*state+probe;
            end
            a=double(valid)*max(-1,min(1,du/c.action_step_rad));
            value=NaN;
            if self.version>0, value=-state'*self.P*state; end
            self.log(k,:)=[t,s,ey,h,delta,prev,probe,a,NaN,self.count,self.version, ...
                value,v,double(valid),du];
            self.xold=[delta;v;double(valid)]; self.deltaOld=deltaPast;
        end
        function improve(self,t,v)
            c=self.cfg; d=c.Ts; n=20;
            ab=self.GramAct\self.rhsAct; body=self.GramBody\self.rhsBody;
            % Bounds only regularize ill-identified local slope and actuator inertia.
            b=max(.005,min(1,ab(1))); m=max(-.2,min(.98,ab(2)));
            A=eye(n); B=zeros(n,1); A(3,:)=0;
            A(3,[3,4,5])=[1-b+m,-m,b]; B(3)=b;
            A(4,:)=0; A(4,3)=1; B(5)=1;
            avg=zeros(1,n); avg(3)=.5; avg=avg+.5*A(3,:);
            rate=A(3,:)/d; rate(3)=rate(3)-1/d;
            intercept=zeros(1,n); intercept(6)=1;
            yaw=v*(body(1,1)*avg+body(2,1)*rate+body(3,1)*intercept);
            lat=v*(body(1,2)*avg+body(2,2)*rate+body(3,2)*intercept);
            yu=v*b*(.5*body(1,1)+body(2,1)/d);
            lu=v*b*(.5*body(1,2)+body(2,2)/d);
            dh=d*yaw; dh(7:8)=dh(7:8)-d*v/2;
            A(2,:)=A(2,:)+dh; B(2)=d*yu;
            A(1,2)=d*v; A(1,:)=A(1,:)+d*lat+.5*d*v*dh;
            B(1)=d*lu+.5*d*v*B(2);
            A(7:end,:)=0; A(7:19,8:20)=eye(13); A(20,20)=1;
            Q=zeros(n); Q(1,1)=self.spec.qy; Q(2,2)=self.spec.qh;
            R=self.spec.ru; gamma=self.spec.gamma; P=zeros(n);
            for j=1:self.spec.horizon
                cross=gamma*B'*P*A; den=R+gamma*B'*P*B; K=cross/den;
                P=Q+gamma*A'*P*A-cross'*K; P=(P+P')/2;
            end
            self.K=K; self.P=P; self.version=self.version+1;
            self.gains(end+1,:)=[t,self.count,self.version,b,m,body(:)',K];
            self.matrices{end+1}=struct('t',t,'count',self.count,'v',v,'P',P,'K',K, ...
                'A',A,'B',B,'body',body,'actuator',ab);
        end
        function issued(self,t,u)
            self.issuedU=u; self.log(round(t/self.cfg.Ts)+1,9)=u;
        end
        function commit(~,~)
        end
    end
end
