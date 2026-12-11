classdef CourseBellman < FastBellman
    % Extend exactly the same estimated dynamics with a lateral-velocity cost.
    methods
        function self=CourseBellman(cfg,spec,job,segments,n)
            self@FastBellman(cfg,spec,job,segments,n);
        end
        function improve(self,t,v)
            improve@FastBellman(self,t,v);
            model=self.matrices{end}; A=model.A; B=model.B; gamma=self.spec.gamma;
            C=A(1,:); C(1)=C(1)-1; C=C/self.cfg.Ts; D=B(1)/self.cfg.Ts;
            w=self.spec.course_weight;
            Q=w*(C'*C); Q(1,1)=Q(1,1)+self.spec.qy; Q(2,2)=Q(2,2)+self.spec.qh;
            cross0=w*D*C; R=self.spec.ru+w*D^2; P=zeros(size(Q));
            for j=1:self.spec.horizon
                cross=cross0+gamma*B'*P*A; K=cross/(R+gamma*B'*P*B);
                P=Q+gamma*A'*P*A-cross'*K; P=(P+P')/2;
            end
            model.Q=Q; model.R=R; model.cross0=cross0; model.K=K; model.P=P;
            self.K=K; self.P=P; self.matrices{end}=model; self.gains(end,12:end)=K;
        end
    end
end
