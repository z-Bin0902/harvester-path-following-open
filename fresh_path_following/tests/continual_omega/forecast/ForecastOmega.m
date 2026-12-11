classdef ForecastOmega < ContinuingOmega
    % Forecast speed from measured history and identify command delay from issued angles.
    properties
        lag=[0 1 3 6 10 15 20 25]; speeds=[]; lastCommand=0
        Sv=.01*eye(8); tv=zeros(8,1); Sa=.00005*eye(3); ta=zeros(3,1)
        cv=zeros(8,1); ca=zeros(3,1); extraState; nextSpeed; options
    end
    methods
        function self=ForecastOmega(cfg,spec,job,road,n)
            self@ContinuingOmega(cfg,spec,job,road,n);
            self.options=[job.arc_weight;job.spread]; self.priorPlan=zeros(28,1);
            self.sequences=nan(n,28); self.extraState=nan(n,95); self.nextSpeed=nan(n,28);
            if strlength(string(job.parent))>0
                f=self.starting.extra;
                self.Sv=reshape(f(1:64),8,8); self.tv=f(65:72);
                self.Sa=reshape(f(73:81),3,3); self.ta=f(82:84);
                self.cv=f(85:92); self.ca=f(93:95);
            end
        end
        function a=request(self,t,z,s,ey,valid,alpha,prev,native)
            k=round(t/self.cfg.Ts)+1;
            if k<=self.last, a=self.log(k,8); return; end
            timer=tic; oldVersion=self.version; v=z(3)*self.cfg.scale.vx_m_s;
            delta=z(6)*self.cfg.scale.delta_rad; d=self.cfg.Ts;
            learn=self.enabled && self.rule~="none" && t<=self.cutoff+1e-8;
            if ~isempty(self.xold) && valid && self.xold(3)>0 && min(v,self.xold(2))>.4 && learn
                dv=v-self.xold(2); f=self.speeds(self.lag+1)-2;
                self.Sv=.998*self.Sv+f*f'; self.tv=.998*self.tv+f*dv;
                change=delta-self.xold(1); w=1;
                if abs(change)>.94*self.cfg.action_step_rad, w=.05; end
                g=[prev-self.xold(1);self.xold(1)-self.deltaOld;self.lastCommand-prev];
                self.Sa=.999*self.Sa+w*(g*g');self.ta=.999*self.ta+w*g*change;
            end
            if isempty(self.speeds), self.speeds=v*ones(26,1);
            else, self.speeds=[v;self.speeds(1:end-1)]; end
            self.lastCommand=prev;
            a=request@ContinuingOmega(self,t,z,s,ey,valid,alpha,prev,native);
            if self.version~=oldVersion
                self.cv=self.Sv\self.tv; self.ca=self.Sa\self.ta;
                self.ca=max([.005;-.2;-.45],min([1;.98;.65],self.ca));
            end
            self.extraState(k,:)=[self.Sv(:);self.tv;self.Sa(:);self.ta;self.cv;self.ca]';
            if self.version==0 || ~valid,return;end
            hist=self.speeds; pred=zeros(28,1);
            for j=1:28
                change=max(-.13,min(.13,self.cv'*(hist(self.lag+1)-2)));
                nv=max(1.,min(3.,hist(1)+change));
                pred(j)=.5*(nv+hist(1));hist=[nv;hist(1:end-1)];
            end
            self.nextSpeed(k,:)=pred'; curvature=self.features(k,7:20)';
            extended=s+v*d*(14:self.prediction); extra=zeros(numel(extended),1);
            for j=1:numel(extended)
                i=find(self.road(:,1)<=extended(j),1,'last');
                if ~isempty(i) && extended(j)<self.road(i,1)+self.road(i,2)
                    ratio=(extended(j)-self.road(i,1))/self.road(i,2);
                    extra(j)=self.road(i,3)+ratio*(self.road(i,4)-self.road(i,3));
                end
            end
            if isempty(self.matrices), model=self.starting.model; else, model=self.matrices{end}; end
            [plan,cost]=forecast_rollout(self.features(k,1:5)',model.body,self.ca,self.specPlan, ...
                      v,self.priorPlan,[curvature;extra],pred,self.options);
            assert(cost(2)<=cost(1)+1e-8 && all(isfinite(plan)) && all(abs(plan)<=1+1e-10));
            self.priorPlan=[plan(2:end);0];
            du=self.cfg.action_step_rad*plan(1)+self.log(k,7);
            a=max(-1,min(1,du/self.cfg.action_step_rad));
            self.log(k,[8 12 15])=[a,-cost(2),du]; self.sequences(k,:)=plan';
            self.diagnostics(k,:)=[cost,plan(1),self.version,toc(timer)];
        end
        function cp=checkpointAt(self,k)
            cp=checkpointAt@ContinuingOmega(self,k);
            cp.extra=self.extraState(k,:)';
        end
    end
end
