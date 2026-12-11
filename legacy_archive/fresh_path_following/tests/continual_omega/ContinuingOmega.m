classdef ContinuingOmega < CourseBellman
    % Only a checkpoint of causal learning state crosses a physical mission boundary.
    properties
        algorithm; prediction; road; starting; specPlan
        priorPlan=zeros(20,1); diagnostics; sequences; registers
    end
    methods
        function self=ContinuingOmega(cfg,spec,job,road,n)
            spec.ru=job.ru; spec.course_weight=job.weight; spec.forgetting=job.forgetting;
            if strlength(string(job.parent))>0, spec.probe_end=0; end
            self@CourseBellman(cfg,spec,job,road,n);
            self.algorithm=string(job.algorithm); self.prediction=job.preview; self.road=road;
            self.specPlan=[cfg.Ts;cfg.action_upper_rad;cfg.action_step_rad;spec.gamma; ...
                spec.qy;spec.qh;spec.course_weight;spec.ru];
            self.diagnostics=nan(n,5); self.sequences=nan(n,20); self.registers=zeros(n,21);
            self.starting=struct('seed',job.chain_seed,'count',0,'version',0,'exposure',0, ...
                'model',struct('K',self.K,'P',self.P),'algorithm',self.algorithm);
            if strlength(string(job.parent))>0
                data=load(job.parent,'checkpoint'); cp=data.checkpoint;
                assert(cp.seed==job.chain_seed && string(cp.algorithm)==self.algorithm);
                self.starting=cp; self.count=cp.count; self.version=cp.version;
                self.K=cp.model.K; self.P=cp.model.P; rr=cp.registers;
                self.GramAct=reshape(rr(1:4),2,2); self.rhsAct=rr(5:6);
                self.GramBody=reshape(rr(7:15),3,3); self.rhsBody=reshape(rr(16:21),3,2);
            end
        end
        function a=request(self,t,z,s,ey,valid,alpha,prev,native)
            ix=round(t/self.cfg.Ts)+1;
            if ix<=self.last, a=self.log(ix,8); return; end
            a=request@CourseBellman(self,t,z,s,ey,valid,alpha,prev,native);
            self.registers(ix,:)=[self.GramAct(:);self.rhsAct(:);self.GramBody(:);self.rhsBody(:)]';
            if self.algorithm~="bounded" || self.version==0 || ~valid, return; end
            timer=tic;
            x=self.features(ix,1:5)'; curvature=self.features(ix,7:20)';
            v=self.log(ix,13);
            if self.prediction>13
                extra=s+v*self.cfg.Ts*(14:self.prediction);
                add=zeros(numel(extra),1);
                for j=1:numel(extra)
                    k=find(self.road(:,1)<=extra(j),1,'last');
                    if ~isempty(k) && extra(j)<self.road(k,1)+self.road(k,2)
                        frac=(extra(j)-self.road(k,1))/self.road(k,2);
                        add(j)=self.road(k,3)+frac*(self.road(k,4)-self.road(k,3));
                    end
                end
                curvature=[curvature;add];
            end
            if isempty(self.matrices), model=self.starting.model; else, model=self.matrices{end}; end
            [planned,cost]=bounded_rollout(x,model.body,model.actuator,self.specPlan, ...
                v,self.priorPlan,curvature);
            assert(cost(2)<=cost(1)+1e-8 && all(isfinite(planned)) && all(abs(planned)<=1+1e-10));
            self.priorPlan=[planned(2:end);0];
            du=self.cfg.action_step_rad*planned(1)+self.log(ix,7);
            a=max(-1,min(1,du/self.cfg.action_step_rad));
            self.log(ix,[8 12 15])=[a,-cost(2),du]; self.sequences(ix,:)=planned';
            self.diagnostics(ix,:)=[cost,planned(1),self.version,toc(timer)];
        end
        function cp=checkpointAt(self,k)
            fit=self.log(k,11)-self.starting.version;
            if fit==0, m=self.starting.model; else, m=self.matrices{fit}; end
            cp=struct('seed',self.starting.seed,'count',self.log(k,10),'version',self.log(k,11), ...
                'exposure',self.starting.exposure+k-1,'algorithm',self.algorithm, ...
                'registers',self.registers(k,:)','model',m);
        end
    end
end
