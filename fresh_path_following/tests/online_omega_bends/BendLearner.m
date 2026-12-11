classdef BendLearner < OnlineSteering
    % Independent PPO steering with synchronous, causal turn-boundary commits.
    properties
        arm; allowUpdate; valueWeights; features; gateLog=zeros(0,5); fits=zeros(0,9)
        updatesB=zeros(0,10); turnBounds; arcBounds; switchBounds; roadEnd
        nextTurn=1; firstTick=0; lastGate=0; terminalTick=0; countS; sumS
        penalized=false; trueEnd=0; hasDriven=false
    end
    methods
        function self=BendLearner(w,cfg,job,scene,segments,duration)
            sampling="probe";if ~job.explore,sampling="frozen";end
            self@OnlineSteering(w,cfg,sampling,job.noise_seed,2,cfg.scale,segments,duration);
            self.arm=string(job.arm);self.allowUpdate=job.update;
            self.theta=job.head(:);self.heads=self.theta;self.valueWeights=job.value(:);
            assert(numel(self.theta)==65 && numel(self.valueWeights)==20);
            offsets=(0:scene.turns-1)'*8;
            self.turnBounds=[segments(2+offsets,1),segments(9+offsets,1)];
            self.arcBounds=[segments(5+offsets,1),segments(6+offsets,1)];
            ids=reshape([4+offsets,6+offsets]',[],1);
            self.switchBounds=[segments(ids,1),sum(segments(ids,1:2),2)];
            self.exitTimes=inf(scene.turns,1);
            self.roadEnd=sum(segments(end,1:2));
            self.countS=zeros(1,6+numel(ids));self.sumS=self.countS;
            self.features=zeros(size(self.log,1),20);
        end
        function a=request(self,t,obs,s,ey,valid,alpha,prev,native)
            a=request@OnlineSteering(self,t,obs,s,ey,valid,alpha,prev,native);
            i=round(t/.2)+1;
            if ~valid || i<=self.last,return;end
            err=max(-2,min(2,ey)); u=prev/.56; prog=max(0,min(1,s/self.roadEnd));
            j=min(self.nextTurn,size(self.turnBounds,1));
            rel=max(0,min(1,(s-self.turnBounds(j,1))/diff(self.turnBounds(j,:))));
            inside=any(s>=self.turnBounds(:,1)&s<self.turnBounds(:,2));
            arc=any(s>=self.arcBounds(:,1)&s<self.arcBounds(:,2));
            sw=any(s>=self.switchBounds(:,1)&s<self.switchBounds(:,2));
            ex=any(t>=self.exitTimes & t<self.exitTimes+6);
            self.features(i,:)=[1,prog,prog^2,abs(err),err^2,obs(2),abs(obs(2)),obs(3),u,abs(u), ...
                inside,sw,arc,ex,rel,rel^2,err*sign(obs(end)),abs(obs(end)),abs(obs(10)),self.potential/20];
        end
        function commit(self,t)
            i=round(t/.2)+1;if i<=self.last,return;end
            assert(i==self.last+1);self.last=i;
            if self.terminalTick>0,return;end
            self.trueEnd=i; row=self.log(i,:);s=row(2);ok=row(4)>.5;old=self.potential;
            j=self.nextTurn; n=size(self.turnBounds,1);
            if ok
                self.hasDriven=true;
                self.exitTimes(s>=self.turnBounds(:,2)&isinf(self.exitTimes))=t;
                turn=any(s>=self.turnBounds(:,1)&s<self.turnBounds(:,2));
                sw=(s>=self.switchBounds(:,1)&s<self.switchBounds(:,2))';
                ex=~turn && any(t>=self.exitTimes & t<self.exitTimes+6-1e-9);
                mask=[t<6-1e-9,t>=6-1e-9 && ~turn && ~ex,turn,ex,turn||ex,any(sw),sw];
                self.countS=self.countS+mask;self.sumS=self.sumS+mask*(100*row(3))^2;
                v=sqrt(self.sumS./max(1,self.countS));
                self.potential=self.scale*(.48*mean(v(7:end))+.17*max(v(7:end))+.24*v(4)+.08*v(3)+.02*v(2)+.01*v(1));
                if j<=n && self.firstTick==0 && s>=self.turnBounds(j,1),self.firstTick=i;end
            end
            self.log(i,15:16)=[old-self.potential,self.potential];
            failed=~ok && self.hasDriven && i>1 && self.log(i-1,4)>.5;
            success=ok && s>=self.roadEnd-1e-6;
            if failed || success
                self.closeEpisode(i,failed);
            elseif j<=n && t>=self.exitTimes(j)+6-1e-9
                self.finishGate(i,false,false);
            end
        end
        function closeEpisode(self,i,failed)
            if self.terminalTick>0,return;end
            self.terminalTick=i;
            if failed && self.arm~="short"
                self.log(i,15)=self.log(i,15)-self.config.failure_cost;self.penalized=true;
            end
            if failed || self.firstTick>0,self.finishGate(i,true,failed);end
        end
        function finishGate(self,i,done,failed)
            j=self.nextTurn; start=self.firstTick;
            if start==0,start=max(1,self.lastGate+1);end
            kept=false;cut=Inf;
            if j<=numel(self.exitTimes),cut=self.exitTimes(j);end
            if ~done && isfinite(cut)
                t=self.log(1:i,1);e=abs(self.log(1:i,3));past=find(t>=cut-1e-9 & t<=cut+6+1e-9);
                if ~isempty(past)
                    outside=find(e(past)>.05+1e-12,1,'last');
                    if isempty(outside),kept=true;
                    elseif outside<numel(past)
                        a=past(outside);b=past(outside+1);
                        entry=t(a)+(t(b)-t(a))*(sign(self.log(a,3))*.05-self.log(a,3))/(self.log(b,3)-self.log(a,3));
                        kept=(cut+6-entry>=1-1e-9);
                    end
                end
                if self.arm=="band" && kept,self.log(i,15)=self.log(i,15)+self.config.band_bonus;end
            end
            self.gateLog(end+1,:)=[self.log(i,1),j,start,done,kept];
            ix=start:i-1;
            if self.allowUpdate && ~isempty(ix)
                ok=self.log(ix,4)>.5 & self.log(ix,13)==self.version;
                ix=ix(ok);
                if numel(ix)>=self.config.min_samples,self.trainBend(ix,i,done,failed,j);end
            end
            self.lastGate=i;self.nextTurn=j+1;self.firstTick=0;
        end
        function trainBend(self,ix,i,done,failed,gate)
            cfg=self.config; L=self.log; z=self.features(ix,:); zn=self.features(ix+1,:);
            B=ismember(self.arm,["critic","gae","band"]);
            estimated=z*self.valueWeights; following=zn*self.valueWeights;
            if done, following(end)=0;end
            reward=L(ix+1,15);
            short=ismember(self.arm,["short","penalty"]);
            targets=zeros(size(reward)); adv=targets; future=0; advantageTail=0;
            if B && ~done,future=following(end);end
            lam=1;if ismember(self.arm,["gae","band"]),lam=cfg.lambda;end
            for k=numel(ix):-1:1
                if short && mod(k,cfg.window)==0,future=0;end
                future=reward(k)+cfg.gamma*future;targets(k)=future;
                if B
                    delta=reward(k)+cfg.gamma*following(k)-estimated(k);
                    advantageTail=delta+cfg.gamma*lam*advantageTail;adv(k)=advantageTail;
                else
                    adv(k)=future;
                end
            end
            rawAdv=adv;sd=std(adv,1);if sd<1e-10,return;end
            adv=(adv-mean(adv))/sd; P=self.pos(:,ix);N=self.neg(:,ix);
            before=self.theta;behavior=L(ix,8)';q=L(ix,10)'; offset=behavior-self.meanAction(before,P,N);
            for epoch=1:cfg.epochs
                [base,J]=self.meanAction(self.theta,P,N);mu=base+offset;
                ratio=exp(max(-30,min(30,((q-behavior).^2-(q-mu).^2)/(2*cfg.sigma^2))));
                active=~((adv'>0 & ratio>1+cfg.clip)|(adv'<0 & ratio<1-cfg.clip));
                grad=J*(active.*ratio.*adv'.*(q-mu)/cfg.sigma^2)'/numel(ix);
                step=cfg.learning_rate*grad/max(1,norm(grad));
                for h=0:11
                    cand=self.theta+step/2^h;dv=cand-self.theta0;
                    cand=self.theta0+dv*min(1,cfg.max_head_norm/max(eps,norm(dv)));
                    if mean((self.meanAction(cand,P,N)+offset-behavior).^2)/(2*cfg.sigma^2)<=cfg.max_kl
                        self.theta=cand;break;
                    end
                end
            end
            moved=norm(self.theta-before);
            mu=self.meanAction(self.theta,P,N)+offset;
            ratio=exp(max(-30,min(30,((q-behavior).^2-(q-mu).^2)/(2*cfg.sigma^2))));
            loss=-mean(min(ratio.*adv',max(1-cfg.clip,min(1+cfg.clip,ratio)).*adv'));
            kl=mean((mu-behavior).^2)/(2*cfg.sigma^2);
            vLoss=NaN;vAfter=NaN;
            if B
                residual=targets-estimated;vLoss=mean(residual.^2);
                self.valueWeights=self.valueWeights+cfg.value_rate*((z'*z+cfg.ridge*eye(size(z,2)))\(z'*residual));
                vAfter=mean((targets-z*self.valueWeights).^2);
            end
            self.fits=[self.fits;[L(ix,1),repmat(gate,numel(ix),1),L(ix,13),estimated,following,reward,targets,rawAdv,repmat(done,numel(ix),1)]];
            if moved>1e-12
                self.version=self.version+1;self.heads(:,end+1)=self.theta;self.log(i,17)=self.version;
            end
            self.updatesB(end+1,:)=[L(i,1),gate,numel(ix),moved,kl,loss,vLoss,vAfter,mean(targets),failed];
        end
        function finalize(self,stop,reason)
            i=min(self.last,round(stop/.2)+1);
            % The solver can stop after Outputs and before Update on a terminal tick.
            if round(stop/.2)+1==self.last+1
                k=self.last+1;
                if k<=size(self.log,1) && abs(self.log(k,1)-stop)<1e-8,self.commit(stop);i=k;end
            end
            self.trueEnd=min(self.trueEnd,i);
            if reason=="REFERENCE_INVALID" && self.terminalTick==0
                error('Bend:Terminal','Sensor terminal transition was not observed at %.2f.',stop);
            end
        end
        function data=recordBend(self)
            ix=1:self.trueEnd; data=struct('ticks',self.log(ix,:),'features',self.features(ix,:), ...
                'positive',self.pos(:,ix),'negative',self.neg(:,ix),'heads',self.heads, ...
                'fits',self.fits,'events',self.gateLog,'updates',self.updatesB);
        end
    end
end
