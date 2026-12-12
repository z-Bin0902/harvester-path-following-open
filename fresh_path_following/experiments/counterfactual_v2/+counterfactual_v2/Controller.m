classdef Controller < matlab.mixin.Copyable
    % Candidate branches, their actuator feedback and online updates are the V1 branches.
    properties
        chassis
        seed
        base
        rl=[]
        probeEnabled
        previous=0
        lastTime=-Inf
        alpha=0
        testAuthority=NaN % used exclusively on discarded offline attribution forks
        limits
        history=struct('x',{},'p',{},'fit',{},'version',{},'speed',{},'k',{},'applied',{})
        identified=false
        probeStep=0
        lastBurst=-Inf
        poorFitTicks=0
    end
    methods
        function self=Controller(chassis,seed,probe)
            self.chassis=string(chassis);self.seed=seed;self.probeEnabled=logical(probe);
            self.base=adaptive_shared.LowPriorBaseline(chassis);
            maximum=1.05;if self.chassis=="wheeled",maximum=deg2rad(32);end
            self.limits=struct('alpha_max',1,'command_max_rad',maximum,'command_increment_max_rad',maximum/10);
        end
        function [u,d]=step(self,nav,path,t)
            assert(isequal(sort(fieldnames(path)),{'samples';'spacing'}));
            validateattributes(nav,{'double'},{'size',[8 1],'finite','real'});
            assert(isfinite(t)&&(isinf(self.lastTime)||abs(t-self.lastTime-.2)<1e-7));
            timer=tic;previous=self.previous;
            if isempty(self.rl),self.rl=adaptive_shared.ShadowValueRL(self.chassis,self.seed,path);end
            a=self.rl.observe(nav,previous);self.base.observe(nav,a,previous,path);
            [ub,epsM,mheOK]=self.base.propose(a,self.limits);[ur,rlOK]=self.rl.propose(t);
            scale=self.rl.scale;p=self.physical(scale);rate=0;
            if ~isempty(self.history)
                rate=max(-p(6),min(p(6),(a.z(3)-self.history(end).x(5))/.2));
            end
            x=[a.e;a.h;a.z;rate;previous/scale];
            [w,em,er,info,actSpan]=self.replay(x,a);
            [probe,burst,need]=self.microprobe(a,t,em,er,info,actSpan);
            ready=self.rl.transitions>20 && numel(self.rl.nextPlan)>=13 && rlOK && mheOK;
            [mp,rp]=self.plans(ub,ur,rlOK);
            v=self.speedPreview();
            k=[a.k(1:16),a.k(2:17)]';
            oldAlpha=self.alpha;grid=(0:8)/8;h=16;
            costs=nan(1,9);jm=costs;jr=costs;cmd0=costs;
            selected=1;target=0;first=max(0,oldAlpha-.15);emPath=nan(1,h);erPath=emPath;actPath=emPath;endRM=NaN;endRR=NaN;
            if ready
                [actions,alphas]=counterfactual_v2.Controller.candidates(mp,rp,previous/scale,oldAlpha,grid);
                % If a burst is active, its current offset is known. Forecast only this
                % issued tick; at future decisions the conditional probe is reassessed.
                actions(1,:)=self.limit(actions(1,:)+probe,previous/scale);
                for i=2:h,actions(i,:)=self.limit(actions(i,:),actions(i-1,:));end
                y=cf_rollout(x,p,self.rl.model,k,v,actions);
                yM=reshape(y(1,:,:),h,9);yR=reshape(y(5,:,:),h,9);
                rM=reshape(y(3,end,:),1,9);rR=reshape(y(7,end,:),1,9);
                % m^2. One-second terminal yaw shortage projected to lateral displacement.
                deficit=@(r) max(0,sign(k(2,end))*(v(end)*k(2,end)-r));
                jm=mean(yM.^2,1)+.25*yM(end,:).^2+(.5*v(end)*deficit(rM)).^2;
                jr=mean(yR.^2,1)+.25*yR(end,:).^2+(.5*v(end)*deficit(rR)).^2;
                costs=w*jm+(1-w)*jr;assert(all(isfinite(costs)));
                lowest=min(costs);tied=find(costs<=lowest+1e-12*(1+abs(lowest)));
                [~,j]=min(abs(grid(tied)-oldAlpha));selected=tied(j);target=grid(selected);
                first=alphas(1,selected);cmd0=scale*actions(1,:);
                emPath=yM(:,selected)';erPath=yR(:,selected)';actPath=scale*y(9,:,selected);
                endRM=rM(selected);endRR=rR(selected);
            end
            if isfinite(self.testAuthority)
                first=oldAlpha+max(-.15,min(.15,self.testAuthority-oldAlpha));
            end
            self.alpha=first;
            mix=fusion_command_mix(ub,ur,previous,first,self.limits);
            u=scale*self.limit(mix.command_rad/scale+probe,previous/scale);
            if probe==0,u=mix.command_rad;end
            if ready && ~isfinite(self.testAuthority),assert(abs(u-cmd0(selected))<1e-11);end
            self.base.commitApplied(u,a);self.rl.commitApplied(u);
            record=struct('x',x,'p',p,'fit',self.rl.model,'version',self.rl.modelVersion,'speed',a.v,'k',a.k(1),'applied',u/scale);
            self.history=[self.history,record];self.history=self.history(max(1,end-9):end);
            self.previous=u;self.lastTime=t;
            lead=max(abs(a.k(1:11)));
            audit=[w,em,er,min(self.rl.transitions,10),info,actSpan,need,burst,scale*probe,u-mix.command_rad, ...
                mix.command_rad,target,ready,oldAlpha,endRM,endRR,v(end)*k(2,end),costs,jm,jr,cmd0,emPath,erPath,actPath,scale*mp(1:13)',scale*rp(1:13)'];
            d=struct('previous',previous,'uBase',ub,'uRL',ur,'alpha',mix.alpha_used,'rlValid',mix.rl_valid, ...
                'mheValid',mheOK,'epsM',epsM,'epsR',self.rl.epsR,'sigma',self.rl.sigma,'station',a.s,'ey',a.e,'heading',a.h, ...
                'lead',lead,'exc',NaN,'advantage',NaN,'phase',NaN,'surprise',NaN,'n',self.rl.transitions, ...
                'modelVersion',self.rl.modelVersion,'valueVersion',self.rl.valueVersion,'td',self.rl.ledger(3), ...
                'value',self.rl.ledger(2),'reward',self.rl.ledger(1),'baseMs',self.base.solveMs, ...
                'fallback',self.base.fallback,'audit',audit,'totalMs',1000*toc(timer));
        end
        function p=physical(self,scale)
            if self.chassis=="wheeled"
                b=self.base;act=b.nominal.actuator;g=b.mhe.theta0+abs(b.mhe.theta0).*b.rho;
                p=[1;scale;act.wn;act.zeta;act.offset/scale;act.rate/abs(scale); ...
                    b.nominal.lf;b.nominal.lr;b.nominal.lc;g(:);0;0;b.mhe.vxFloor;b.mhe.denominatorFloor];
            else
                % Generic differential-drive servo prior in d units. No hidden
                % time constants, load changes, chassis parameters or shock flags.
                p=[0;1;3;.8;0;.525;0;0;2.3;zeros(4,1);self.base.trackFit;.30;.40];
            end
        end
        function [w,em,er,energy,span]=replay(self,x,a)
            h=self.history;w=1;em=NaN;er=NaN;energy=0;span=0;
            if isempty(h),return;end
            observations=[[h.x],x];speeds=[[h.speed],a.v];curves=[[h.k],a.k(1)];actions=[h.applied]';
            energy=sum((actions-mean(actions)).^2);span=max(observations(5,:))-min(observations(5,:));
            first=h(1);ks=[curves(1:end-1);curves(2:end)];v=.5*(speeds(1:end-1)+speeds(2:end));
            y=cf_rollout(first.x,first.p,first.fit,ks,v,actions);
            actual=observations(1:4,2:end);scales=[.10;.10;.35;.45];
            em=mean(((y(1:4,:)-actual)./scales).^2,'all');
            if first.version<1,return;end
            er=mean(((y(5:8,:)-actual)./scales).^2,'all');
            % Inverse replay MSE, with a fixed normalized precision floor.
            w=(er+.01)/(em+er+.02);
        end
        function [probe,index,need]=microprobe(self,a,t,em,er,energy,span)
            probe=0;index=0;need=false;
            if energy>=.025 && span>=.03,self.identified=true;end
            if isfinite(er) && min(er,em)>1,self.poorFitTicks=self.poorFitTicks+1;else,self.poorFitTicks=0;end
            if self.poorFitTicks>=5 && t-self.lastBurst>=20,self.identified=false;end
            safe=abs(a.e)<=.10 && abs(a.h)<=.06 && max(abs(a.k(1:17)))<.012 && a.v>=1.2 && a.v<=2.8;
            need=~self.identified && energy<.025 && numel(self.history)>=10;
            if ~self.probeEnabled,return;end
            if ~safe,self.probeStep=0;return;end
            if self.probeStep==0 && need && t-self.lastBurst>=20
                self.probeStep=1;self.lastBurst=t;
            end
            if self.probeStep>0
                index=self.probeStep;
                % Opposite lobes sum to zero over 20 samples. Both ends are zero.
                q=(index-1)/19;direction=1;if self.rl.phase>pi,direction=-1;end
                probe=direction*.0827*sin(2*pi*q)*sin(pi*q)^2;
                self.probeStep=mod(self.probeStep,20)+1;
                if index==20,self.probeStep=0;end
            end
        end
        function [m,r]=plans(self,ub,ur,rlOK)
            m=self.base.memory.plan(:)/self.rl.scale;assert(numel(m)>=13);
            m=[m(1:13);repmat(m(13),3,1)];m(1)=ub/self.rl.scale;
            if rlOK && numel(self.rl.nextPlan)>=13
                tail=self.rl.nextPlan(:);r=[tail(1:13);repmat(tail(13),3,1)];r(1)=ur/self.rl.scale;
            elseif rlOK,r=repmat(ur/self.rl.scale,16,1);
            else,r=m;end
        end
        function v=speedPreview(self)
            v=zeros(16,1);hist=self.rl.speedHistory;
            for j=1:16
                dv=max(-.13,min(.13,self.rl.speedFit'*(hist([1 2 4 7 11 16 21 26])-2)));
                next=max(1,min(3,hist(1)+dv));v(j)=.5*(hist(1)+next);hist=[next;hist(1:end-1)];
            end
        end
    end
    methods (Static)
        function u=limit(want,prev)
            u=max(-1.05,min(1.05,max(prev-.105,min(prev+.105,want))));
        end
        function [actions,alphas]=candidates(m,r,previous,alpha,grid)
            actions=zeros(16,numel(grid));alphas=actions;u=previous;
            for i=1:16
                alpha=alpha+max(-.15,min(.15,grid-alpha));alphas(i,:)=alpha;
                u=counterfactual_v2.Controller.limit((1-alpha)*m(i)+alpha*r(i),u);actions(i,:)=u;
            end
        end
        function n=auditNames()
            n=["physicalWeight","replayMSE_M","replayMSE_R","replayTicks","actionEnergy","sensorActSpan","needProbe", ...
                "probeIndex","probeRequested","probeDelivered","mixed","alphaTarget","scored","alphaPrev","endYawM","endYawR","endYawRef", ...
                compose("J_%d",0:8),compose("JM_%d",0:8),compose("JR_%d",0:8),compose("firstCmd_%d",0:8), ...
                compose("forecastEyM_%02d",1:16),compose("forecastEyR_%02d",1:16),compose("forecastAct_%02d",1:16), ...
                compose("mpcPlan_%02d",1:13),compose("rlPlan_%02d",1:13)];
        end
    end
    methods (Access=protected)
        function other=copyElement(self)
            other=copyElement@matlab.mixin.Copyable(self);other.base=copy(self.base);
            if ~isempty(self.rl),other.rl=copy(self.rl);end
        end
    end
end
